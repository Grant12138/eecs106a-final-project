#include "perception/bullseye_detector.hpp"

#include <stdexcept>
#include <utility>
#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace perception
{

namespace
{
struct RedMask
{
  cv::Mat redness;
  double threshold = 0.0;
  cv::Mat mask;
};

cv::Mat compute_redness(const cv::Mat & bgr, int min_brightness)
{
  cv::Mat channels[3];
  cv::split(bgr, channels);
  const cv::Mat & blue = channels[0];
  const cv::Mat & green = channels[1];
  const cv::Mat & red = channels[2];

  cv::Mat max_green_blue;
  cv::max(green, blue, max_green_blue);

  cv::Mat excess;
  cv::subtract(red, max_green_blue, excess);   // 8-bit math: negative results become 0

  cv::Mat redness;
  cv::divide(excess, red, redness, 255.0);

  redness.setTo(0, red < min_brightness);   // In dark pixels the ratio is mostly noise

  return redness;
}

RedMask make_red_mask(const cv::Mat & bgr, const BullseyeDetectorConfig & config)
{
  RedMask result;
  result.redness = compute_redness(bgr, config.min_brightness);
  result.threshold = cv::threshold(
    result.redness, result.mask, 0, 255,
    cv::THRESH_BINARY | cv::THRESH_OTSU);
  const double min_threshold = config.min_redness * 255.0;
  if (result.threshold < min_threshold) {
    result.threshold = min_threshold;
    cv::threshold(result.redness, result.mask, min_threshold, 255, cv::THRESH_BINARY);
  }

  if (config.morph_kernel_size > 1) {
    const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_ELLIPSE,
      cv::Size(config.morph_kernel_size, config.morph_kernel_size));
    cv::morphologyEx(result.mask, result.mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(result.mask, result.mask, cv::MORPH_CLOSE, kernel);
  }

  return result;
}

using Contour = std::vector<cv::Point>;

bool touches_image_border(const Contour & contour, const cv::Size & image_size)
{
  for (const cv::Point & point : contour) {
    if (point.x == 0 || point.y == 0 || point.x == image_size.width - 1 ||
      point.y == image_size.height - 1)
    {
      return true;
    }
  }
  return false;
}

std::vector<Contour> find_contours(const cv::Mat & mask, int min_points)
{
  std::vector<Contour> all_contours;
  cv::findContours(mask, all_contours, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);

  std::vector<Contour> contours;
  for (Contour & contour : all_contours) {
    const bool big_enough = static_cast<int>(contour.size()) >= min_points;
    if (big_enough && !touches_image_border(contour, mask.size())) {
      contours.push_back(std::move(contour));
    }
  }
  return contours;
}

using UndistortedContour = std::vector<cv::Point2f>;

std::vector<UndistortedContour> undistort_contours(
  const std::vector<Contour> & contours,
  const cv::Matx33d & camera_matrix, const std::vector<double> & dist_coeffs)
{
  std::vector<UndistortedContour> undistorted;
  undistorted.reserve(contours.size());
  for (const Contour & contour : contours) {
    const UndistortedContour points(contour.begin(), contour.end());
    UndistortedContour corrected;
    cv::undistortPoints(
      points, corrected, camera_matrix, dist_coeffs, cv::noArray(),
      camera_matrix);
    undistorted.push_back(std::move(corrected));
  }
  return undistorted;
}

double ellipse_fit_error_px(const UndistortedContour & contour, const cv::RotatedRect & ellipse)
{
  const double semi_width = ellipse.size.width / 2.0;
  const double semi_height = ellipse.size.height / 2.0;
  const double mean_radius = (semi_width + semi_height) / 2.0;
  const double angle_rad = ellipse.angle * CV_PI / 180.0;
  const double cos_angle = std::cos(angle_rad);
  const double sin_angle = std::sin(angle_rad);

  double sum_squared = 0.0;
  for (const cv::Point2f & point : contour) {
    const double dx = point.x - ellipse.center.x;
    const double dy = point.y - ellipse.center.y;
    const double along_width = (dx * cos_angle + dy * sin_angle) / semi_width;
    const double along_height = (-dx * sin_angle + dy * cos_angle) / semi_height;
    const double error = (std::hypot(along_width, along_height) - 1.0) * mean_radius;
    sum_squared += error * error;
  }

  return std::sqrt(sum_squared / contour.size());
}

bool is_good_ellipse(
  const UndistortedContour & contour,
  const cv::RotatedRect & ellipse,
  const BullseyeDetectorConfig & config
)
{
  const double long_axis = std::max(ellipse.size.width, ellipse.size.height);
  const double short_axis = std::min(ellipse.size.width, ellipse.size.height);
  if (!(short_axis > 0.0) || long_axis / short_axis > config.max_axis_ratio) {return false;}

  const double mean_radius = (long_axis + short_axis) / 4.0;
  const double allowed_error_px = std::max(1.0, config.max_fit_error * mean_radius);
  return ellipse_fit_error_px(contour, ellipse) <= allowed_error_px;
}

std::vector<cv::RotatedRect> fit_ellipses(
  const std::vector<UndistortedContour> & contours,
  const BullseyeDetectorConfig & config
)
{
  std::vector<cv::RotatedRect> ellipses;
  for (const UndistortedContour & contour : contours) {
    if (contour.size() < 5) {continue;}
    const cv::RotatedRect ellipse = cv::fitEllipse(contour);
    if (is_good_ellipse(contour, ellipse, config)) {ellipses.push_back(ellipse);}
  }

  return ellipses;
}

double ellipse_radius(const cv::RotatedRect & ellipse)
{
  return (ellipse.size.width + ellipse.size.height) / 4.0;
}

bool is_next_edge(
  const cv::RotatedRect & inner,
  const cv::RotatedRect & outer,
  const BullseyeDetectorConfig & config
)
{
  const double center_distance = cv::norm(outer.center - inner.center);
  const double allowed_px = std::max(2.0, config.max_center_offset * ellipse_radius(outer));
  return center_distance <= allowed_px;
}

std::vector<cv::RotatedRect> find_target_ellipses(
  std::vector<cv::RotatedRect> ellipses,
  const BullseyeDetectorConfig & config
)
{
  std::sort(
    ellipses.begin(), ellipses.end(),
    [](const cv::RotatedRect & a, const cv::RotatedRect & b) {
      return ellipse_radius(a) < ellipse_radius(b);
    }
  );

  std::vector<cv::RotatedRect> best;
  for (size_t start = 0; start < ellipses.size(); ++start) {
    std::vector<cv::RotatedRect> group{ellipses[start]};
    for (size_t next = start + 1; next < ellipses.size(); ++next) {
      if (is_next_edge(group.back(), ellipses[next], config)) {group.push_back(ellipses[next]);}
    }
    if (group.size() > best.size()) {best = std::move(group);}
  }

  return best;
}

Dot to_dot(const cv::RotatedRect & ellipse)
{
  return Dot{ellipse.center, ellipse_radius(ellipse)};
}

// The edges are 1, 3, 5, ... dot radii from the center, so the innermost edge is the dot
// only if the next two are about 3 and 5 times as big
std::optional<Dot> find_dot_in_rings(
  const std::vector<cv::RotatedRect> & target_ellipses,
  const BullseyeDetectorConfig & config
)
{
  if (target_ellipses.size() < 3) {return std::nullopt;}

  const double dot_radius = ellipse_radius(target_ellipses[0]);
  const double second_error = ellipse_radius(target_ellipses[1]) / (3.0 * dot_radius) - 1.0;
  const double third_error = ellipse_radius(target_ellipses[2]) / (5.0 * dot_radius) - 1.0;
  if (std::abs(second_error) > config.max_dot_ratio_error ||
    std::abs(third_error) > config.max_dot_ratio_error)
  {
    return std::nullopt;
  }
  return to_dot(target_ellipses[0]);
}

// The ellipse closest in size to the last dot, among those that barely moved
std::optional<cv::RotatedRect> follow_dot(
  const std::vector<cv::RotatedRect> & ellipses,
  const Dot & last_dot,
  const BullseyeDetectorConfig & config
)
{
  std::optional<cv::RotatedRect> best;
  double best_change = config.max_dot_size_change;
  for (const cv::RotatedRect & ellipse : ellipses) {
    const Dot dot = to_dot(ellipse);
    const double moved_px = cv::norm(dot.center - last_dot.center);
    const double size_change = std::abs(dot.radius_px / last_dot.radius_px - 1.0);
    if (moved_px <= last_dot.radius_px && size_change <= best_change) {
      best = ellipse;
      best_change = size_change;
    }
  }
  return best;
}

cv::Point2d ray_to_raw_pixel(
  const cv::Point2d & ray,
  const cv::Matx33d & camera_matrix,
  const std::vector<double> & dist_coeffs
)
{
  const std::vector<cv::Point3d> rays{{ray.x, ray.y, 1.0}};
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(
    rays, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 0.0), camera_matrix,
    dist_coeffs, pixels);

  return pixels[0];
}

BullseyeDetection make_detection(
  const std::vector<cv::RotatedRect> & target_ellipses,
  const BullseyeDetectorConfig & config
)
{
  const cv::Point2d center = target_ellipses.front().center;
  const cv::Matx33d & camera_matrix = config.camera_matrix;

  BullseyeDetection detection;
  detection.center_normalized = cv::Point2d(
    (center.x - camera_matrix(0, 2)) / camera_matrix(0, 0),
    (center.y - camera_matrix(1, 2)) / camera_matrix(1, 1)
  );
  detection.center_px = ray_to_raw_pixel(
    detection.center_normalized, camera_matrix,
    config.dist_coeffs);
  detection.num_edges = static_cast<int>(target_ellipses.size());
  detection.outer_radius_px = ellipse_radius(target_ellipses.back());
  detection.confidence = std::min(
    1.0,
    static_cast<double>(detection.num_edges) / config.expected_edges);

  return detection;
}

}  // namespace

BullseyeDetector::BullseyeDetector(const BullseyeDetectorConfig & config)
: config_(config) {}

std::optional<BullseyeDetection> BullseyeDetector::detect(
  const cv::Mat & bgr,
  DebugInfo * debug,
  const std::optional<Dot> & last_dot) const
{
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::invalid_argument("BullseyeDetector::detect expects a non-empty CV_8UC3 image");
  }

  const RedMask red = make_red_mask(bgr, config_);
  const std::vector<Contour> contours = find_contours(red.mask, config_.min_contour_points);
  const std::vector<UndistortedContour> undistorted = undistort_contours(
    contours,
    config_.camera_matrix, config_.dist_coeffs);
  const std::vector<cv::RotatedRect> ellipses = fit_ellipses(undistorted, config_);
  const std::vector<cv::RotatedRect> target_ellipses = find_target_ellipses(ellipses, config_);

  if (debug) {
    debug->redness = red.redness;
    debug->red_threshold = red.threshold;
    debug->red_mask = red.mask;
    debug->contours = contours;
    debug->ellipses = ellipses;
    debug->target_ellipses = target_ellipses;
  }

  const int num_edges = static_cast<int>(target_ellipses.size());
  const bool found_rings = num_edges > 0 && num_edges >= config_.min_edges;

  std::optional<Dot> dot;
  if (found_rings) {dot = find_dot_in_rings(target_ellipses, config_);}

  // Keep following the dot even while the rings are visible, so it isn't lost on the way down
  std::optional<cv::RotatedRect> followed;
  if (!dot && last_dot) {
    followed = follow_dot(ellipses, *last_dot, config_);
    if (followed) {dot = to_dot(*followed);}
  }

  if (!found_rings && !followed) {return std::nullopt;}
  BullseyeDetection detection = make_detection(
    found_rings ? target_ellipses : std::vector<cv::RotatedRect>{*followed}, config_);
  if (dot) {
    const double focal_px = (config_.camera_matrix(0, 0) + config_.camera_matrix(1, 1)) / 2.0;
    detection.dot = dot;
    detection.dot_radius_normalized = dot->radius_px / focal_px;
  }
  return detection;
}

}  // namespace perception
