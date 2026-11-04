#include "perception/bullseye_detector.hpp"

#include <stdexcept>
#include <utility>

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
}  // namespace

BullseyeDetector::BullseyeDetector(const BullseyeDetectorConfig & config)
: config_(config) {}

std::optional<BullseyeDetection> BullseyeDetector::detect(
  const cv::Mat & bgr,
  DebugInfo * debug) const
{
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::invalid_argument("BullseyeDetector::detect expects a non-empty CV_8UC3 image");
  }

  const RedMask red = make_red_mask(bgr, config_);
  const std::vector<Contour> contours = find_contours(red.mask, config_.min_contour_points);
  if (debug) {
    debug->redness = red.redness;
    debug->red_threshold = red.threshold;
    debug->red_mask = red.mask;
    debug->contours = contours;
  }

  return std::nullopt;
}

}  // namespace perception
