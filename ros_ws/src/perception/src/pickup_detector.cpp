#include "perception/pickup_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace perception
{

namespace
{
using Contour = std::vector<cv::Point>;
using UndistortedContour = std::vector<cv::Point2f>;

constexpr int kMinContourPoints = 20;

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

void clean_mask(cv::Mat & mask, int kernel_size)
{
  if (kernel_size <= 1) {return;}
  const cv::Mat kernel = cv::getStructuringElement(
    cv::MORPH_ELLIPSE, cv::Size(kernel_size, kernel_size));
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
}

// Outer contours with at least min_points points that aren't cut off by the image border
std::vector<Contour> find_contours(const cv::Mat & mask, size_t min_points)
{
  std::vector<Contour> all_contours;
  cv::findContours(mask, all_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::vector<Contour> contours;
  for (Contour & contour : all_contours) {
    if (contour.size() >= min_points && !touches_image_border(contour, mask.size())) {
      contours.push_back(std::move(contour));
    }
  }
  return contours;
}

UndistortedContour undistort(const Contour & contour, const PickupDetectorConfig & config)
{
  const UndistortedContour points(contour.begin(), contour.end());
  UndistortedContour corrected;
  cv::undistortPoints(
    points, corrected, config.camera_matrix, config.dist_coeffs, cv::noArray(),
    config.camera_matrix);
  return corrected;
}

// GCP

std::optional<cv::Point2d> intersect_lines(
  const cv::Point2d & p1, const cv::Point2d & p2, const cv::Point2d & q1, const cv::Point2d & q2)
{
  const cv::Point2d r = p2 - p1;
  const cv::Point2d s = q2 - q1;
  const double denominator = r.x * s.y - r.y * s.x;
  if (std::abs(denominator) < 1e-9 * cv::norm(r) * cv::norm(s)) {return std::nullopt;}
  const cv::Point2d w = q1 - p1;
  return p1 + r * ((w.x * s.y - w.y * s.x) / denominator);
}


// How colorful each pixel is (0-255): the spread between its largest and smallest channel,
// over its brightness. Dark pixels divide by neutral_floor instead, since a few levels of
// noise there would look like a lot of color.
cv::Mat make_saturation(
  const cv::Mat & brightness, const cv::Mat & darkest, const PickupDetectorConfig & config)
{
  cv::Mat spread, floored, saturation;
  cv::subtract(brightness, darkest, spread);
  cv::max(brightness, cv::Scalar(config.neutral_floor), floored);
  cv::divide(spread, floored, saturation, 255.0);
  return saturation;
}

// The GCP's black and white are both colorless, and grass and dirt aren't, so the whole GCP
// is one colorless square: the printed number doesn't change it, and the red box only
// leaves a hole in it
cv::Mat make_neutral_mask(const cv::Mat & saturation, const PickupDetectorConfig & config)
{
  cv::Mat mask = saturation < config.max_neutral_saturation * 255.0;
  clean_mask(mask, config.morph_kernel_size);
  return mask;
}

cv::Point2d map_unit(const cv::Matx33d & H, double x, double y)
{
  const cv::Vec3d v = H * cv::Vec3d(x, y, 1.0);
  return {v[0] / v[2], v[1] / v[2]};
}

// Pixels spread over the triangle (p, q, center of the unit square), with the unit square
// mapped onto the image by H. Keeps off the edges and the middle, where the box sits. Empty
// if most of it is outside the image.
std::vector<cv::Point> triangle_samples(
  const cv::Matx33d & H, const cv::Point2d & p, const cv::Point2d & q, const cv::Size & size)
{
  constexpr int kSteps = 8;
  const cv::Point2d apex(0.5, 0.5);
  std::vector<cv::Point> points;
  int samples = 0;
  for (int i = 1; i < kSteps; ++i) {
    for (int j = 1; i + j < kSteps; ++j) {
      if (i + j < 3) {continue;}
      const cv::Point2d unit = apex + (p - apex) * (static_cast<double>(i) / kSteps) +
        (q - apex) * (static_cast<double>(j) / kSteps);
      const cv::Point2d pixel = map_unit(H, unit.x, unit.y);
      const cv::Point at(static_cast<int>(std::lround(pixel.x)), static_cast<int>(std::lround(pixel.y)));
      ++samples;
      if (at.x < 0 || at.y < 0 || at.x >= size.width || at.y >= size.height) {continue;}
      points.push_back(at);
    }
  }
  if (points.size() * 2 < static_cast<size_t>(samples)) {points.clear();}
  return points;
}

double median(std::vector<double> values)
{
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

// One of the four triangles between the GCP's corners and its middle
struct Triangle
{
  double brightness = 0.0;   // Medians (0-255): largest channel
  double luma = 0.0;         // 0.299 R + 0.587 G + 0.114 B: blue counts little
  double saturation = 0.0;
  double greenness = 0.0;    // G above both R and B; negative when it isn't the largest
};

std::optional<Triangle> measure_triangle(
  const cv::Matx33d & H, const cv::Point2d & p, const cv::Point2d & q,
  const cv::Mat & brightness, const cv::Mat & saturation, const cv::Mat (&channels)[3])
{
  const std::vector<cv::Point> points = triangle_samples(H, p, q, brightness.size());
  if (points.empty()) {return std::nullopt;}
  std::vector<double> v, y, s, g;
  for (const cv::Point & at : points) {
    v.push_back(brightness.at<uchar>(at));
    s.push_back(saturation.at<uchar>(at));
    const double blue = channels[0].at<uchar>(at);
    const double green = channels[1].at<uchar>(at);
    const double red = channels[2].at<uchar>(at);
    y.push_back(0.299 * red + 0.587 * green + 0.114 * blue);
    g.push_back(green - std::max(blue, red));
  }
  return Triangle{median(v), median(y), median(s), median(g)};
}

// A four-sided outline that might be the GCP, and how much of it was colorless
struct Candidate
{
  Contour quad;
  double fill = 0.0;   // Colorless area / the four-sided fit's area
};

// Four convex corners fitting the hull, or empty
Contour fit_quad(const Contour & hull)
{
  Contour quad;
  cv::approxPolyDP(hull, quad, 0.06 * cv::arcLength(hull, true), true);
  if (quad.size() != 4 || !cv::isContourConvex(quad)) {quad.clear();}
  return quad;
}

// Median brightness of a colorless piece: at its middle and halfway out to each corner of its
// hull, so a printed number on a white triangle doesn't decide it
double piece_brightness(const Contour & hull, const cv::Mat & brightness)
{
  const cv::Moments m = cv::moments(hull);
  if (m.m00 <= 0.0) {return 0.0;}
  const cv::Point2d middle(m.m10 / m.m00, m.m01 / m.m00);
  std::vector<double> values;
  const auto sample = [&](const cv::Point2d & p) {
      const cv::Point at(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
      if (at.x >= 0 && at.y >= 0 && at.x < brightness.cols && at.y < brightness.rows) {
        values.push_back(brightness.at<uchar>(at));
      }
    };
  sample(middle);
  for (const cv::Point & corner : hull) {sample((middle + cv::Point2d(corner)) / 2.0);}
  return values.empty() ? 0.0 : median(values);
}

// A colorless piece that might be one of the GCP's white triangles
struct Piece
{
  Contour hull;
  double area = 0.0;
  double brightness = 0.0;
};

// Outlines from the colorless mask: each outline on its own (the whole GCP, or the white
// bow-tie when the black looks blue), and pairs of bright pieces (the bow-tie cut in two by
// the box, which also cuts the tips off, so a piece can have three corners or four)
std::vector<Candidate> find_candidates(
  const cv::Mat & neutral_mask, const cv::Mat & brightness, const PickupDetectorConfig & config)
{
  const double min_area = config.min_square_side_px * config.min_square_side_px;
  std::vector<Candidate> candidates;
  std::vector<Piece> pieces;
  for (const Contour & contour : find_contours(neutral_mask, kMinContourPoints)) {
    const double area = cv::contourArea(contour);
    // A white triangle is a quarter of the GCP; perspective and the box make it a bit smaller
    if (area < min_area / 6.0) {continue;}
    Contour hull;
    cv::convexHull(contour, hull);
    Contour quad = fit_quad(hull);
    if (!quad.empty()) {
      const double fill = area / cv::contourArea(quad);
      candidates.push_back(Candidate{std::move(quad), fill});
    }
    const double piece_v = piece_brightness(hull, brightness);
    if (piece_v >= config.min_white_brightness) {pieces.push_back(Piece{std::move(hull), area, piece_v});}
  }
  // Only the brightest few: a grassy frame has many colorless patches, but white is brightest
  constexpr size_t kMaxPieces = 10;
  if (pieces.size() > kMaxPieces) {
    std::nth_element(
      pieces.begin(), pieces.begin() + kMaxPieces, pieces.end(),
      [](const Piece & a, const Piece & b) {return a.brightness > b.brightness;});
    pieces.resize(kMaxPieces);
  }
  for (size_t i = 0; i < pieces.size(); ++i) {
    for (size_t j = i + 1; j < pieces.size(); ++j) {
      const double a = pieces[i].area;
      const double b = pieces[j].area;
      if (std::max(a, b) > 2.0 * std::min(a, b)) {continue;}
      Contour both = pieces[i].hull;
      both.insert(both.end(), pieces[j].hull.begin(), pieces[j].hull.end());
      Contour hull;
      cv::convexHull(both, hull);
      Contour quad = fit_quad(hull);
      if (quad.empty()) {continue;}
      const double fill = (a + b) / cv::contourArea(quad);
      candidates.push_back(Candidate{std::move(quad), fill});
    }
  }
  return candidates;
}

// Colorless outlines with the GCP's X inside: of the four triangles between the corners and
// the middle, one opposite pair dark and the other light. The light pair (white) must be
// colorless. The dark pair (black) must be colorless or, when it looks blue, at least not
// grass-green. That leaves out the bullseye's sheet (red rings), patches of dry grass (green
// between), and two white things with grass between them.
std::vector<Gcp> find_squares(
  const cv::Mat & neutral_mask, const cv::Mat & brightness, const cv::Mat & saturation,
  const cv::Mat (&channels)[3], const PickupDetectorConfig & config, PickupDebugInfo * debug)
{
  std::vector<Gcp> squares;
  const double min_area = config.min_square_side_px * config.min_square_side_px;
  const double max_saturation = config.max_neutral_saturation * 255.0;
  for (const Candidate & candidate : find_candidates(neutral_mask, brightness, config)) {
    const Contour & quad = candidate.quad;
    const double quad_area = cv::contourArea(quad);
    if (candidate.fill < config.min_bowtie_fill || quad_area < min_area) {continue;}
    double sides[4];
    for (int i = 0; i < 4; ++i) {sides[i] = cv::norm(quad[i] - quad[(i + 1) % 4]);}
    if (*std::max_element(sides, sides + 4) >
      config.max_square_aspect * *std::min_element(sides, sides + 4))
    {
      continue;
    }

    const cv::Point2f unit_corners[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    const cv::Point2f image_corners[4] = {quad[0], quad[1], quad[2], quad[3]};
    const cv::Matx33d H = cv::getPerspectiveTransform(unit_corners, image_corners);
    std::array<Triangle, 4> t;
    bool inside = true;
    for (int i = 0; i < 4 && inside; ++i) {
      const std::optional<Triangle> measured = measure_triangle(
        H, unit_corners[i], unit_corners[(i + 1) % 4], brightness, saturation, channels);
      inside = measured.has_value();
      if (measured) {t[i] = *measured;}
    }
    if (!inside) {continue;}
    // One opposite pair is the black triangles, the other the white
    enum class X {kNone, kColorless, kBlueBlack};
    const auto is_x = [&](int dark_1, int dark_2, int light_1, int light_2) {
        if (t[light_1].saturation > max_saturation || t[light_2].saturation > max_saturation) {
          return X::kNone;
        }
        const bool colorless =
          t[dark_1].saturation <= max_saturation && t[dark_2].saturation <= max_saturation;
        // Blue black's largest channel is blue, which can be nearly as bright as the white:
        // compare luma, which counts blue little
        const auto level = [colorless](const Triangle & tri) {
            return colorless ? tri.brightness : tri.luma;
          };
        const double dark = std::max(level(t[dark_1]), level(t[dark_2]));
        const double light = std::min(level(t[light_1]), level(t[light_2]));
        if (light - dark < config.min_pattern_contrast || dark > config.max_dark_to_light * light) {
          return X::kNone;
        }
        if (colorless) {return X::kColorless;}
        const auto black = [&](const Triangle & d) {
            return d.saturation <= max_saturation || d.greenness <= config.max_dark_greenness;
          };
        return black(t[dark_1]) && black(t[dark_2]) ? X::kBlueBlack : X::kNone;
      };
    X x = is_x(0, 2, 1, 3);
    if (x == X::kNone) {x = is_x(1, 3, 0, 2);}
    if (x == X::kNone) {continue;}
    // All colorless: the whole GCP is the outline, so it fills its square (as before the
    // bow-tie was allowed). Blue black: the outline is just the white bow-tie.
    if (x == X::kColorless &&
      (candidate.fill < config.min_square_fill || candidate.fill * quad_area < min_area))
    {
      continue;
    }
    if (debug) {debug->squares.push_back(quad);}

    // The center is where the diagonals cross, which holds under perspective
    const UndistortedContour corners = undistort(quad, config);
    const std::optional<cv::Point2d> center =
      intersect_lines(corners[0], corners[2], corners[1], corners[3]);
    if (!center) {continue;}
    double side = 0.0;
    for (int i = 0; i < 4; ++i) {side += cv::norm(corners[i] - corners[(i + 1) % 4]) / 4.0;}
    squares.push_back(Gcp{*center, side, {corners[0], corners[1], corners[2], corners[3]}});
  }
  return squares;
}

// Fraction of red in the middle of the GCP, where the box sits
double red_at_center(const Gcp & gcp, const cv::Mat & red_mask, const PickupDetectorConfig & config)
{
  const cv::Point2f unit_corners[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  const cv::Point2f corners[4] = {
    gcp.corners[0], gcp.corners[1], gcp.corners[2], gcp.corners[3]};
  const cv::Matx33d H = cv::getPerspectiveTransform(unit_corners, corners);
  const cv::Matx33d & k = config.camera_matrix;
  // A square twice the box's length across, so the box covers about the same share of it
  // whatever the GCP's size
  const double width = std::clamp(2.0 * config.box_length / config.gcp_side, 0.1, 0.4);
  std::vector<cv::Point3d> rays;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      const cv::Point2d point = map_unit(
        H, 0.5 + width * (i / 6.0 - 0.5), 0.5 + width * (j / 6.0 - 0.5));
      rays.emplace_back((point.x - k(0, 2)) / k(0, 0), (point.y - k(1, 2)) / k(1, 1), 1.0);
    }
  }
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(
    rays, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 0.0), k, config.dist_coeffs, pixels);
  int inside = 0;
  int red = 0;
  for (const cv::Point2d & pixel : pixels) {
    const cv::Point at(static_cast<int>(std::lround(pixel.x)), static_cast<int>(std::lround(pixel.y)));
    if (at.x < 0 || at.y < 0 || at.x >= red_mask.cols || at.y >= red_mask.rows) {continue;}
    ++inside;
    red += red_mask.at<uchar>(at) > 0;
  }
  return inside > 0 ? static_cast<double>(red) / inside : 0.0;
}

// There's one GCP, but a look-alike patch can pass too: take the one with the box on it, or
// else the biggest. With the box gone, the GCP is still reported, so the mission can see
// that it's empty.
std::optional<Gcp> choose_gcp(
  const std::vector<Gcp> & gcps, const cv::Mat & raw_red_mask, const PickupDetectorConfig & config,
  PickupDebugInfo * debug)
{
  std::optional<Gcp> best;
  bool best_has_box = false;
  for (const Gcp & gcp : gcps) {
    const double evidence = red_at_center(gcp, raw_red_mask, config);
    if (debug) {debug->box_evidence.push_back(evidence);}
    const bool has_box = evidence >= config.min_box_evidence;
    if (!best || (has_box && !best_has_box) ||
      (has_box == best_has_box && gcp.side_px > best->side_px))
    {
      best = gcp;
      best_has_box = has_box;
    }
  }
  return best;
}

// Box

// Same redness as the bullseye detector: (R - max(G, B)) / R, scaled to 0-255. Not cleaned
// up, so a box only a few pixels across still counts at the GCP's center.
cv::Mat make_red_mask(const cv::Mat (&channels)[3], const PickupDetectorConfig & config)
{
  const cv::Mat & red = channels[2];
  cv::Mat max_green_blue;
  cv::max(channels[1], channels[0], max_green_blue);
  cv::Mat excess;
  cv::subtract(red, max_green_blue, excess);   // 8-bit math: negative results become 0
  cv::Mat redness;
  cv::divide(excess, red, redness, 255.0);
  redness.setTo(0, red < config.min_brightness);

  return redness >= config.min_redness * 255.0;
}

// Red patches shaped like the box's top: nearly filling a rectangle of the box's proportions
std::vector<Box> find_box_candidates(
  const cv::Mat & red_mask, const PickupDetectorConfig & config, PickupDebugInfo * debug)
{
  const double expected_aspect = config.box_length / config.box_width;
  std::vector<Box> candidates;
  for (const Contour & contour :
    find_contours(red_mask, static_cast<size_t>(config.min_box_points)))
  {
    const cv::Rect bounds = cv::boundingRect(contour);
    const bool ignored = std::any_of(
      config.ignore_regions.begin(), config.ignore_regions.end(),
      [&bounds](const cv::Rect & region) {return (bounds & region).area() > 0;});
    if (ignored) {continue;}
    const UndistortedContour points = undistort(contour, config);
    const cv::RotatedRect rect = cv::minAreaRect(points);
    const double length = std::max(rect.size.width, rect.size.height);
    const double width = std::min(rect.size.width, rect.size.height);
    if (length < config.min_box_length_px || width < 2.0) {continue;}
    if (cv::contourArea(points) / (length * width) < config.min_box_fill) {continue;}
    if (std::abs(length / width / expected_aspect - 1.0) > config.max_box_aspect_error) {
      continue;
    }
    if (debug) {debug->box_candidates.push_back(rect);}
    cv::Point2f corners[4];
    rect.points(corners);
    cv::Point2d axis = corners[1] - corners[0];
    if (cv::norm(corners[2] - corners[1]) > cv::norm(axis)) {axis = corners[2] - corners[1];}
    candidates.push_back(Box{rect.center, length, width, axis / cv::norm(axis)});
  }
  return candidates;
}

std::optional<Box> choose_box(
  const std::vector<Box> & candidates, const std::optional<Gcp> & gcp, bool any_gcp_in_view,
  const std::optional<Box> & last_box, double focal_px, const PickupDetectorConfig & config)
{
  // With the GCP in view the box must be at its center, the right size for it. If it
  // isn't, the box isn't there.
  if (gcp) {
    const double expected_length = config.box_length / config.gcp_side * gcp->side_px;
    std::optional<Box> best;
    double best_offset = config.max_box_offset * gcp->side_px;
    for (const Box & box : candidates) {
      if (std::abs(box.length_px / expected_length - 1.0) > config.max_box_size_error) {continue;}
      const double offset = cv::norm(box.center - gcp->center);
      if (offset <= best_offset) {
        best = box;
        best_offset = offset;
      }
    }
    return best;
  }
  // A GCP in view, but no box at the middle of any: a red patch elsewhere isn't the box
  if (any_gcp_in_view) {return std::nullopt;}

  // Otherwise follow the box from the last frame: about the same size, barely moved
  if (last_box) {
    std::optional<Box> best;
    double best_move = config.max_box_move * last_box->length_px + 2.0;
    for (const Box & box : candidates) {
      const double size_change = std::abs(box.length_px / last_box->length_px - 1.0);
      const double move = cv::norm(box.center - last_box->center);
      if (size_change <= config.max_box_size_change && move <= best_move) {
        best = box;
        best_move = move;
      }
    }
    if (best) {return best;}
  }

  // Or take the only box-shaped patch close enough that the GCP can't be in view
  std::optional<Box> lone;
  for (const Box & box : candidates) {
    if (config.box_length * focal_px / box.length_px > config.max_box_depth) {continue;}
    if (lone) {return std::nullopt;}
    lone = box;
  }
  return lone;
}

cv::Point2d ray_to_raw_pixel(
  const cv::Point2d & ray, const cv::Matx33d & camera_matrix,
  const std::vector<double> & dist_coeffs)
{
  const std::vector<cv::Point3d> rays{{ray.x, ray.y, 1.0}};
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(
    rays, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 0.0), camera_matrix, dist_coeffs, pixels);
  return pixels[0];
}

}  // namespace

PickupDetector::PickupDetector(const PickupDetectorConfig & config)
: config_(config) {}

std::optional<PickupDetection> PickupDetector::detect(
  const cv::Mat & bgr,
  PickupDebugInfo * debug,
  const std::optional<Box> & last_box) const
{
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::invalid_argument("PickupDetector::detect expects a non-empty CV_8UC3 image");
  }
  const cv::Matx33d & camera_matrix = config_.camera_matrix;
  const double focal_px = (camera_matrix(0, 0) + camera_matrix(1, 1)) / 2.0;

  cv::Mat channels[3];
  cv::split(bgr, channels);
  cv::Mat brightness, darkest;
  cv::max(channels[0], channels[1], brightness);
  cv::max(brightness, channels[2], brightness);
  cv::min(channels[0], channels[1], darkest);
  cv::min(darkest, channels[2], darkest);

  const cv::Mat saturation = make_saturation(brightness, darkest, config_);
  const cv::Mat neutral_mask = make_neutral_mask(saturation, config_);
  const std::vector<Gcp> gcps =
    find_squares(neutral_mask, brightness, saturation, channels, config_, debug);

  const cv::Mat raw_red_mask = make_red_mask(channels, config_);
  const std::optional<Gcp> gcp = choose_gcp(gcps, raw_red_mask, config_, debug);
  cv::Mat red_mask = raw_red_mask.clone();
  clean_mask(red_mask, config_.morph_kernel_size);
  const std::optional<Box> box = choose_box(
    find_box_candidates(red_mask, config_, debug), gcp, !gcps.empty(), last_box, focal_px,
    config_);

  if (debug) {
    debug->neutral_mask = neutral_mask;
    debug->red_mask = red_mask;
  }
  if (!gcp && !box) {return std::nullopt;}

  PickupDetection detection;
  detection.gcp = gcp;
  detection.box = box;
  const cv::Point2d center = box ? box->center : gcp->center;
  detection.center_normalized = cv::Point2d(
    (center.x - camera_matrix(0, 2)) / camera_matrix(0, 0),
    (center.y - camera_matrix(1, 2)) / camera_matrix(1, 1));
  detection.center_px = ray_to_raw_pixel(
    detection.center_normalized, camera_matrix, config_.dist_coeffs);
  if (box) {
    detection.height_above_ground = config_.box_height;
    detection.box_size_normalized = std::sqrt(box->length_px * box->width_px) / 2.0 / focal_px;
    const cv::Point2d end = box->center + box->axis * (box->length_px / 2.0);
    detection.axis_end_normalized = cv::Point2d(
      (end.x - camera_matrix(0, 2)) / camera_matrix(0, 0),
      (end.y - camera_matrix(1, 2)) / camera_matrix(1, 1));
  }
  return detection;
}

}  // namespace perception
