#pragma once

#include <array>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace perception
{

// Settings for PickupDetector. Lengths are in meters, pixel values in undistorted pixels.
struct PickupDetectorConfig
{
  // Ground control point (GCP): a square whose two black triangles meet at its center. There
  // is one in the flying area, as there is one bullseye.
  double gcp_side = 0.6;
  // Found by its outline: black and white are both colorless, so the GCP is a
  // colorless square on colorful ground. Colorless: the smallest of B, G, R within
  // max_neutral_saturation x the largest.
  double max_neutral_saturation = 0.25;
  // Below this brightness, the spread is divided by it instead: in the black tarp a few
  // levels of noise would otherwise read as color
  double neutral_floor = 80.0;
  // Smaller squares are dry-grass look-alikes seen up close; the GCP is bigger than this from
  // up to about 9.5 m
  double min_square_side_px = 35.0;
  double min_square_fill = 0.8;         // Outline's area / area of its four-sided fit
  // The black triangles can look blue: the camera's white balance drifts over plain grass,
  // and the black reflects the sky (12/6). And pale grass next to the GCP can join its
  // colorless outline. So the white triangles are also looked for on their own: colorless and
  // at least min_white_brightness (0-255), which leaves pale grass as specks. They make a
  // bow-tie filling about half of the GCP's square, or two pieces if the box covers the point
  // where they meet; such outlines count with a fill between these.
  double min_white_brightness = 200.0;
  double min_bowtie_fill = 0.35;
  double max_bowtie_fill = 0.75;
  double max_square_aspect = 1.6;       // Longest side / shortest, allowing for perspective
  // The X inside: one opposite pair darker than the other by this much (0-255), and at most
  // this fraction as bright. The light pair must be colorless; the dark pair colorless too,
  // or bluish: blue below the larger of red and green by at most this (0-255). Grass (green),
  // the bullseye's rings (red) and dirt fail that.
  double min_pattern_contrast = 30.0;
  double max_dark_to_light = 0.7;
  double max_dark_tint = 8.0;
  // If more than one square passes (a look-alike), the one with at least this much red in its
  // middle, the box, wins. An empty GCP's middle has none; from 8 m the box gives about 8%.
  double min_box_evidence = 0.05;
  int morph_kernel_size = 3;

  // The box's top, red, seen from above, on the GCP's center
  double box_length = 0.069;
  double box_width = 0.046;
  double box_height = 0.0945;
  int min_brightness = 40;
  double min_redness = 0.3;
  int min_box_points = 12;
  // Smaller than this (about 2.5 m away) the box's center and size are too rough, so the
  // GCP's center is used
  double min_box_length_px = 15.0;
  double min_box_fill = 0.85;           // Contour area / area of its smallest enclosing rectangle
  // Long / short side within this fraction of the box's. A disc (the bullseye's dot) fails
  // both this and the fill check.
  double max_box_aspect_error = 0.3;
  double max_box_size_error = 0.5;      // Versus the size the GCP predicts
  double max_box_offset = 0.15;         // From the GCP's center, as a fraction of its side
  double max_box_move = 1.0;            // Between frames, in box lengths
  double max_box_size_change = 0.3;
  // Without the GCP or a recent box to go by, take a lone box-shaped red patch only if
  // its size puts it closer than this (m): very low, the GCP's corners are out of view
  double max_box_depth = 2.5;
  // Raw image areas that red patches can't be the box in: the drone's own landing legs,
  // whose red stripes look like the box's top
  std::vector<cv::Rect> ignore_regions;

  cv::Matx33d camera_matrix = cv::Matx33d::eye();
  std::vector<double> dist_coeffs;
};

// The GCP in one frame, in undistorted pixels
struct Gcp
{
  cv::Point2d center;
  double side_px = 0.0;
  std::array<cv::Point2d, 4> corners;
};

// The box's top in one frame, in undistorted pixels
struct Box
{
  cv::Point2d center;
  double length_px = 0.0;
  double width_px = 0.0;
  cv::Point2d axis{1.0, 0.0};   // Unit vector along the long side (either way along it)
};

struct PickupDetection
{
  cv::Point2d center_px;           // Raw image pixel
  cv::Point2d center_normalized;   // Center as a ray direction: [x, y, 1]
  std::optional<Gcp> gcp;
  // If set, the center is the middle of the box's top, box_height above the ground.
  // Otherwise it's the GCP's center, on the ground.
  std::optional<Box> box;
  double height_above_ground = 0.0;
  // sqrt(length x width) / 2 of the box's top over the focal length; 0 without the box
  double box_size_normalized = 0.0;
  // With the box: the ray to the point half its length along its long side from the middle
  // of its top. With center_normalized, it gives which way the box points.
  std::optional<cv::Point2d> axis_end_normalized;
};

struct PickupDebugInfo
{
  cv::Mat neutral_mask;
  cv::Mat red_mask;
  std::vector<std::vector<cv::Point>> squares;
  std::vector<double> box_evidence;   // Red share at the middle of each GCP found
  std::vector<cv::RotatedRect> box_candidates;
};

class PickupDetector
{
public:
  explicit PickupDetector(const PickupDetectorConfig & config);

  // Below about 1.3 m the GCP's corners leave the image. Passing the box from a recent
  // frame lets the detector keep following it.
  std::optional<PickupDetection> detect(
    const cv::Mat & bgr,
    PickupDebugInfo * debug = nullptr,
    const std::optional<Box> & last_box = std::nullopt) const;

private:
  PickupDetectorConfig config_;
};

}  // namespace perception
