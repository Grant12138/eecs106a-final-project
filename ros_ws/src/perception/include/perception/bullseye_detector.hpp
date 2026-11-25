#pragma once

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace perception
{

// Settings for BullseyeDetector. So far the parameters are starting points, so need tuning
struct BullseyeDetectorConfig
{
  int min_brightness = 40;
  double min_redness = 0.25;
  int morph_kernel_size = 3;
  int min_contour_points = 20;
  double max_axis_ratio = 2.5;
  double max_fit_error = 0.05;
  double max_center_offset = 0.15;
  int min_edges = 3;
  int expected_edges = 9;
  double max_dot_ratio_error = 0.15;
  double max_dot_size_change = 0.25;

  cv::Matx33d camera_matrix = cv::Matx33d::eye();
  std::vector<double> dist_coeffs;
};

// The red center dot in one frame, in undistorted pixels
struct Dot
{
  cv::Point2d center;
  double radius_px = 0.0;
};

struct BullseyeDetection
{
  cv::Point2d center_px;
  cv::Point2d center_normalized;   // Center as a ray direction: [x, y, 1]
  int num_edges = 0;
  double outer_radius_px = 0.0;
  double confidence = 0.0;
  std::optional<Dot> dot;   // Empty if the dot couldn't be told apart from the rings
  double dot_radius_normalized = 0.0;   // Divided by the focal length; 0 without a dot
};

struct DebugInfo
{
  cv::Mat redness;
  double red_threshold = 0.0;
  cv::Mat red_mask;
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::RotatedRect> ellipses;
  std::vector<cv::RotatedRect> target_ellipses;
};

class BullseyeDetector
{
public:
  explicit BullseyeDetector(const BullseyeDetectorConfig & config);

  // Near the ground too few rings fit in the image. Passing the dot from a recent frame
  // lets the detector follow the dot alone.
  std::optional<BullseyeDetection> detect(
    const cv::Mat & bgr,
    DebugInfo * debug = nullptr,
    const std::optional<Dot> & last_dot = std::nullopt) const;

private:
  BullseyeDetectorConfig config_;
};

}  // namespace perception
