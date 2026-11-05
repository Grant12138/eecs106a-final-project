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
  double max_fit_error = 0.03;
  double max_center_offset = 0.15;
  int min_edges = 3;
  int expected_edges = 9;

  cv::Matx33d camera_matrix = cv::Matx33d::eye();
  std::vector<double> dist_coeffs;
};

struct BullseyeDetection
{
  cv::Point2d center_px;
  cv::Point2d center_normalized;   // Center as a ray direction: [x, y, 1]
  int num_edges = 0;
  double outer_radius_px = 0.0;
  double confidence = 0.0;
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
  std::optional<BullseyeDetection> detect(const cv::Mat & bgr, DebugInfo * debug = nullptr) const;

private:
  BullseyeDetectorConfig config_;
};

}  // namespace perception
