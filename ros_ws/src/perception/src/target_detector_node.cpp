#include <exception>
#include <memory>
#include <optional>

#include <cv_bridge/cv_bridge.hpp>
#include <interfaces/msg/target_detection.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <perception/bullseye_detector.hpp>

namespace perception
{
using interfaces::msg::TargetDetection;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

class TargetDetectorNode : public rclcpp::Node
{
public:
  explicit TargetDetectorNode(const rclcpp::NodeOptions & options) : rclcpp::Node("target_detector", options)
  {
    config_.min_brightness = declare_parameter("min_brightness", config_.min_brightness);
    config_.min_redness = declare_parameter("min_redness", config_.min_redness);
    config_.morph_kernel_size = declare_parameter("morph_kernel_size", config_.morph_kernel_size);
    config_.min_contour_points = declare_parameter("min_contour_points", config_.min_contour_points);
    config_.max_axis_ratio = declare_parameter("max_axis_ratio", config_.max_axis_ratio);
    config_.max_fit_error = declare_parameter("max_fit_error", config_.max_fit_error);
    config_.max_center_offset = declare_parameter("max_center_offset", config_.max_center_offset);
    config_.min_edges = declare_parameter("min_edges", config_.min_edges);
    config_.expected_edges = declare_parameter("expected_edges", config_.expected_edges);

    const auto newest_only = rclcpp::SensorDataQoS().keep_last(1);
    detection_pub_ = create_publisher<TargetDetection>("target_detection", 10);
    camera_info_sub_ = create_subscription<CameraInfo>(
        "camera/camera_info",
        newest_only,
        [this](const CameraInfo::ConstSharedPtr & msg) {on_camera_info(*msg);}
    );
    image_sub_ = create_subscription<Image>(
        "camera/image_raw",
        newest_only,
        [this](const Image::ConstSharedPtr & msg) {on_image(msg);}
    );
  }

private:
  void on_camera_info(const CameraInfo & info)
  {
    if (detector_) return;

    // cv::undistortPoints can't undo the fisheye model, which ROS calls "equidistant"
    const bool supported_model = info.distortion_model == "plumb_bob" ||
      info.distortion_model == "rational_polynomial";
    if (info.k[0] <= 0.0 || !supported_model) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera_info has no usable calibration (focal length %.1f, model '%s')",
        info.k[0], info.distortion_model.c_str()
      );
      return;
    }

    config_.camera_matrix = cv::Matx33d(info.k.data());
    config_.dist_coeffs = info.d;
    calibrated_width_ = info.width;
    calibrated_height_ = info.height;
    detector_.emplace(config_);
    RCLCPP_INFO(get_logger(), "Using calibration for %ux%u", calibrated_width_, calibrated_height_);
  }

  void on_image(const Image::ConstSharedPtr & msg)
  {
    TargetDetection output;
    output.header = msg->header;
    output.detected = false;

    const std::optional<BullseyeDetection> detection = run_detector(msg);
    if (detection) {
      output.detected = true;
      output.ray_x = detection->center_normalized.x;
      output.ray_y = detection->center_normalized.y;
      output.num_edges = detection->num_edges;
      output.outer_radius_px = detection->outer_radius_px;
      output.confidence = detection->confidence;
    }
    detection_pub_->publish(output);
  }

  std::optional<BullseyeDetection> run_detector(const Image::ConstSharedPtr & msg)
  {
    if (!detector_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for a calibrated camera_info"
      );
      return std::nullopt;
    }
    if (msg->width != calibrated_width_ || msg->height != calibrated_height_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Image is %ux%u but the calibration is for %ux%u",
        msg->width, msg->height, calibrated_width_, calibrated_height_
      );
      return std::nullopt;
    }
    try {
      const cv_bridge::CvImageConstPtr image = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
      return detector_->detect(image->image);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Detection failed: %s", error.what()
      );
      return std::nullopt;
    }
  }

  BullseyeDetectorConfig config_;
  std::optional<BullseyeDetector> detector_;
  uint32_t calibrated_width_ = 0;
  uint32_t calibrated_height_ = 0;

  rclcpp::Publisher<TargetDetection>::SharedPtr detection_pub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
};
}  // namespace perception

RCLCPP_COMPONENTS_REGISTER_NODE(perception::TargetDetectorNode)
