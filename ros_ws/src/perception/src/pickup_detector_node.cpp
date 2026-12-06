#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <interfaces/msg/target_detection.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include <perception/pickup_detector.hpp>

namespace perception
{
using interfaces::msg::TargetDetection;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

// Finds the pickup box on its GCP and publishes it as a TargetDetection on
// pickup_detection, so a second target_estimator can place it on the ground
class PickupDetectorNode : public rclcpp::Node
{
public:
  explicit PickupDetectorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("pickup_detector", options)
  {
    config_.gcp_side = declare_parameter("gcp_side", config_.gcp_side);
    config_.max_neutral_saturation =
      declare_parameter("max_neutral_saturation", config_.max_neutral_saturation);
    config_.min_square_side_px = declare_parameter("min_square_side_px", config_.min_square_side_px);
    config_.neutral_floor = declare_parameter("neutral_floor", config_.neutral_floor);
    config_.min_square_fill = declare_parameter("min_square_fill", config_.min_square_fill);
    config_.min_white_brightness =
      declare_parameter("min_white_brightness", config_.min_white_brightness);
    config_.min_bowtie_fill = declare_parameter("min_bowtie_fill", config_.min_bowtie_fill);
    config_.max_bowtie_fill = declare_parameter("max_bowtie_fill", config_.max_bowtie_fill);
    config_.max_dark_tint = declare_parameter("max_dark_tint", config_.max_dark_tint);
    config_.max_square_aspect = declare_parameter("max_square_aspect", config_.max_square_aspect);
    config_.min_pattern_contrast =
      declare_parameter("min_pattern_contrast", config_.min_pattern_contrast);
    config_.min_box_evidence = declare_parameter("min_box_evidence", config_.min_box_evidence);
    config_.max_dark_to_light = declare_parameter("max_dark_to_light", config_.max_dark_to_light);
    config_.morph_kernel_size = declare_parameter("morph_kernel_size", config_.morph_kernel_size);
    config_.box_length = declare_parameter("box_length", config_.box_length);
    config_.box_width = declare_parameter("box_width", config_.box_width);
    config_.box_height = declare_parameter("box_height", config_.box_height);
    config_.min_brightness = declare_parameter("min_brightness", config_.min_brightness);
    config_.min_redness = declare_parameter("min_redness", config_.min_redness);
    config_.min_box_points = declare_parameter("min_box_points", config_.min_box_points);
    config_.min_box_length_px = declare_parameter("min_box_length_px", config_.min_box_length_px);
    config_.min_box_fill = declare_parameter("min_box_fill", config_.min_box_fill);
    config_.max_box_aspect_error =
      declare_parameter("max_box_aspect_error", config_.max_box_aspect_error);
    config_.max_box_size_error = declare_parameter("max_box_size_error", config_.max_box_size_error);
    config_.max_box_offset = declare_parameter("max_box_offset", config_.max_box_offset);
    config_.max_box_move = declare_parameter("max_box_move", config_.max_box_move);
    config_.max_box_size_change =
      declare_parameter("max_box_size_change", config_.max_box_size_change);
    config_.max_box_depth = declare_parameter("max_box_depth", config_.max_box_depth);
    // Rectangles as x_min, y_min, x_max, y_max in raw pixels, one after another
    const auto regions = declare_parameter("ignore_regions", std::vector<int64_t>{});
    if (regions.size() % 4 != 0) {
      throw std::invalid_argument("ignore_regions needs 4 numbers per rectangle");
    }
    for (size_t i = 0; i < regions.size(); i += 4) {
      config_.ignore_regions.emplace_back(
        cv::Point(static_cast<int>(regions[i]), static_cast<int>(regions[i + 1])),
        cv::Point(static_cast<int>(regions[i + 2]), static_cast<int>(regions[i + 3])));
    }
    max_box_age_ = declare_parameter("max_box_age", max_box_age_);

    // Run only during this leg of the mission (pickup by default), as the mission
    // announces on mission/leg: on the other leg, frames are skipped. Until the mission says
    // which leg it's on (or without a mission), it always runs. Empty: always run.
    leg_ = declare_parameter("leg", std::string("pickup"));
    leg_sub_ = create_subscription<std_msgs::msg::String>(
      "mission/leg", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String::ConstSharedPtr & msg) {on_leg(msg->data);});

    const auto newest_only = rclcpp::SensorDataQoS().keep_last(1);
    detection_pub_ = create_publisher<TargetDetection>("pickup_detection", 10);
    camera_info_sub_ = create_subscription<CameraInfo>(
      "camera/camera_info", newest_only,
      [this](const CameraInfo::ConstSharedPtr & msg) {on_camera_info(*msg);});
    image_sub_ = create_subscription<Image>(
      "camera/image_raw", newest_only,
      [this](const Image::ConstSharedPtr & msg) {on_image(msg);});
    RCLCPP_INFO(
      get_logger(), "Looking for a %.2f m GCP with a %.3f x %.3f x %.3f m box on it",
      config_.gcp_side, config_.box_length, config_.box_width, config_.box_height);
  }

private:
  void on_camera_info(const CameraInfo & info)
  {
    if (detector_) {return;}
    // cv::undistortPoints can't undo the fisheye model, which ROS calls "equidistant"
    const bool supported_model = info.distortion_model == "plumb_bob" ||
      info.distortion_model == "rational_polynomial";
    if (info.k[0] <= 0.0 || !supported_model) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera_info has no usable calibration (focal length %.1f, model '%s')",
        info.k[0], info.distortion_model.c_str());
      return;
    }
    config_.camera_matrix = cv::Matx33d(info.k.data());
    config_.dist_coeffs = info.d;
    calibrated_width_ = info.width;
    calibrated_height_ = info.height;
    detector_.emplace(config_);
    RCLCPP_INFO(get_logger(), "Using calibration for %ux%u", calibrated_width_, calibrated_height_);
  }

  void on_leg(const std::string & leg)
  {
    const bool active = leg_.empty() || leg == leg_;
    if (active == active_.exchange(active)) {return;}
    if (active) {
      RCLCPP_INFO(get_logger(), "Mission on the %s leg: detecting", leg.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "Mission on the %s leg: idle until the %s leg", leg.c_str(), leg_.c_str());
    }
  }

  void on_image(const Image::ConstSharedPtr & msg)
  {
    if (!active_) {return;}  // Not this detector's leg: no CPU spent, nothing published
    TargetDetection output;
    output.header = msg->header;
    output.detected = false;

    const std::optional<PickupDetection> detection = run_detector(msg);
    if (detection) {
      output.detected = true;
      output.ray_x = detection->center_normalized.x;
      output.ray_y = detection->center_normalized.y;
      output.outer_radius_px = detection->gcp ? detection->gcp->side_px / 2.0 : 0.0;
      output.confidence = detection->box ? 1.0 : 0.5;
      output.dot_radius = detection->box_size_normalized;
      output.height_above_ground = detection->height_above_ground;
      if (detection->axis_end_normalized) {
        output.has_axis = true;
        output.axis_ray_x = detection->axis_end_normalized->x;
        output.axis_ray_y = detection->axis_end_normalized->y;
      }
    }
    if (detection && detection->box) {
      last_box_ = detection->box;
      last_box_time_ = msg->header.stamp;
    }
    detection_pub_->publish(output);
  }

  // The last box seen, unless it's too old to look for in an image taken at this time
  std::optional<Box> recent_box(const rclcpp::Time & time) const
  {
    if (!last_box_) {return std::nullopt;}
    const double age = (time - last_box_time_).seconds();
    if (age < 0.0 || age > max_box_age_) {return std::nullopt;}
    return last_box_;
  }

  std::optional<PickupDetection> run_detector(const Image::ConstSharedPtr & msg)
  {
    if (!detector_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for a calibrated camera_info");
      return std::nullopt;
    }
    if (msg->width != calibrated_width_ || msg->height != calibrated_height_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Image is %ux%u but the calibration is for %ux%u",
        msg->width, msg->height, calibrated_width_, calibrated_height_);
      return std::nullopt;
    }
    try {
      const cv_bridge::CvImageConstPtr image =
        cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
      return detector_->detect(image->image, nullptr, recent_box(msg->header.stamp));
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Detection failed: %s", error.what());
      return std::nullopt;
    }
  }

  PickupDetectorConfig config_;
  std::optional<PickupDetector> detector_;
  uint32_t calibrated_width_ = 0;
  uint32_t calibrated_height_ = 0;
  double max_box_age_ = 0.3;   // s
  std::optional<Box> last_box_;
  rclcpp::Time last_box_time_{0, 0, RCL_ROS_TIME};
  std::string leg_;
  std::atomic<bool> active_{true};  // Set from mission/leg; read from the image callback

  rclcpp::Publisher<TargetDetection>::SharedPtr detection_pub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr leg_sub_;
};
}  // namespace perception

RCLCPP_COMPONENTS_REGISTER_NODE(perception::PickupDetectorNode)
