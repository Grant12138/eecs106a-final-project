// PickupDetector on rendered camera images: each pixel's ray is traced to the ground and
// to the box's top, so the expected centers are exact even with tilt and lens distortion.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/pickup_detector.hpp"

namespace
{
using perception::PickupDetection;
using perception::PickupDetector;
using perception::PickupDetectorConfig;

constexpr double kPi = 3.14159265358979323846;

// The calibration in bringup/config/camera_info.yaml
const cv::Matx33d kCameraMatrix(552.29018, 0.0, 657.9871, 0.0, 554.23644, 350.85245, 0.0, 0.0, 1.0);
const std::vector<double> kDistortion{-0.050361, 0.116037, -0.004517, 0.000074, -0.071159};

struct Scene
{
  bool gcp = true;
  double gcp_side = 0.6;   // The GCPs in use; the detector's default too
  bool box = true;
  double box_length = 0.069;
  double box_width = 0.046;
  double box_height = 0.0945;
  double box_yaw = 0.0;                 // rad, from the GCP's x axis
  cv::Point2d box_offset{0.0, 0.0};     // m, from the GCP's center
  double sliver = 0.008;                // Yellow strip along one long edge of the top (m)
  // The black number and underline on the right white triangle, as on the 0.6 m GCPs, moved
  // left (toward the upper black triangle) by number_shift (m). At 0 the 0's corner comes
  // within 2 mm of that triangle; below 0 they overlap.
  bool number = false;
  double number_shift = 0.0;
  // Another GCP, without a box, centered here (m)
  std::optional<cv::Point2d> other_gcp;
  // The black triangles' color (BGR). In the afternoon of 12/6 they came out blue.
  cv::Vec3b black{35, 35, 38};
};

// Inside a rectangle with rounded corners, centered at (cx, cy)
bool in_rounded_rect(
  double x, double y, double cx, double cy, double half_width, double half_height, double radius)
{
  const double dx = std::max(std::abs(x - cx) - (half_width - radius), 0.0);
  const double dy = std::max(std::abs(y - cy) - (half_height - radius), 0.0);
  return std::abs(x - cx) <= half_width && std::abs(y - cy) <= half_height &&
         dx * dx + dy * dy <= radius * radius;
}

// The \"0\" and its underline, measured off a photo of a 0.6 m GCP and scaled to its size
bool in_number(double x, double y, const Scene & scene)
{
  const double k = scene.gcp_side / 0.6;
  x = x / k - scene.number_shift;
  y = y / k;
  if (x >= 0.115 && x <= 0.294 && y >= -0.08 && y <= -0.06) {return true;}
  return in_rounded_rect(x, y, 0.2015, 0.05, 0.0765, 0.095, 0.04) &&
         !in_rounded_rect(x, y, 0.2015, 0.05, 0.0415, 0.06, 0.005);
}

// World: x east, y north, z up, GCP centered at the origin with black triangles north and south
struct Camera
{
  cv::Vec3d position;
  cv::Matx33d R_wc;   // Camera to world
  std::vector<double> distortion;
};

cv::Matx33d rot_x(double a)
{
  return {1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a)};
}

cv::Matx33d rot_y(double a)
{
  return {std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a)};
}

cv::Matx33d rot_z(double a)
{
  return {std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1};
}

// Looking down with the top of the image toward north, then turned by yaw and tilted
Camera make_camera(
  cv::Vec3d position, double yaw_deg = 0.0, double tilt_x_deg = 0.0, double tilt_y_deg = 0.0,
  bool distorted = false)
{
  const cv::Matx33d down(1, 0, 0, 0, -1, 0, 0, 0, -1);
  const double d = kPi / 180.0;
  Camera camera;
  camera.position = position;
  camera.R_wc = rot_z(yaw_deg * d) * rot_x(tilt_x_deg * d) * rot_y(tilt_y_deg * d) * down;
  camera.distortion = distorted ? kDistortion : std::vector<double>(5, 0.0);
  return camera;
}

double noise(double x, double y)
{
  const double s = std::sin(x * 12.9898 + y * 78.233) * 43758.5453;
  return s - std::floor(s);
}

cv::Vec3b ground_color(double x, double y, const Scene & scene)
{
  const double half = scene.gcp_side / 2.0;
  if (scene.other_gcp) {
    const double ox = x - scene.other_gcp->x;
    const double oy = y - scene.other_gcp->y;
    if (std::abs(ox) <= half && std::abs(oy) <= half) {
      return std::abs(oy) > std::abs(ox) ? cv::Vec3b(35, 35, 38) : cv::Vec3b(225, 228, 230);
    }
  }
  if (scene.gcp && std::abs(x) <= half && std::abs(y) <= half) {
    if (scene.number && in_number(x, y, scene)) {return cv::Vec3b(30, 30, 32);}
    return std::abs(y) > std::abs(x) ? scene.black : cv::Vec3b(225, 228, 230);
  }
  const double n = noise(std::floor(x * 100.0), std::floor(y * 100.0));
  return cv::Vec3b(
    static_cast<uchar>(45 + 20 * n), static_cast<uchar>(100 + 50 * n),
    static_cast<uchar>(60 + 25 * n));
}

// Point in the box's frame: along its length, across its width
cv::Point2d to_box_frame(double x, double y, const Scene & scene)
{
  const cv::Point2d p(x - scene.box_offset.x, y - scene.box_offset.y);
  const double c = std::cos(scene.box_yaw);
  const double s = std::sin(scene.box_yaw);
  return {c * p.x + s * p.y, -s * p.x + c * p.y};
}

bool in_box(const cv::Point2d & q, const Scene & scene)
{
  return std::abs(q.x) <= scene.box_length / 2.0 && std::abs(q.y) <= scene.box_width / 2.0;
}

cv::Mat render(const Camera & camera, const Scene & scene)
{
  const int width = 1280;
  const int height = 720;
  std::vector<cv::Point2f> pixels;
  pixels.reserve(width * height);
  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {pixels.emplace_back(u + 0.5f, v + 0.5f);}
  }
  std::vector<cv::Point2f> rays;
  cv::undistortPoints(pixels, rays, kCameraMatrix, camera.distortion);

  cv::Mat image(height, width, CV_8UC3);
  const cv::Vec3d c = camera.position;
  for (int i = 0; i < width * height; ++i) {
    const cv::Vec3d d = camera.R_wc * cv::Vec3d(rays[i].x, rays[i].y, 1.0);
    cv::Vec3b color(120, 160, 120);
    if (d[2] < 0.0) {
      bool done = false;
      if (scene.box) {
        const double t = (scene.box_height - c[2]) / d[2];
        const cv::Point2d q = to_box_frame(c[0] + t * d[0], c[1] + t * d[1], scene);
        if (t > 0.0 && in_box(q, scene)) {
          const bool yellow = q.y > scene.box_width / 2.0 - scene.sliver;
          color = yellow ? cv::Vec3b(40, 200, 230) : cv::Vec3b(40, 40, 205);
          done = true;
        }
      }
      if (!done) {
        const double t = -c[2] / d[2];
        const double x = c[0] + t * d[0];
        const double y = c[1] + t * d[1];
        // The box's sides (not red) hide the ground under the box
        color = scene.box && in_box(to_box_frame(x, y, scene), scene) ?
          cv::Vec3b(185, 195, 200) : ground_color(x, y, scene);
      }
    }
    image.at<cv::Vec3b>(i / width, i % width) = color;
  }
  cv::GaussianBlur(image, image, cv::Size(0, 0), 0.8);
  return image;
}

// Where a world point should come out, as a ray [x, y, 1]
cv::Point2d expected_ray(const Camera & camera, cv::Vec3d point)
{
  const cv::Vec3d p = camera.R_wc.t() * (point - camera.position);
  return {p[0] / p[2], p[1] / p[2]};
}

PickupDetectorConfig make_config(const Camera & camera)
{
  PickupDetectorConfig config;
  config.camera_matrix = kCameraMatrix;
  config.dist_coeffs = camera.distortion;
  return config;
}

// Ray error in pixels (about focal length x the ray difference)
double error_px(const PickupDetection & detection, const cv::Point2d & expected)
{
  return cv::norm(detection.center_normalized - expected) * kCameraMatrix(0, 0);
}

TEST(PickupDetector, FindsTheGcpFromHigh)
{
  for (const double side : {0.6, 1.2}) {
  for (const Camera & camera : {
      make_camera({0.0, 0.0, 8.0}),
      make_camera({2.5, -1.5, 8.0}, 25.0, 3.0, -2.0),
      make_camera({-3.0, 1.0, 6.0}, 140.0, -6.0, 4.0, true)})
  {
    Scene scene;
    scene.gcp_side = side;
    PickupDetectorConfig config = make_config(camera);
    config.gcp_side = side;
    const PickupDetector detector(config);
    const auto detection = detector.detect(render(camera, scene));
    ASSERT_TRUE(detection);
    ASSERT_TRUE(detection->gcp);
    // The box is too small to use this high, so the center is the GCP's
    EXPECT_FALSE(detection->box);
    const double error = error_px(*detection, expected_ray(camera, {0.0, 0.0, 0.0}));
    std::printf(
      "%.1f m GCP, camera at %.1f m: GCP side %.0f px, center off by %.2f px\n", side,
      camera.position[2], detection->gcp->side_px, error);
    // 1.5 px is 2 cm on the ground from 8 m
    EXPECT_LT(error, 1.5);
    const double expected_side = 553.0 * side / camera.position[2];
    EXPECT_NEAR(detection->gcp->side_px, expected_side, 0.25 * expected_side);
  }
  }
}

// The 0.6 m GCPs in use: a number touching one triangle, and an underline near the other
TEST(PickupDetector, HandlesTheNumbered06mGcp)
{
  for (const double shift : {0.0, -0.01}) {
    for (const double height : {8.0, 6.0, 4.0, 2.0, 1.2}) {
      Scene scene;
      scene.gcp_side = 0.6;
      scene.number = true;
      scene.number_shift = shift;
      const Camera camera = make_camera({0.2, -0.15, height}, 20.0, 2.0, -1.0, true);
      PickupDetectorConfig config = make_config(camera);
      config.gcp_side = 0.6;
      const PickupDetector detector(config);
      const auto detection = detector.detect(render(camera, scene));
      const bool gcp = detection && detection->gcp;
      const bool box = detection && detection->box;
      double error = -1.0;
      if (detection) {
        const cv::Vec3d target(0.0, 0.0, box ? scene.box_height : 0.0);
        error = error_px(*detection, expected_ray(camera, target));
      }
      std::printf(
        "number shifted %+.2f m, camera at %.1f m: GCP %s, box %s, center off by %.2f px\n",
        shift, height, gcp ? "found" : "MISSED", box ? "found" : "-", error);
      EXPECT_TRUE(gcp) << "at " << height << " m";
      EXPECT_LT(error, 1.5 + (box ? 553.0 * scene.sliver / 2.0 / height : 0.0));
      EXPECT_EQ(box, height <= 2.5) << "at " << height << " m";
    }
  }
}

TEST(PickupDetector, FindsTheBoxOnTheGcp)
{
  Scene scene;
  scene.box_yaw = 0.3;
  scene.box_offset = {0.03, -0.02};
  const Camera camera = make_camera({0.3, -0.2, 1.8}, 60.0, 2.0, 3.0, true);
  const PickupDetector detector(make_config(camera));
  const auto detection = detector.detect(render(camera, scene));
  ASSERT_TRUE(detection);
  ASSERT_TRUE(detection->gcp);
  ASSERT_TRUE(detection->box);
  // The yellow strip isn't red, so the center shifts by half its width at most
  const double slack_px = 553.0 * scene.sliver / 2.0 / 1.7;
  EXPECT_LT(
    error_px(*detection, expected_ray(camera, {0.03, -0.02, scene.box_height})), slack_px + 1.0);
  EXPECT_DOUBLE_EQ(detection->height_above_ground, scene.box_height);
  // Its size gives the depth to within about 10%
  const double depth = std::sqrt(0.069 * 0.046) / 2.0 / detection->box_size_normalized;
  EXPECT_NEAR(depth, 1.8 - scene.box_height, 0.15 * 1.7);
}

// The angle between two directions, either way along each (0-90 degrees)
double axis_difference_deg(const cv::Point2d & a, const cv::Point2d & b)
{
  const double angle = std::atan2(a.x * b.y - a.y * b.x, a.dot(b)) * 180.0 / kPi;
  return std::abs(angle - 180.0 * std::round(angle / 180.0));
}

TEST(PickupDetector, ReportsWhichWayTheBoxPoints)
{
  for (const double box_yaw : {0.0, 0.5, 1.2, -0.9, 1.57}) {
    for (const Camera & camera : {
        make_camera({0.0, 0.0, 1.5}),
        make_camera({0.25, -0.15, 1.2}, 40.0, 3.0, -2.0, true),
        make_camera({-0.1, 0.2, 0.6}, -70.0, -2.0, 2.0, true)})
    {
      Scene scene;
      scene.box_yaw = box_yaw;
      const auto detection = PickupDetector(make_config(camera)).detect(render(camera, scene));
      ASSERT_TRUE(detection && detection->box && detection->axis_end_normalized)
        << "box at " << box_yaw << " rad, camera at " << camera.position[2] << " m";
      // Where the box's long side really points, seen from the camera
      const double h = scene.box_height;
      const cv::Point2d center = expected_ray(camera, {0.0, 0.0, h});
      const cv::Point2d along = expected_ray(
        camera, {0.03 * std::cos(box_yaw), 0.03 * std::sin(box_yaw), h}) - center;
      const cv::Point2d reported = *detection->axis_end_normalized - detection->center_normalized;
      EXPECT_LT(axis_difference_deg(reported, along), 3.0)
        << "box at " << box_yaw << " rad, camera at " << camera.position[2] << " m";
    }
  }
}

TEST(PickupDetector, FollowsTheBoxOnceTheGcpIsOutOfView)
{
  const Scene scene;
  // Low enough that neither of the 0.6 m GCP's triangles is whole in the image
  const Camera camera = make_camera({0.0, -0.1, 0.35}, 10.0, 1.0, 0.0, true);
  const PickupDetector detector(make_config(camera));
  const cv::Mat image = render(camera, scene);
  const cv::Point2d expected = expected_ray(camera, {0.0, 0.0, scene.box_height});

  // Alone, close enough that the GCP couldn't be in view
  const auto alone = detector.detect(image);
  ASSERT_TRUE(alone);
  EXPECT_FALSE(alone->gcp);
  ASSERT_TRUE(alone->box);
  EXPECT_LT(error_px(*alone, expected), 553.0 * scene.sliver / 2.0 / 0.25 + 1.0);

  // And from the last frame's box
  const auto followed = detector.detect(image, nullptr, alone->box);
  ASSERT_TRUE(followed);
  ASSERT_TRUE(followed->box);
  EXPECT_NEAR(followed->center_normalized.x, alone->center_normalized.x, 1e-9);
}

// What the mission checks after the pickup: the GCP, empty
TEST(PickupDetector, ReportsTheEmptyGcpOnceTheBoxIsGone)
{
  Scene scene;
  scene.box = false;
  const Camera camera = make_camera({0.1, 0.2, 2.0}, -30.0, 2.0, 0.0, true);
  const auto detection = PickupDetector(make_config(camera)).detect(render(camera, scene));
  ASSERT_TRUE(detection);
  ASSERT_TRUE(detection->gcp);
  EXPECT_FALSE(detection->box);
  EXPECT_EQ(detection->height_above_ground, 0.0);
  EXPECT_EQ(detection->box_size_normalized, 0.0);
  EXPECT_LT(error_px(*detection, expected_ray(camera, {0.0, 0.0, 0.0})), 1.0);
}

TEST(PickupDetector, IgnoresABoxAwayFromTheGcpCenter)
{
  Scene scene;
  scene.box_offset = {0.2, 0.0};   // On the right white triangle, not the center
  const Camera camera = make_camera({0.0, 0.0, 2.2});
  const auto detection = PickupDetector(make_config(camera)).detect(render(camera, scene));
  ASSERT_TRUE(detection);
  ASSERT_TRUE(detection->gcp);
  EXPECT_FALSE(detection->box);
}

// There's one GCP, but if a look-alike passes too, the square with the box on it wins
TEST(PickupDetector, PicksTheGcpWithTheBox)
{
  // An empty GCP-like square right below, looking bigger; the box's GCP off to the side
  Scene scene;
  scene.other_gcp = cv::Point2d(-2.5, -1.0);
  for (const double height : {8.0, 6.0, 4.0}) {
    const Camera camera = make_camera({-2.3, -0.9, height}, 15.0, 2.0, 1.0, true);
    const auto detection = PickupDetector(make_config(camera)).detect(render(camera, scene));
    ASSERT_TRUE(detection) << "at " << height << " m";
    ASSERT_TRUE(detection->gcp);
    EXPECT_LT(error_px(*detection, expected_ray(camera, {0.0, 0.0, 0.0})), 1.5)
      << "at " << height << " m";
  }
}

// 12/6, 13:04: the camera's white balance drifted over plain grass and the black looked blue
// (R 60, G 97, B 152), so only the white triangles were colorless
TEST(PickupDetector, FindsTheGcpWhenItsBlackLooksBlue)
{
  for (const cv::Vec3b & black : {cv::Vec3b(152, 97, 60), cv::Vec3b(110, 70, 45)}) {
    for (const bool box : {true, false}) {
      for (const Camera & camera : {
          make_camera({0.0, 0.0, 6.0}),
          make_camera({1.5, -1.0, 6.0}, 35.0, 3.0, -2.0, true),
          make_camera({0.3, 0.2, 4.0}, -20.0, 2.0, 1.0, true),
          make_camera({0.1, -0.1, 2.0}, 60.0, -2.0, 2.0, true)})
      {
        Scene scene;
        scene.black = black;
        scene.box = box;
        const PickupDetector detector(make_config(camera));
        const auto detection = detector.detect(render(camera, scene));
        const bool gcp = detection && detection->gcp;
        double error = -1.0;
        if (gcp && !detection->box) {
          error = error_px(*detection, expected_ray(camera, {0.0, 0.0, 0.0}));
        }
        std::printf(
          "black (%d, %d, %d), box %s, camera at %.1f m: GCP %s, center off by %.2f px\n",
          black[2], black[1], black[0], box ? "on" : "off", camera.position[2],
          gcp ? "found" : "MISSED", error);
        EXPECT_TRUE(gcp) << "at " << camera.position[2] << " m, box " << box;
        if (gcp && !detection->box) {EXPECT_LT(error, 1.5);}
      }
    }
  }
}

// Two white triangles meeting at a point, with grass or the bullseye's red where the black
// would be, aren't a GCP. Before the black had to be bluish, the bullseye's sheet passed (11/21).
TEST(PickupDetector, IgnoresAWhiteBowTieWithGreenOrRedBetween)
{
  for (const cv::Vec3b & between : {cv::Vec3b(60, 125, 75), cv::Vec3b(40, 40, 205)}) {
    for (const double height : {6.0, 3.0}) {
      Scene scene;
      scene.black = between;
      scene.box = false;
      const Camera camera = make_camera({0.2, 0.1, height}, 15.0);
      const PickupDetector detector(make_config(camera));
      const auto detection = detector.detect(render(camera, scene));
      EXPECT_FALSE(detection && detection->gcp) <<
        "at " << height << " m, between (" << int(between[2]) << ", " << int(between[1]) << ", " <<
        int(between[0]) << ")";
    }
  }
}

TEST(PickupDetector, FindsNothingOnPlainGrass)
{
  Scene scene;
  scene.gcp = false;
  scene.box = false;
  const Camera camera = make_camera({0.0, 0.0, 5.0});
  const PickupDetector detector(make_config(camera));
  EXPECT_FALSE(detector.detect(render(camera, scene)));
}

TEST(PickupDetector, IsFastEnough)
{
  // With the GCP in view, and without (the slowest: every fallback runs)
  for (const bool gcp : {true, false}) {
    Scene scene;
    scene.gcp = gcp;
    scene.box = gcp;
    const Camera camera = make_camera({0.5, 0.5, 4.0}, 15.0, 2.0, 1.0, true);
    const PickupDetector detector(make_config(camera));
    const cv::Mat image = render(camera, scene);
    detector.detect(image);
    const auto start = std::chrono::steady_clock::now();
    constexpr int kRuns = 20;
    for (int i = 0; i < kRuns; ++i) {detector.detect(image);}
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count() / kRuns;
    std::printf(
      "PickupDetector: %.1f ms per 1280x720 frame %s the GCP\n", ms, gcp ? "with" : "without");
    EXPECT_LT(ms, 30.0);
  }
}

}  // namespace
