// Runs PickupDetector on one image and writes debug images next to the given prefix.
// Usage: detect_pickup <input_image> [output prefix]
//        detect_pickup --list < paths.txt
// With --list, reads one image path per line and prints one line per image instead:
// path, then "gcp <x> <y> <side_px>" or "-", then "box" or "-".
//
// Images are scaled to 1280 wide, and the lens is taken to be the flight camera's
// (focal length 553 px, no distortion), so photos from other cameras give rough results.

#include <chrono>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/pickup_detector.hpp"

// The flight camera's lens, for an image of this width
perception::PickupDetectorConfig desk_config(int cols, int rows)
{
  perception::PickupDetectorConfig config;
  const double focal = 553.0 * cols / 1280.0;
  config.camera_matrix = cv::Matx33d(focal, 0, cols / 2.0, 0, focal, rows / 2.0, 0, 0, 1);
  return config;
}

cv::Mat read_flight_size(const std::string & path)
{
  cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
  constexpr int kFlightWidth = 1280;
  if (!bgr.empty() && bgr.cols != kFlightWidth) {
    const double scale = static_cast<double>(kFlightWidth) / bgr.cols;
    cv::resize(bgr, bgr, cv::Size(), scale, scale, cv::INTER_AREA);
  }
  return bgr;
}

int run_list()
{
  std::string path;
  std::optional<perception::PickupDetector> detector;
  while (std::getline(std::cin, path)) {
    const cv::Mat bgr = read_flight_size(path);
    if (bgr.empty()) {
      std::cout << path << " unreadable\n";
      continue;
    }
    if (!detector) {detector.emplace(desk_config(bgr.cols, bgr.rows));}
    const auto detection = detector->detect(bgr);
    std::cout << path;
    if (detection && detection->gcp) {
      std::cout << " gcp " << detection->center_px.x << " " << detection->center_px.y << " " <<
        detection->gcp->side_px;
    } else {
      std::cout << " -";
    }
    std::cout << (detection && detection->box ? " box" : " -") << "\n";
  }
  return 0;
}

int main(int argc, char ** argv)
{
  const std::vector<std::string> args(argv + 1, argv + argc);
  if (args.size() == 1 && args[0] == "--list") {return run_list();}
  if (args.empty() || args.size() > 2) {
    std::cerr << "usage: detect_pickup <input_image> [output prefix]\n";
    return 1;
  }
  const std::string input_path = args[0];
  const std::string output_prefix = args.size() == 2 ? args[1] : "pickup";

  cv::Mat bgr = read_flight_size(input_path);
  if (bgr.empty()) {
    std::cerr << "Could not read " << input_path << "\n";
    return 1;
  }
  const perception::PickupDetectorConfig config = desk_config(bgr.cols, bgr.rows);
  const perception::PickupDetector detector(config);
  perception::PickupDebugInfo debug;

  detector.detect(bgr);  // One-time warm start
  const auto start = std::chrono::steady_clock::now();
  const auto detection = detector.detect(bgr, &debug);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();

  // Overlay: GCP outlines found in yellow, box candidates in green, the chosen GCP's
  // diagonals in cyan, detected center as a magenta cross
  cv::Mat overlay = bgr.clone();
  cv::polylines(overlay, debug.squares, true, cv::Scalar(0, 255, 255), 2);
  for (size_t i = 0; i < debug.box_evidence.size(); ++i) {
    std::cout << "GCP " << i + 1 << ": red share at its middle " << debug.box_evidence[i] << "\n";
  }
  for (const auto & rect : debug.box_candidates) {
    cv::Point2f corners[4];
    rect.points(corners);
    for (int i = 0; i < 4; ++i) {
      cv::line(overlay, corners[i], corners[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);
    }
  }
  if (detection) {
    if (detection->gcp) {
      for (int i = 0; i < 4; ++i) {
        cv::line(
          overlay, detection->gcp->corners[i], detection->gcp->corners[(i + 2) % 4],
          cv::Scalar(255, 255, 0), 1);
      }
    }
    cv::drawMarker(
      overlay, detection->center_px, cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 30, 2);
    std::cout << "center_px: " << detection->center_px
              << "  gcp: " << (detection->gcp ? "yes" : "no")
              << "  box: " << (detection->box ? "yes" : "no");
    if (detection->gcp) {std::cout << "  gcp side: " << detection->gcp->side_px << " px";}
    if (detection->box) {
      std::cout << "  box: " << detection->box->length_px << " x " << detection->box->width_px
                << " px";
    }
    std::cout << "\n";
  } else {
    std::cout << "No GCP or box found\n";
  }
  std::cout << "Detection time: " << elapsed_ms << " ms\n";

  cv::imwrite(output_prefix + "_neutral.png", debug.neutral_mask);
  cv::imwrite(output_prefix + "_red.png", debug.red_mask);
  cv::imwrite(output_prefix + "_overlay.png", overlay);
  return 0;
}
