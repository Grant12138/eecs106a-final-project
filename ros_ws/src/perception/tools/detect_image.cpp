// Runs BullseyeDetector on one image and writes debug images next to the given prefix.
// Usage: detect_image <input_image> [output prefix]

#include <chrono>
#include <iostream>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/bullseye_detector.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 3) {
    std::cerr << "usage: detect_image <input_image> [output prefix]\n";
    return 1;
  }
  const std::string input_path = argv[1];
  const std::string output_prefix = (argc == 3) ? argv[2] : "detect";

  cv::Mat bgr = cv::imread(input_path, cv::IMREAD_COLOR);
  if (bgr.empty()) {
    std::cerr << "Could not read " << input_path << "\n";
    return 1;
  }

  // Rescale to 1280 by 720, resolution used during flight
  constexpr int kFlightWidth = 1280;
  if (bgr.cols > kFlightWidth) {
    const double scale = static_cast<double>(kFlightWidth) / bgr.cols;
    cv::resize(bgr, bgr, cv::Size(), scale, scale, cv::INTER_AREA);
  }

  perception::BullseyeDetectorConfig config;
  const perception::BullseyeDetector detector(config);
  perception::DebugInfo debug;

  detector.detect(bgr);  // One-time warm start
  const auto start = std::chrono::steady_clock::now();
  const auto detection = detector.detect(bgr, &debug);
  const auto stop = std::chrono::steady_clock::now();
  const double elapsed_ms = std::chrono::duration<double, std::milli>(stop - start).count();

  // Overlay: contours in green, fitted ellipses in blue, and detected center as a red cross
  cv::Mat overlay = bgr.clone();
  cv::drawContours(overlay, debug.contours, -1, cv::Scalar(0, 255, 0), 3);
  for (const auto & ellipse : debug.ellipses) {
    cv::ellipse(overlay, ellipse, cv::Scalar(255, 0, 0), 5);
  }
  for (const auto & ellipse : debug.target_ellipses) {
    cv::ellipse(overlay, ellipse, cv::Scalar(0, 255, 255), 5);
  }

  if (detection) {
    cv::drawMarker(overlay, detection->center_px, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 30, 2);
    std::cout << "center_px: " << detection->center_px
              << "  edges: " << detection->num_edges
              << "  confidence: " << detection->confidence << "\n";
  } else {
    std::cout << "no target found\n";
  }
  std::cout << "detect() took " << elapsed_ms << " ms\n";
  std::cout << "redness threshold: " << debug.red_threshold << " / 255\n";
  std::cout << "contours: " << debug.contours.size() << "\n";
  std::cout << "ellipses: " << debug.ellipses.size() << "\n";
  std::cout << "target ellipses: " << debug.target_ellipses.size() << "\n";

  cv::imwrite(output_prefix + "_overlay.png", overlay);
  if (!debug.redness.empty()) {
    cv::imwrite(output_prefix + "_redness.png", debug.redness);
  }
  if (!debug.red_mask.empty()) {
    cv::imwrite(output_prefix + "_mask.png", debug.red_mask);
  }

  return 0;
}
