cmake_minimum_required(VERSION 3.8)
project(perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)

add_library(bullseye_detector STATIC
  src/bullseye_detector.cpp
)
target_compile_features(bullseye_detector PUBLIC cxx_std_17)
target_include_directories(bullseye_detector PUBLIC include)
target_link_libraries(bullseye_detector
  PUBLIC opencv_core
  PRIVATE opencv_imgproc opencv_calib3d
)
set_target_properties(bullseye_detector PROPERTIES POSITION_INDEPENDENT_CODE on)

# CLI tool to test the (ROS-free) detector
add_executable(detect_image tools/detect_image.cpp)
target_link_libraries(detect_image PRIVATE
  bullseye_detector
  opencv_imgcodecs
  opencv_imgproc
)

install(TARGETS detect_image
  DESTINATION lib/${PROJECT_NAME}
)

# ROS component that runs the detector on camera frames
add_library(target_detector_component SHARED
  src/target_detector_node.cpp
)
target_link_libraries(target_detector_component PRIVATE
  bullseye_detector
  cv_bridge::cv_bridge
  rclcpp::rclcpp
  rclcpp_components::component
  ${interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
)
rclcpp_components_register_node(target_detector_component
  PLUGIN "perception::TargetDetectorNode"
  EXECUTABLE target_detector_node
)
install(TARGETS target_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
