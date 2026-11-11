cmake_minimum_required(VERSION 3.8)
project(bringup)

find_package(ament_cmake REQUIRED)

# Launch files and configs only, nothing to compile
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
