cmake_minimum_required(VERSION 3.8)
project(bootcamp_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Find every dependency (the same ones listed as <depend> in package.xml).
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 2. One add_executable per node, then link its dependencies.
add_executable(color_detector src/color_detector.cpp)
target_compile_features(color_detector PUBLIC cxx_std_17)
ament_target_dependencies(color_detector rclcpp sensor_msgs geometry_msgs cv_bridge)
target_link_libraries(color_detector ${OpenCV_LIBS})

# 3. Install executables to lib/<package> (that is where ros2 run looks)...
install(TARGETS color_detector DESTINATION lib/${PROJECT_NAME})
# ...and launch/config folders to share/<package>.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
