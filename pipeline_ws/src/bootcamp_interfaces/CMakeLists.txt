cmake_minimum_required(VERSION 3.8)
project(bootcamp_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Every .msg / .srv / .action file must be listed here.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Blob.msg"
  "msg/BlobArray.msg"
  "srv/SetTarget.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
