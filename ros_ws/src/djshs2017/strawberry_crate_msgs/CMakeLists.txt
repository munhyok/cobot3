cmake_minimum_required(VERSION 3.8)
project(strawberry_crate_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CrateHeightMap.msg"
  "msg/CrateStatus.msg"
  "msg/ResourceGrant.msg"
  "msg/PlaceResult.msg"
  "msg/RobotStatus.msg"
  "msg/DockingStatus.msg"
  "msg/ExchangeResult.msg"
  "srv/MeasureCrate.srv"
  "srv/ReserveSlot.srv"
  "action/PlaceBerry.action"
  "action/ExchangeCrate.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
