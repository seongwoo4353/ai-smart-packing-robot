cmake_minimum_required(VERSION 3.8)
project(packing_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SceneObject.msg"
  "msg/OrderItem.msg"
  "msg/ProductInfo.msg"
  "msg/BoxSpec.msg"
  "msg/PackingItem.msg"
  "msg/PackingPlan.msg"
  "srv/PerceptionObjects.srv"
  "srv/OntologyQuery.srv"
  "srv/OntologyDict.srv"
  "srv/DbBox.srv"
  "srv/PlanConfirm.srv"
  "srv/SaveRun.srv"
  "srv/SaveInstances.srv"
  "srv/PerceptionCheck.srv"
  "action/Pack.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
