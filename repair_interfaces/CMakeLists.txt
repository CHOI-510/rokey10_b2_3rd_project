cmake_minimum_required(VERSION 3.8)
project(repair_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ItemRequest.msg"
  "msg/RobotState.msg"
  "msg/TaskState.msg"
  "msg/LocationState.msg"
  "msg/InventoryItem.msg"
  "msg/EventEntry.msg"
  "msg/EquipmentState.msg"
  "msg/BayState.msg"
  "msg/SessionState.msg"
  "msg/QueueEntry.msg"
  "msg/Capability.msg"
  "msg/OperatorRecovery.msg"
  "msg/SystemStatus.msg"
  "srv/WorkRequest.srv"
  "srv/WorkDone.srv"
  "srv/TaskCancel.srv"
  "srv/Summon.srv"
  "srv/InventoryAdjust.srv"
  "srv/Detect.srv"
  "srv/EquipmentCommand.srv"
  "srv/OpsCommand.srv"
  "action/MoveTo.action"
  "action/PickPlace.action"
  "action/EquipmentTask.action"
  "action/CooperativeTransport.action"
  "action/ManipTask.action"
  DEPENDENCIES builtin_interfaces geometry_msgs action_msgs
)

ament_package()
