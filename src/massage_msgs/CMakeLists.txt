cmake_minimum_required(VERSION 3.8)
project(massage_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 本包包含接口定义及ROS独立的SI profile契约，不依赖驱动、SDK或执行模块。
rosidl_generate_interfaces(${PROJECT_NAME}
  # 机器人反馈与接触遥测
  "msg/RobotMsg.msg"
  "msg/ContactPoint.msg"
  "msg/ContactState.msg"
  # 工作点与手法参数
  "msg/WorkPoint.msg"
  "msg/DirectionConfig.msg"
  "msg/TechniqueSegment.msg"
  "msg/CurrentTechniqueParameters.msg"
  "msg/CartesianTablePoint.msg"
  "msg/RealTechniqueFeedback.msg"
  "msg/RealTechniqueResult.msg"
  "msg/PressForceConfig.msg"
  "msg/PressContactState.msg"
  "msg/FeedbackReadBatch.msg"
  # 原生运动与组合任务
  "action/ExecuteJointMove.action"
  "action/ExecuteCartesianMove.action"
  "action/ExecutePointTable.action"
  "action/ExecuteTechniqueTask.action"
  "action/RunCurrentTechnique.action"
  "action/DescendToForce.action"
  "action/RunPress.action"
  "action/RunPush.action"
  "action/RunKnead.action"
  "action/ApproachUntilForce.action"
  "action/RecoverForceApproach.action"
  "action/RecoverPressContact.action"
  # 驱动、工具和力控服务
  "srv/ClearError.srv"
  "srv/GetAdmittanceState.srv"
  "srv/GetFK.srv"
  "srv/GetIK.srv"
  "srv/GetIO.srv"
  "srv/GetRapidRate.srv"
  "srv/GetToolDriveState.srv"
  "srv/Move.srv"
  "srv/RecoverJointMove.srv"
  "srv/NativeForceControl.srv"
  "srv/GuardedPositionControl.srv"
  "srv/NativeForceDamping.srv"
  "srv/NativeForceDampingUpdate.srv"
  "srv/ServoMove.srv"
  "srv/ServoMoveEnable.srv"
  "srv/SetAdmittanceConfig.srv"
  "srv/SetApproachSpeedLimit.srv"
  "srv/SetCollision.srv"
  "srv/SetComplianceProfile.srv"
  "srv/GetComplianceOperation.srv"
  "srv/SetForceControlFrame.srv"
  "srv/SetIO.srv"
  "srv/SetPayload.srv"
  "srv/SetRapidRate.srv"
  "srv/SetTcpFrame.srv"
  "srv/SetToolDriveConfig.srv"
  "srv/SetToolDriveFrame.srv"
  "srv/SetToolDriveTuning.srv"
  "srv/SetToolId.srv"
  "srv/SetTorqueSensorSoftLimit.srv"
  "srv/SetUserFrame.srv"
  # 任务查询与更新
  "srv/GetTechniqueTaskState.srv"
  "srv/UpdateTechniqueTask.srv"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
