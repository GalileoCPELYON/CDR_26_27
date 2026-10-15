cmake_minimum_required(VERSION 3.20)
project(galileo_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

set(msg_files
  "msg/Pose2D.msg"
  "msg/MotionOutcome.msg"
  "msg/HalStatus.msg"
  "msg/LocalizationState.msg"
  "msg/DriveCommand.msg"
  "msg/StartCord.msg"
  "msg/MatchState.msg"
  "msg/SequenceInfo.msg"
  "msg/StrategyState.msg"
  "msg/ActuatorState.msg"
  "msg/ActuatorStates.msg"
  "msg/Obstacle.msg"
  "msg/Obstacles.msg"
  "msg/GameElement.msg"
  "msg/GameState.msg"
  "msg/MotionLimits.msg"
  "msg/LoadState.msg"
)
set(srv_files
  "srv/SetLeds.srv"
  "srv/EmergencyStop.srv"
  "srv/MotionLease.srv"
  "srv/SetMotionPermit.srv"
  "srv/InitializePose.srv"
  "srv/SimPlaceRobot.srv"
  "srv/SetMatchSide.srv"
  "srv/SimSetStartCord.srv"
  "srv/SelectStrategy.srv"
  "srv/MoveStones.srv"
)
set(action_files
  "action/GoToPose.action"
  "action/Rotate.action"
  "action/Translate.action"
  "action/Recalibrate.action"
  "action/NavigateTo.action"
  "action/NavigateTranslate.action"
  "action/NavigateRotate.action"
  "action/ApproachWall.action"
  "action/CalibrateStart.action"
  "action/RecalibrateAt.action"
  "action/RunSequence.action"
  "action/MoveActuator.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
