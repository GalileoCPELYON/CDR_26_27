cmake_minimum_required(VERSION 3.20)
project(galileo_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/Pose2D.msg"
  "msg/MotionOutcome.msg"
  "msg/HalStatus.msg"
)
set(srv_files
  "srv/SetActuator.srv"
  "srv/SetLeds.srv"
  "srv/EmergencyStop.srv"
)
set(action_files
  "action/GoToPose.action"
  "action/Rotate.action"
  "action/Translate.action"
  "action/Recalibrate.action"
  "action/NavigateTo.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
