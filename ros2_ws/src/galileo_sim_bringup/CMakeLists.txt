cmake_minimum_required(VERSION 3.20)
project(galileo_sim_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(sim_asset_validation test/test_sim_assets.py TIMEOUT 30)
  # One full Gazebo acceptance per starting colour.
  add_launch_test(test/test_sim_contract.py TIMEOUT 180)
  add_launch_test(test/test_namespace_lease.py TIMEOUT 60)
  # The routine drives the same waypoints twice per colour, once without any
  # wall contact and once with, so it is the slowest test in the repository.
  add_launch_test(test/test_waypoint_routine.py TIMEOUT 420)
endif()

ament_package()
