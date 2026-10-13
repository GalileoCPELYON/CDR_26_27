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
  add_launch_test(test/test_namespace_lease.py TIMEOUT 120)
  add_launch_test(test/test_lidar.py TIMEOUT 120)
  # Four isolated launches compare both colours with and without wall contact.
  add_launch_test(test/test_waypoint_routine.py TIMEOUT 600)
  # Both colours, each from a random corner placement then rerun, in a fresh simulator.
  add_launch_test(test/test_start_calibration.py TIMEOUT 600)
  add_launch_test(test/test_match.py TIMEOUT 600)
  add_launch_test(test/test_strategy.py TIMEOUT 600)
  add_launch_test(test/test_wall_south.py TIMEOUT 600)
  add_launch_test(test/test_recalibration.py TIMEOUT 300)
  add_launch_test(test/test_actuators.py TIMEOUT 300)
  add_launch_test(test/test_perception.py TIMEOUT 300)
  # The motor board's firmware in Gazebo under galileo_hal_can (ADR-054): the
  # acceptances that pass on both paths so far, run again on the firmware's.
  # GALILEO_SIM_HAL chooses the bringup's HAL and what the runners expect.
  foreach(acceptance sim_contract:180 waypoint_routine:600 start_calibration:600
      recalibration:300)
    string(REPLACE ":" ";" acceptance "${acceptance}")
    list(GET acceptance 0 name)
    list(GET acceptance 1 timeout)
    add_launch_test(test/test_${name}.py TARGET test_${name}_firmware TIMEOUT ${timeout})
    set_property(TEST test_${name}_firmware APPEND PROPERTY ENVIRONMENT GALILEO_SIM_HAL=firmware)
  endforeach()
  # The firmware path at half real time: the right to drive and the Pi's
  # freshness stay coherent when Gazebo lags.
  add_launch_test(test/test_firmware_slow.py TIMEOUT 180)
endif()

ament_package()
