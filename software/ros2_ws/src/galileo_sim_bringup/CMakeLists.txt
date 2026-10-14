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
  # Every Gazebo acceptance runs on both paths below the HAL (ADR-054): the
  # simulated HAL (test_<name>), then the motor board's firmware under
  # galileo_hal_can (test_<name>_firmware), labelled hal_sim or hal_firmware.
  # GALILEO_SIM_HAL chooses the bringup's HAL and what the runners expect.
  # sim_contract: one full acceptance per starting colour. waypoint_routine:
  # four isolated launches compare both colours with and without wall
  # contact. start_calibration: both colours, each from a random corner
  # placement then rerun.
  foreach(acceptance sim_contract:180 namespace_lease:120 lidar:120
      waypoint_routine:600 start_calibration:600 match:600 strategy:600
      wall_south:600 recalibration:300 actuators:300 perception:300)
    string(REPLACE ":" ";" acceptance "${acceptance}")
    list(GET acceptance 0 name)
    list(GET acceptance 1 timeout)
    foreach(hal sim firmware)
      if(hal STREQUAL "sim")
        set(target test_${name})
      else()
        set(target test_${name}_${hal})
      endif()
      add_launch_test(test/test_${name}.py TARGET ${target} TIMEOUT ${timeout})
      set_property(TEST ${target} APPEND PROPERTY ENVIRONMENT GALILEO_SIM_HAL=${hal})
      set_property(TEST ${target} APPEND PROPERTY LABELS hal_${hal})
    endforeach()
  endforeach()
  # The firmware path at half real time: the right to drive and the Pi's
  # freshness stay coherent when Gazebo lags.
  add_launch_test(test/test_firmware_slow.py TARGET test_firmware_slow TIMEOUT 180)
  set_property(TEST test_firmware_slow APPEND PROPERTY LABELS hal_firmware)
endif()

ament_package()
