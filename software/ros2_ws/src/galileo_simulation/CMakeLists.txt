cmake_minimum_required(VERSION 3.20)
project(galileo_simulation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)

# The suction cups of the gripper, a Gazebo system found through
# GZ_SIM_SYSTEM_PLUGIN_PATH, which the environment hook sets.
add_library(galileo_suction_system SHARED src/suction.cpp)
target_link_libraries(galileo_suction_system
  gz-plugin::register
  gz-sim::gz-sim
  gz-transport::gz-transport
)
# The pawls of the Graal bay, an approximation of their contact (ADR-060).
add_library(galileo_pawls_system SHARED src/pawls.cpp)
target_link_libraries(galileo_pawls_system
  gz-plugin::register
  gz-sim::gz-sim
  gz-transport::gz-transport
)
install(TARGETS galileo_suction_system galileo_pawls_system LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

install(DIRECTORY gui media worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
