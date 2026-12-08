cmake_minimum_required(VERSION 3.10)
cmake_policy(SET CMP0072 NEW)

project(argos_controller CXX)

# Plain ARGoS plugin build -- deliberately NOT an ament/colcon package.
# There is no ROS2 dependency anywhere in this controller; building it only
# needs ARGoS itself, so a normal `cmake . && make` (no colcon, no overlay
# sourcing) is enough both locally and on the cluster.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ARGoS REQUIRED)

include_directories(
  include
  ${ARGOS_INCLUDE_DIRS}
)

link_directories(
  ${ARGOS_LIBRARY_DIR}
)

add_library(fission_fusion_controller SHARED
  src/fission_fusion_controller.cpp
  src/state_machine.cpp
  src/motion_helpers.cpp
  src/extrema_propagation.cpp
)

target_link_libraries(fission_fusion_controller
  ${ARGOS_LDFLAGS}
  argos3plugin_simulator_genericrobot
  argos3plugin_simulator_footbot
)

# No `install()` step: convergence_cluster.sh points ARGOS_PLUGIN_PATH
# directly at this build directory, matching how the ROS-era bridge was
# picked up from install/argos3_ros_bridge/lib.
