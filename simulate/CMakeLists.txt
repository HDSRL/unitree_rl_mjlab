cmake_minimum_required(VERSION 3.16)
project(unitree_mujoco)

if (CMAKE_BUILD_TYPE MATCHES "Debug")
  message("Debug mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -g -O0 -fPIC")
else()
  message("Release mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -DNDEBUG -fPIC")
endif()

# Use the existing local Unitree SDK2 checkout and its prebuilt libraries.
set(UNITREE_SDK2_SOURCE_DIR
    "/home/trec/WorkRaj/raisim_legged/unitree_sdk2"
)

set(BUILD_EXAMPLES OFF)
add_subdirectory(
    "${UNITREE_SDK2_SOURCE_DIR}"
    "${CMAKE_BINARY_DIR}/unitree_sdk2_build"
    EXCLUDE_FROM_ALL
)
unset(BUILD_EXAMPLES)

find_package(Boost REQUIRED COMPONENTS program_options)


include_directories(
  mujoco/include
  mujoco/simulate
  src/lodepng
)
link_directories(mujoco/lib)

file(GLOB SIM_SRC
  src/joystick/joystick.cc

  # exclude mujoco/simulate/main.cc
  mujoco/simulate/glfw_*.cc
  mujoco/simulate/platform_*.cc
  mujoco/simulate/simulate.cc
  src/lodepng/lodepng.cpp
)

link_libraries(
  pthread
  mujoco
  glfw
  yaml-cpp
  unitree_sdk2
  boost_program_options
  fmt
)

add_executable(unitree_mujoco ${SIM_SRC} src/main.cc)

add_executable(jstest src/joystick/jstest.cc src/joystick/joystick.cc)

# Two-robot simulation (additive): one DDS bridge per robot, fed by shared memory.
add_executable(g1_shm_bridge src/g1_shm_bridge.cc)

# Two-robot simulator (additive): physics + viewer, robots exchanged through shared memory.
add_executable(unitree_mujoco_multi ${SIM_SRC} src/main_multi.cc)

# Scripted buttons and elastic bands for the two-robot simulator (tests without a gamepad).
add_executable(sim_test_input src/sim_test_input.cc)

# The simulator as motion capture: ground-truth torso and box poses as Mocap_Est UDP packets.
add_executable(sim_mocap src/sim_mocap.cc)        # name <= 15 characters: pkill -x can match it
