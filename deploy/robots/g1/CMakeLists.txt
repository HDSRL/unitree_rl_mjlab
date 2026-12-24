cmake_minimum_required(VERSION 3.12)
project(g1_controller)

set(CMAKE_CXX_STANDARD 17)

# Use the existing local Unitree SDK2 checkout; do not install it globally.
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
find_package(yaml-cpp REQUIRED)
find_package(ZLIB REQUIRED)

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    set(ONNXRUNTIME_DIR "${PROJECT_SOURCE_DIR}/../../thirdparty/onnxruntime-linux-x64-1.22.0")
elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(ONNXRUNTIME_DIR "${PROJECT_SOURCE_DIR}/../../thirdparty/onnxruntime-linux-aarch64-1.22.0")
endif()


# MuJoCo (the copy in simulate/mujoco), used by palm_kinematics.cpp for forward kinematics.
set(MUJOCO_DIR "${PROJECT_SOURCE_DIR}/../../../simulate/mujoco")


include_directories(
  /usr/include/eigen3
  /usr/local/include/ddscxx
  /usr/local/include/iceoryx/v2.0.2
  include
  ${ONNXRUNTIME_DIR}/include
  ${PROJECT_SOURCE_DIR}/../../include/
  ${PROJECT_SOURCE_DIR}/../../thirdparty/cnpy
  ${MUJOCO_DIR}/include

)

file(GLOB CNPY_SRC ${PROJECT_SOURCE_DIR}/../../thirdparty/cnpy/*.cpp)

add_library(cnpy_lib STATIC ${CNPY_SRC})

link_libraries(
  unitree_sdk2
  ddsc
  ddscxx
  rt
  pthread
  Boost::program_options
  yaml-cpp
  fmt
  ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so.1.22.0
  cnpy_lib
  ZLIB::ZLIB
  ${MUJOCO_DIR}/lib/libmujoco.so
)

file(GLOB_RECURSE ADD_SRC_LIST
  ${PROJECT_SOURCE_DIR}/src/*.cpp
)

add_library(${PROJECT_NAME}_lib ${ADD_SRC_LIST})
link_libraries(${PROJECT_NAME}_lib)

add_executable(g1_ctrl main.cpp)

# Three-robot simulation only (3-robot milestone): the same controller compiled from the sources with the 3-robot
# coordinator link and shared stop (their own shared-memory names); --robot a | b | c.
add_executable(g1_ctrl3 main.cpp ${ADD_SRC_LIST})
target_compile_definitions(g1_ctrl3 PRIVATE COOP_MAX_G1=3 MULTI_G1_MAX_ROBOTS=3)

# Step-1 check for palm forward kinematics. Run it from build/: ./test_palm_kinematics
add_executable(test_palm_kinematics tests/test_palm_kinematics.cpp)

# Step-2 check for the hand command helpers. Run it from build/: ./test_hand_math
add_executable(test_hand_math tests/test_hand_math.cpp)

# Step-3 check for hand_pose_error. Run it from build/: ./test_hand_pose_error
add_executable(test_hand_pose_error tests/test_hand_pose_error.cpp)

# ---------------------------------------------------------------------------
# Cooperative NMPC: two G1s carrying one box (advisor's centralized kinematic CBF-NMPC).
# Only these two programs use CasADi; g1_ctrl does not link it.
#   g1_coop_nmpc_formulation: builds the NLP and writes g1_coop_nmpc_nlp.so + g1_coop_nmpc_funcs.so
#   g1_coop_nmpc:             the coordinator, loads those .so files and runs the NMPC loop
find_package(casadi REQUIRED)

add_executable(g1_coop_nmpc_formulation nmpc/formulation/g1_coop_nmpc_formulation.cpp)
target_include_directories(g1_coop_nmpc_formulation PRIVATE nmpc/include)
target_link_libraries(g1_coop_nmpc_formulation casadi)

# N-robot formulation (3-robot milestone): --robots 2 writes the deployed solver's C code, --robots 3 the triangle team
add_executable(g1_coop_nmpc_formulation_n nmpc/formulation/g1_coop_nmpc_formulation_n.cpp)
target_include_directories(g1_coop_nmpc_formulation_n PRIVATE nmpc/include)
target_link_libraries(g1_coop_nmpc_formulation_n casadi)

# 3-robot coordinator, SIMULATION ONLY (3-robot milestone): ground-truth measurement, the 3-robot NMPC, the 3-slot
# coordinator link and the 3-robot simulator block (both ..._r3, never the two-robot / hardware ones)
add_executable(g1_coop3_sim nmpc/g1_coop3_sim.cpp nmpc/src/CoopScenario.cpp)
target_include_directories(g1_coop3_sim PRIVATE nmpc/include ${PROJECT_SOURCE_DIR}/../../../simulate/src)
target_link_libraries(g1_coop3_sim casadi)
target_compile_definitions(g1_coop3_sim PRIVATE COOP_MAX_G1=3 SIM_MAX_G1=3 LOG_DIR="${PROJECT_SOURCE_DIR}/log"
                                                SCENARIO_DIR="${PROJECT_SOURCE_DIR}/nmpc/scenarios")

# N-robot ideal loop (3-robot milestone): solve times and tracking for 2 vs 3 robots
add_executable(coop_ideal_n nmpc/ablation/coop_ideal_n.cpp nmpc/src/CoopScenario.cpp)
target_include_directories(coop_ideal_n PRIVATE nmpc/include)
target_link_libraries(coop_ideal_n casadi)
target_compile_definitions(coop_ideal_n PRIVATE SCENARIO_DIR="${PROJECT_SOURCE_DIR}/nmpc/scenarios")

add_executable(g1_coop_nmpc nmpc/g1_coop_nmpc.cpp nmpc/src/CoopNMPC.cpp nmpc/src/CoopScenario.cpp
                            nmpc/src/MocapReceiver.cpp)
target_include_directories(g1_coop_nmpc PRIVATE nmpc/include ${PROJECT_SOURCE_DIR}/../../../simulate/src)
target_link_libraries(g1_coop_nmpc casadi)
# Logs go to deploy/robots/g1/log/coop_nmpc wherever the program is started from.
# Motion capture check (no robot): what the coordinator would measure, for calibration.
add_executable(g1_mocap_check nmpc/g1_mocap_check.cpp nmpc/src/MocapReceiver.cpp)
target_include_directories(g1_mocap_check PRIVATE nmpc/include)
target_link_libraries(g1_mocap_check yaml-cpp pthread)
target_compile_definitions(g1_mocap_check PRIVATE MOCAP_CONFIG="${PROJECT_SOURCE_DIR}/config/mocap.yaml")

# Ablations for the RA-L paper (branch ablations_ral): the --ideal loop with metrics, latency and a CBF-QP baseline.
add_executable(coop_ablation nmpc/ablation/coop_ablation.cpp nmpc/src/CoopNMPC.cpp nmpc/src/CoopScenario.cpp)
target_include_directories(coop_ablation PRIVATE nmpc/include)
target_link_libraries(coop_ablation casadi)
target_compile_definitions(coop_ablation PRIVATE LOG_DIR="${PROJECT_SOURCE_DIR}/log"
                                                SCENARIO_DIR="${PROJECT_SOURCE_DIR}/nmpc/scenarios")

target_compile_definitions(g1_coop_nmpc PRIVATE LOG_DIR="${PROJECT_SOURCE_DIR}/log"
                                               SCENARIO_DIR="${PROJECT_SOURCE_DIR}/nmpc/scenarios"
                                               MOCAP_CONFIG="${PROJECT_SOURCE_DIR}/config/mocap.yaml")
