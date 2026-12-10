# Mocap_Est: the OptiTrack -> UDP bridge for the cooperative NMPC (g1_coop_nmpc).
# multi_mocap_bridge reads rigid bodies from Motive over VRPN and sends one UDP packet per body
# (MultiBroadcast_node.cpp) to the coordinator on this PC.
#
#   cd Mocap_Est && mkdir -p build && cd build && cmake .. && make
#
# Needs VRPN (static libvrpn + libquat). Looked for in: -DVRPN_ROOT=<install>, the workspace's
# ../../Libraries/VRPN_ws/install (built from github.com/vrpn/vrpn), then the system.
cmake_minimum_required(VERSION 3.10)
project(MocapEst LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)
set(VRPN_ROOT "" CACHE PATH "VRPN install directory (include/, lib/)")
set(VRPN_HINTS ${VRPN_ROOT} ${CMAKE_CURRENT_LIST_DIR}/../../Libraries/VRPN_ws/install)
find_path(VRPN_INCLUDE_DIR NAMES vrpn_Tracker.h HINTS ${VRPN_HINTS} PATH_SUFFIXES include)
find_library(VRPN_LIBRARY NAMES vrpn HINTS ${VRPN_HINTS} PATH_SUFFIXES lib lib64)
find_library(QUAT_LIBRARY NAMES quat HINTS ${VRPN_HINTS} PATH_SUFFIXES lib lib64)
if(NOT VRPN_INCLUDE_DIR OR NOT VRPN_LIBRARY OR NOT QUAT_LIBRARY)
    message(FATAL_ERROR "VRPN not found. Build it (github.com/vrpn/vrpn) into "
                        "<workspace>/Libraries/VRPN_ws/install, or pass -DVRPN_ROOT=<install>.")
endif()
message(STATUS "VRPN: ${VRPN_LIBRARY}")

add_executable(multi_mocap_bridge MultiBroadcast_node.cpp)
target_include_directories(multi_mocap_bridge PRIVATE ${VRPN_INCLUDE_DIR})
target_link_libraries(multi_mocap_bridge PRIVATE ${VRPN_LIBRARY} ${QUAT_LIBRARY} Threads::Threads)
