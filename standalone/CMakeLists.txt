# SPDX-License-Identifier: GPL-3.0-or-later
# [vins-fusion-imx95] Standalone, no-ROS build of VINS-Fusion stereo-inertial.
# Builds camera_models + the vins_estimator core (with the ROS logging shim + stub
# visualization layer) + a file-driven EuRoC driver. No catkin / no ROS.
cmake_minimum_required(VERSION 3.10)
project(vins_euroc_standalone)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Paths (override with -DVINS=... -DSHIM=... when cross-compiling)
set(VINS "${CMAKE_CURRENT_SOURCE_DIR}/../upstream/VINS-Fusion" CACHE PATH "VINS-Fusion source root")
set(SHIM "${CMAKE_CURRENT_SOURCE_DIR}/../noros_shim"          CACHE PATH "no-ROS shim include dir")

find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
# Boost is header-only here (camera_models uses only boost::shared_ptr in the compiled set; the
# calib/chessboard tools that need filesystem/program_options are excluded). Headers are
# arch-independent, so the host's Boost headers serve both native and cross builds — no lib link.
find_package(Boost QUIET)
if(NOT Boost_INCLUDE_DIRS)
  set(Boost_INCLUDE_DIRS /usr/include)
endif()

include_directories(
  ${SHIM}
  ${VINS}/vins_estimator/src
  ${VINS}/camera_models/include
  ${EIGEN3_INCLUDE_DIR}
  ${CERES_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

# --- camera_models (ROS-free; exclude the calib main) ---
file(GLOB_RECURSE CAM_SRC ${VINS}/camera_models/src/*.cc)
# Exclude calibration-tool sources (intrinsic_calib main + chessboard/calib) — they use removed
# OpenCV-2 C-API constants and are not needed to RUN VINS (only the camera model classes are).
list(FILTER CAM_SRC EXCLUDE REGEX "intrinsic_calib.cc|/calib/|/chessboard/")
add_library(camera_models ${CAM_SRC})
target_link_libraries(camera_models ${OpenCV_LIBS} ${CERES_LIBRARIES} ${Boost_LIBRARIES})

# --- vins core (no-ROS: shim logging + stub visualization; exclude CameraPoseVisualization) ---
set(VE ${VINS}/vins_estimator/src)
add_library(vins_lib
  ${VE}/estimator/parameters.cpp
  ${VE}/estimator/estimator.cpp
  ${VE}/estimator/feature_manager.cpp
  ${VE}/factor/pose_local_parameterization.cpp
  ${VE}/factor/projectionTwoFrameOneCamFactor.cpp
  ${VE}/factor/projectionTwoFrameTwoCamFactor.cpp
  ${VE}/factor/projectionOneFrameTwoCamFactor.cpp
  ${VE}/factor/marginalization_factor.cpp
  ${VE}/utility/utility.cpp
  ${VE}/utility/visualization.cpp
  ${VE}/initial/solve_5pts.cpp
  ${VE}/initial/initial_aligment.cpp
  ${VE}/initial/initial_sfm.cpp
  ${VE}/initial/initial_ex_rotation.cpp
  ${VE}/featureTracker/feature_tracker.cpp)
target_link_libraries(vins_lib camera_models ${OpenCV_LIBS} ${CERES_LIBRARIES} ${Boost_LIBRARIES} pthread)

add_executable(vins_euroc ${CMAKE_CURRENT_SOURCE_DIR}/vins_euroc.cpp)
target_link_libraries(vins_euroc vins_lib ${OpenCV_LIBS} ${CERES_LIBRARIES} pthread)
