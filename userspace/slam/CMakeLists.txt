# Everything from source into one archive, libslam.a. build.sh calls this once for the Mac and once for visionOS.
cmake_minimum_required(VERSION 3.28)
project(puck_slam C CXX)
set(BASALT "" CACHE PATH "Patched Basalt tree")
set(TBB "" CACHE PATH "oneTBB release sources")
set(FMT "" CACHE PATH "fmt release sources")
option(SLAM_TESTS "Build the tests (Mac only)" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

# No paths of this Mac in the library's messages
add_compile_options(-ffile-prefix-map=${BASALT}=basalt -ffile-prefix-map=${TBB}=tbb -ffile-prefix-map=${FMT}=fmt
  -ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=puck_slam)

set(BUILD_SHARED_LIBS OFF)
set(TBB_TEST OFF)
set(TBB_STRICT OFF)
set(TBB_INSTALL OFF)
set(TBB_ENABLE_IPO OFF)
set(TBBMALLOC_BUILD OFF)
set(TBB_DISABLE_HWLOC_AUTOMATIC_SEARCH ON)
add_subdirectory(${TBB} tbb EXCLUDE_FROM_ALL)

set(HEADERS ${BASALT}/thirdparty/basalt-headers)
add_library(slam_objects STATIC
  slam_core.cpp slam_defaults.cpp fast_corners.cpp
  ${BASALT}/src/linearization/landmark_block.cpp
  ${BASALT}/src/linearization/linearization_abs_qr.cpp
  ${BASALT}/src/linearization/linearization_abs_sc.cpp
  ${BASALT}/src/linearization/linearization_base.cpp
  ${BASALT}/src/linearization/linearization_rel_sc.cpp
  ${BASALT}/src/utils/keypoints.cpp
  ${BASALT}/src/utils/system_utils.cpp
  ${BASALT}/src/utils/time_utils.cpp
  ${BASALT}/src/utils/vio_config.cpp
  ${BASALT}/src/vi_estimator/ba_base.cpp
  ${BASALT}/src/vi_estimator/landmark_database.cpp
  ${BASALT}/src/vi_estimator/marg_helper.cpp
  ${BASALT}/src/vi_estimator/sc_ba_base.cpp
  ${BASALT}/src/vi_estimator/sqrt_ba_base.cpp
  ${BASALT}/src/vi_estimator/sqrt_keypoint_vio.cpp)
target_include_directories(slam_objects PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(slam_objects SYSTEM PUBLIC
  ${BASALT}/include ${HEADERS}/include ${HEADERS}/thirdparty/eigen ${HEADERS}/thirdparty/Sophus
  ${HEADERS}/thirdparty/cereal/include ${BASALT}/thirdparty/vit ${BASALT}/thirdparty/magic_enum/include
  ${BASALT}/thirdparty/json ${FMT}/include ${CMAKE_CURRENT_BINARY_DIR}/include)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/include/basalt/utils/build_config.h
  "#pragma once\n#define BASALT_BUILD_SHARED_LIBRARY_ONLY\n")
target_compile_definitions(slam_objects PUBLIC
  BASALT_INSTANTIATIONS_FLOAT BASALT_WITHOUT_OPENCV BASALT_THROW BASALT_QUIET EIGEN_DONT_PARALLELIZE EIGEN_MPL2_ONLY FMT_HEADER_ONLY
  FMT_DEPRECATED_OSTREAM=1)
set_source_files_properties(slam_core.cpp slam_defaults.cpp fast_corners.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
target_link_libraries(slam_objects PUBLIC TBB::tbb)

if(SLAM_TESTS)
  add_executable(slam_test tests/slam_test.cpp tests/scene.cpp)
  target_link_libraries(slam_test slam_objects)
  target_compile_options(slam_test PRIVATE -Wall -Wextra)
endif()
