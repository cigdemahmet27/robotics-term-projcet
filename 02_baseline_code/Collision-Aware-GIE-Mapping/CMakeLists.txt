cmake_minimum_required(VERSION 2.8.3)
project(GIE)
# set(ROS_BUILD_TYPE Debug)
# set(CMAKE_BUILD_TYPE Debug)
# Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++14)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
    roscpp
    rospy
        roslib
    std_msgs
    nav_msgs
    pcl_conversions
    pcl_ros
    tf_conversions
    )

FIND_PACKAGE(CUDA REQUIRED)

set(CUDA_SEPARABLE_COMPILATION TRUE)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release"
            "MinSizeRel" "RelWithDebInfo")
endif()

# [YZV406E change] GPU architectures: upstream hard-coded sm_72 (Jetson Xavier).
# Default covers RTX 20xx (75), 30xx (86), 40xx (89); override with
#   catkin build --cmake-args -DGIE_CUDA_ARCHS="86"
set(GIE_CUDA_ARCHS "75;86;89" CACHE STRING "CUDA SM architectures to build for")
set(GIE_GENCODE "")
foreach(arch ${GIE_CUDA_ARCHS})
    list(APPEND GIE_GENCODE "-gencode=arch=compute_${arch},code=sm_${arch}")
endforeach()

if( ${CMAKE_BUILD_TYPE} STREQUAL Release)
    SET(CUDA_NVCC_FLAGS "${GIE_GENCODE};-O3;-use_fast_math;-ftz=true;-prec-div=false;-prec-sqrt=false;-rdc=true" CACHE STRING "nvcc flags" FORCE)
    message("build CUDA with -O3")
else()
    message("build CUDA with Debug")
    SET(CUDA_NVCC_FLAGS "-g;-G;${GIE_GENCODE};-ftz=true;-rdc=true" CACHE STRING "nvcc flags" FORCE)
    SET(CUDA_VERBOSE_BUILD ON CACHE BOOL "nvcc verbose" FORCE)
endif()
set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -std=c++14)



add_message_files(
    FILES
    CostMap.msg
    )

generate_messages(
    DEPENDENCIES
    std_msgs
    )

catkin_package(
    INCLUDE_DIRS include ${CUDA_INCLUDE_DIRS}
#    LIBRARIES ${PROJECT_NAME}
    CATKIN_DEPENDS roscpp rospy std_msgs message_runtime roslib
    #  DEPENDS system_lib
    )

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
    include
    include/par_wave
    ${catkin_INCLUDE_DIRS}
    )

LINK_DIRECTORIES(
    lib
    )


cuda_add_executable(
    ${PROJECT_NAME}_node
    src/main.cpp
    src/kernel/hokuyo/hokuyo_fast.cu
    src/kernel/realsense/realsense_fast.cu
    src/kernel/point_cloud/pntcld_raycast.cu
    src/hokuyo_map_maker.cpp
    src/realsense_map_maker.cpp
    src/pntcld_map_maker.cpp
    src/kernel/par_wave/glb_hash_map.cu
    src/volumetric_mapper.cpp
    src/kernel/edt/local_edt.cu src/vlp16_map_maker.cpp
    src/kernel/vlp16/vlp16_fast.cu
    src/kernel/edt/warmup.cu
    src/kernel/pre_map/pre_map.cu
)

add_dependencies(
    ${PROJECT_NAME}_node
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
    )

## Specify libraries to link a library or executable target against
target_link_libraries(
        ${PROJECT_NAME}_node
        ${catkin_LIBRARIES}
        ${CUDA_LIBRARIES}
)

# [YZV406E change] upstream linked the generic libcutt.a / libcudadevrt.a (CUDA 11.4 builds).
# The bundled cuTT only has GPU code up to sm_75 (no PTX), so prefer the cuTT that our
# Docker image builds in /opt/cutt (sm_75/86/89 + PTX); use the CUDA toolkit's cudadevrt.
find_library(GIE_CUTT_LIB NAMES cutt PATHS /opt/cutt/lib NO_DEFAULT_PATH)
if(NOT GIE_CUTT_LIB)
    message(WARNING "cuTT not found in /opt/cutt/lib; using the bundled one (GPU <= sm_75 only)")
    set(GIE_CUTT_LIB cutt_pc_cuda_11.8)
endif()
message("GIE links cuTT: ${GIE_CUTT_LIB}")
target_link_libraries(${PROJECT_NAME}_node ${GIE_CUTT_LIB} ${CUDA_cudadevrt_LIBRARY})

# IF(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
#     target_link_libraries(${PROJECT_NAME}_node cutt_nx_cuda_${CUDA_VERSION_STRING} cudadevrt_nx_cuda_${CUDA_VERSION_STRING})
#     message("link with cutt_nx_cuda_${CUDA_VERSION_STRING}")
# ELSE(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
#     target_link_libraries(${PROJECT_NAME}_node cutt_pc_cuda_${CUDA_VERSION_STRING} cudadevrt_pc_cuda_${CUDA_VERSION_STRING})
#     message("link with cutt_pc_cuda_${CUDA_VERSION_STRING}")
# ENDIF(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")

