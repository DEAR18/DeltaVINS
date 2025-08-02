cmake_minimum_required(VERSION 3.16)
project(delta_vins)


if(NOT DEFINED ANDROID_ABI)
    message(FATAL_ERROR "ANDROID_ABI is not set!")
endif()
set(OpenCV_ANDROID_ROOT ${PROJECT_SOURCE_DIR}/3rdParty/opencv-android-4.10)
include_directories(${OpenCV_ANDROID_ROOT}/sdk/native/jni/include)
link_directories(${OpenCV_ANDROID_ROOT}/sdk/native/libs/${ANDROID_ABI})
set(OpenCV_LIBS opencv_java4)
message(STATUS "[Android] Using OpenCV from ${OpenCV_ANDROID_ROOT}/sdk/native/libs/${ANDROID_ABI}")

include_directories(${PROJECT_SOURCE_DIR}/3rdParty/sophus-1.x)
include_directories(${PROJECT_SOURCE_DIR}/3rdParty/CmdParser)
include_directories(${PROJECT_SOURCE_DIR}/3rdParty/eigen-3.4.0)

set(CMAKE_CXX_STANDARD 17)

set(src_dir ${PROJECT_SOURCE_DIR}/src)

add_definitions(-DEIGEN_STACK_ALLOCATION_LIMIT=0)

file(GLOB src_files
    ${src_dir}/*.cpp
    ${src_dir}/Algorithm/*.cpp
    ${src_dir}/Algorithm/DataAssociation/*.cpp
    ${src_dir}/Algorithm/IMU/*.cpp
    ${src_dir}/Algorithm/vision/*.cpp
    ${src_dir}/Algorithm/vision/camModel/*.cpp
    ${src_dir}/Algorithm/vision/fast/*.cpp
    ${src_dir}/dataStructure/*.cpp
    ${src_dir}/utils/*.cpp
    ${src_dir}/framework/*.cpp
    ${src_dir}/IO/dataBuffer/*.cpp
    ${src_dir}/IO/dataSource/*.cpp
    ${src_dir}/IO/dataOutput/*.cpp
    ${src_dir}/Algorithm/solver/*.cpp
    ${src_dir}/Algorithm/Initializer/*.cpp
)

include_directories(
    ${PROJECT_SOURCE_DIR}/include
)

add_library(${PROJECT_NAME} SHARED
    ${src_files}
)

# Use full path for OpenCV library linking
set(OPENCV_LIB_FULL_PATH ${OpenCV_ANDROID_ROOT}/sdk/native/libs/${ANDROID_ABI}/libopencv_java4.so)

target_link_libraries(${PROJECT_NAME}
    ${OPENCV_LIB_FULL_PATH}
    log # Android log lib
)

set_target_properties(${PROJECT_NAME} PROPERTIES PUBLIC_HEADER
    "include/framework/slamAPI.h;include/dataStructure/sensorStructure.h"
)
set_target_properties(${PROJECT_NAME} PROPERTIES PRIVATE_HEADER
    "include/utils/basicTypes.h")
