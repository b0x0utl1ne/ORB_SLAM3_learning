cmake_minimum_required(VERSION 3.0.2)
project(ORB_SLAM3)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_definitions(-DCOMPILEDWITHC11)

# ── Catkin ───────────────────────────────────────────────────────
find_package(catkin REQUIRED COMPONENTS
    roscpp
    cv_bridge
    sensor_msgs
    image_transport
    tf
)

find_package(OpenCV 4.0 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)

catkin_package(
    CATKIN_DEPENDS roscpp cv_bridge sensor_msgs image_transport tf
)

# ── Paths to ORB-SLAM3 ──────────────────────────────────────────
# PROJECT_SOURCE_DIR = Examples_old/ROS/src/ORB_SLAM3
# ../../../../ = ORB-SLAM3-master root
get_filename_component(ORB_ROOT ${PROJECT_SOURCE_DIR}/../../../.. ABSOLUTE)

include_directories(
    ${catkin_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${Pangolin_INCLUDE_DIRS}
    ${ORB_ROOT}
    ${ORB_ROOT}/include
    ${ORB_ROOT}/include/CameraModels
    ${ORB_ROOT}/Thirdparty/Sophus
)

# ── Libraries ────────────────────────────────────────────────────
set(ORB_SLAM3_LIB ${ORB_ROOT}/lib/libORB_SLAM3.so)
set(DBOW2_LIB     ${ORB_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so)
set(G2O_LIB       ${ORB_ROOT}/Thirdparty/g2o/lib/libg2o.so)

set(COMMON_LIBS
    ${catkin_LIBRARIES}
    ${OpenCV_LIBS}
    ${Pangolin_LIBRARIES}
    ${ORB_SLAM3_LIB}
    ${DBOW2_LIB}
    ${G2O_LIB}
    -lboost_serialization
    -lcrypto
)

# ── Nodes ────────────────────────────────────────────────────────
# 自定义相机源码统一放在 my_cameras/src (Mono/Mono_Inertial 为鱼眼相机定制版)
add_executable(Mono            ${ORB_ROOT}/my_cameras/src/ros_mono.cc)
add_executable(Stereo          src/ros_stereo.cc)
add_executable(RGBD            src/ros_rgbd.cc)
add_executable(Mono_Inertial   ${ORB_ROOT}/my_cameras/src/ros_mono_inertial.cc)
add_executable(Stereo_Inertial src/ros_stereo_inertial.cc)

target_link_libraries(Mono            ${COMMON_LIBS})
target_link_libraries(Stereo          ${COMMON_LIBS})
target_link_libraries(RGBD            ${COMMON_LIBS})
target_link_libraries(Mono_Inertial   ${COMMON_LIBS})
target_link_libraries(Stereo_Inertial ${COMMON_LIBS})
