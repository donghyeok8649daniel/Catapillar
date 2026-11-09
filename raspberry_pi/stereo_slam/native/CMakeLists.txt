cmake_minimum_required(VERSION 3.16)
project(catapillar_stereo_imu LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(ORB_SLAM3_ROOT "" CACHE PATH "Built ORB-SLAM3 source directory")
if(NOT EXISTS "${ORB_SLAM3_ROOT}/include/System.h")
  message(FATAL_ERROR "Set ORB_SLAM3_ROOT to a built ORB-SLAM3 checkout")
endif()
find_package(OpenCV 4.4 REQUIRED COMPONENTS core imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(nlohmann_json 3.7 REQUIRED)
find_package(Threads REQUIRED)
find_library(ORB_SLAM3_LIBRARY ORB_SLAM3 PATHS "${ORB_SLAM3_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
add_executable(catapillar_stereo_imu bridge.cpp)
target_include_directories(catapillar_stereo_imu PRIVATE
  "${ORB_SLAM3_ROOT}/include" "${ORB_SLAM3_ROOT}/include/CameraModels"
  "${ORB_SLAM3_ROOT}/Thirdparty/Sophus" ${OpenCV_INCLUDE_DIRS} ${Pangolin_INCLUDE_DIRS})
target_link_libraries(catapillar_stereo_imu PRIVATE
  ${ORB_SLAM3_LIBRARY} ${OpenCV_LIBS} ${Pangolin_LIBRARIES}
  Eigen3::Eigen nlohmann_json::nlohmann_json Threads::Threads)
set_target_properties(catapillar_stereo_imu PROPERTIES BUILD_RPATH "${ORB_SLAM3_ROOT}/lib")
