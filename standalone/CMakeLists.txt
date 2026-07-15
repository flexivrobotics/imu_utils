cmake_minimum_required(VERSION 3.10)
project(imu_allan_variance)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)

set(IMU_UTILS_SRC ${CMAKE_CURRENT_SOURCE_DIR}/..)

include_directories(
  ${OpenCV_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(imu_allan_variance
  main.cpp
  ${IMU_UTILS_SRC}/src/gyr_lib/allan_gyr.cpp
  ${IMU_UTILS_SRC}/src/gyr_lib/fitallan_gyr.cpp
  ${IMU_UTILS_SRC}/src/acc_lib/allan_acc.cpp
  ${IMU_UTILS_SRC}/src/acc_lib/fitallan_acc.cpp
)

target_link_libraries(imu_allan_variance ${OpenCV_LIBS} ${CERES_LIBRARIES})
