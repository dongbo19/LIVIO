cmake_minimum_required(VERSION 3.0.2)
project(cloud_processing)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf
)

find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(Boost REQUIRED)

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(Eigen3)
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${Boost_INCLUDE_DIR}
)

catkin_package()

add_executable(cloud_processing
    src/parameters.cpp
    src/cloud_processing.cpp
    src/cloud_processing_node.cpp
    )

target_link_libraries(cloud_processing ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBS})