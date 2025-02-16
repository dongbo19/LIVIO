cmake_minimum_required(VERSION 3.0.2)
project(lidar_odometry)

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

add_executable(point_cloud_process
    src/point_cloud_process.cpp
    src/point_cloud_node.cpp
    )

# target_include_directories(point_cloud_process 
#     PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)

target_link_libraries(point_cloud_process ${catkin_LIBRARIES} ${PCL_LIBRARIES})

# add_executable(direct_ndt_test
#     src/ndt_direct.cpp
#     src/direct_ndt_test.cpp
#     )

# target_include_directories(ndt_odometry 
#     PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)

# target_link_libraries(direct_ndt_test ${catkin_LIBRARIES} ${PCL_LIBRARIES} tbb)


add_executable(direct_ndt
    src/ndt_direct.cpp
    src/ieskf.cpp
    )

# target_include_directories(ndt_odometry 
#     PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)

target_link_libraries(direct_ndt ${catkin_LIBRARIES} ${PCL_LIBRARIES} tbb)