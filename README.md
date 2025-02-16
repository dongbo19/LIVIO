# LIVIO
## A High-Precision Lidar-Visual-Inertial Odometry via Filtering and Optimization
![LIVIO pipeline](https://github.com/dongbo19/LIVIO/blob/main/config/gif/graphical_abstract.png)
# 1. Prerequisites
* System  
  * Ubuntu 20.04  
  * ROS1 noetic
  * C++ 17
* Libraries
  * OpenCV 4.2.0
  * [Ceres Solver](http://ceres-solver.org/installation.html) 1.14.0
  * Eigen 3.3.7
# 2. Build LIVIO
Clone the repository and catkin_make:  
```
cd $(PATH_TO_YOUR_ROS_WS)/src
git clone https://github.com/dongbo19/LIVIO.git
cd ..
catkin_make
source $(PATH_TO_YOUR_ROS_WS)/devel/setup.bash
```
# 3. LIVIO on M2DGR datasets
## 3.1. LIVIO (only LI-SLAM)
First, independently execute the lidar-inertial SLAM system we proposed, which is based on the IESKF. Take the gate_01 for example
```
roslaunch lidar_odometry lidar_odom_m2dgr.launch             # for LI-SLAM
roslaunch lvins_estimator vins_rviz.launch                   # for rviz
rosbag play --pause $(PATH_TO_YOUR_DATASET)/gate_01.bag      # for rosbag
```
![LI-SLAM gate_01](https://github.com/dongbo19/LIVIO/blob/main/config/gif/lidar_odometry_gate_01.gif)
![LI-SLAM gate_02](https://github.com/dongbo19/LIVIO/blob/main/config/gif/lidar_odometry_gate_02.gif)
## 3.2. LIVIO
Take the gate_03 for example
```
roslaunch lidar_odometry lidar_odom_m2dgr.launch             # for LI-SLAM
roslaunch lvins_estimator m2dgr_launch.launch                # for VI-SLAM
roslaunch lvins_estimator vins_rviz.launch                   # for rviz
rosbag play --pause $(PATH_TO_YOUR_DATASET)/gate_03.bag      # for rosbag
```
![LIVIO gate_03](https://github.com/dongbo19/LIVIO/blob/main/config/gif/livio_gate_03.gif)
# 4. Run your own datasets
You need to modify two config files: lidar_config.yaml for LI-SLAM and camera_config.yaml for VI-SLAM, such as the files in lidar_odom_m2dgr.launch and m2dgr_launch.launch.
Some important parameters inf lidar_config.yaml are as follows:
```
sensor_type: We support two lidar types, that is, "velodyne" or "ouster".
time_field: "time" for velodyne, "t" for ouster.
keyframe_pos_thres: keyframe position threshold, with a default value of 1 meter.
keyframe_ang_thres: keyframe angle threshold, with a default value of 5 degrees.
max_keyframe: sub-map size.
```
# 5. Acknowledgement
* The VI-SLAM module is adapted from [VINS-MONO](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)
* The NDT registration code is partially based on [slam_in_autonomous_driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)

