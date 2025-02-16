#pragma once
#include <ros/ros.h>
#include <vector>
#include <eigen3/Eigen/Dense>
#include <opencv2/core/eigen.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <fstream>


extern std::string IMU_TOPIC;
extern std::string POINT_TOPIC;
extern std::string TIME_FIELD;
extern Eigen::Matrix3d R_IMU_LIDAR;
extern Eigen::Vector3d T_IMU_LIDAR;
extern double MIN_RANGE;
extern double MAX_RANGE;
extern std::string SENSOR_TYPE;

void readParameters(ros::NodeHandle &n);