#pragma once

#include <iostream>
#include <string>
#include <mutex>
#include <deque>
#include <ros/ros.h>
#include <std_msgs/Header.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include "utility.hpp"

using namespace std;

// Velodyne
struct PointXYZIRT
{
    PCL_ADD_POINT4D
    PCL_ADD_INTENSITY;
    uint16_t ring;
    float time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIRT,
                                  (float, x, x)
                                  (float, y, y)
                                  (float, z, z)
                                  (float, intensity, intensity)
                                  (uint16_t, ring, ring)
                                  (float, time, time))

struct OusterPointXYZIRT {
    PCL_ADD_POINT4D;
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint16_t ring;
    uint16_t ambient;
    uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(OusterPointXYZIRT,
                                 (float, x, x) 
                                 (float, y, y) 
                                 (float, z, z) 
                                 (float, intensity, intensity)
                                 (uint32_t, t, t) 
                                 (uint16_t, reflectivity, reflectivity)
                                 (uint16_t, ring, ring) 
                                 (uint16_t, ambient, ambient) 
                                 (uint32_t, range, range))

class PointCloudProcess
{
public:

    PointCloudProcess();
    void allocateMemory();
    void resetParameters();

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &laserCloudMsg);
    void imuCallback(const sensor_msgs::Imu::ConstPtr &imu_msg);

    bool pointCloudFilter(const sensor_msgs::PointCloud2ConstPtr &laserCloudMsg);
    bool deskewInfo();
    void imuDeskewInfo();

    void projectPointCloud();

    sensor_msgs::Imu imuConverter(const sensor_msgs::Imu& imu_in);

    pcl::PointXYZI deskewPoint(const pcl::PointXYZI& point, double rel_time);

    void findRotation(double point_time, double& rot_x, double& rot_y, double& rot_z);
    void findPosition(double rel_time, double& pos_x, double& pos_y, double& pos_z);

    ros::Subscriber sub_imu_;
    ros::Subscriber sub_laser_cloud_;
    ros::Publisher pub_laser_cloud_;
    ros::Publisher pub_extracted_cloud_;

    pcl::PointCloud<PointXYZIRT>::Ptr laser_cloudIn_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr extracted_cloud_;

    ros::NodeHandle nh_;
    std::mutex imu_mutex_;
    std::string point_topic_;
    std::string imu_topic_;
    vector<double> R_imu_lidar_vector_;
    vector<double> t_imu_lidar_vector_;
    Eigen::Matrix3d R_imu_lidar_;
    Eigen::Vector3d t_imu_lidar_;
    std::deque<sensor_msgs::Imu> imu_queue_;
    std::deque<sensor_msgs::PointCloud2> cloud_queue_;
    sensor_msgs::PointCloud2 current_cloud_msg_;
    std_msgs::Header cloud_header_;
    double curr_pt_time_;
    double next_pt_time_;
    int deskew_flag_;
    std::string time_field_;
    int curr_imu_pointer_;
    bool imu_compensate_flag_;

    int vec_length_;
    vector<double> imu_rot_x_;
    vector<double> imu_rot_y_;
    vector<double> imu_rot_z_;
    vector<double> imu_rot_time_;

    bool first_point_flag_;
    Eigen::Affine3f trans_start_inverse_;

    double max_point_range_;
    double min_point_range_;

    std::string sensor_type_;

    pcl::PointCloud<OusterPointXYZIRT>::Ptr tmp_ouster_cloudIn_;

    bool has_ring_;
};