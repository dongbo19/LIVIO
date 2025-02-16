#pragma once

#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <thread>
#include <pthread.h>
#include <iostream>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PointStamped.h>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf/LinearMath/Quaternion.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <eigen3/unsupported/Eigen/MatrixFunctions>
#include <fstream>

#include "./sensors.hpp"
#include "./utility.hpp"
#include "./ndt_direct.hpp"
#include "./tic_toc.h"
// #include "./ndt_incremental.hpp"

using namespace std;

class StaticIMUInit
{
public:
    struct Options
    {
        Options() = default;
        Options(double init_imu_deque_size,
                double init_time_seconds, 
                int init_imu_queue_max_size,
                double max_static_gyro_var,
                double max_static_acce_var,
                double gravity_norm)
                : init_imu_deque_size_(init_imu_deque_size),
                  init_time_seconds_(init_time_seconds),
                  init_imu_queue_max_size_(init_imu_queue_max_size),
                  max_static_gyro_var_(max_static_gyro_var),
                  max_static_acce_var_(max_static_acce_var),
                  gravity_norm_(gravity_norm)
                  {}

        int init_imu_deque_size_;
        double init_time_seconds_;
        int init_imu_queue_max_size_;
        double max_static_gyro_var_;
        double max_static_acce_var_;
        double gravity_norm_;
    };

    StaticIMUInit();

    void setIMUInitParam(const StaticIMUInit::Options& option);

    bool addIMU(const SENSOR_TYPE::IMU& imu);

    bool tryInit();

    bool initFirstIMUPose(const Eigen::Vector3d& aver_acc);

    bool initSuccess() const;

    Eigen::Vector3d getCovGyro() const;
    Eigen::Vector3d getCovAcce() const;
    Eigen::Vector3d getInitBg() const;
    Eigen::Vector3d getInitBa() const;
    Eigen::Vector3d getGravity() const;
    Eigen::Matrix3d getInitR() const;


    Options init_options_;
    bool init_R_flag_;
    bool init_success_;
    Eigen::Vector3d cov_gyro_;
    Eigen::Vector3d cov_acce_;
    Eigen::Vector3d init_bg_;
    Eigen::Vector3d init_ba_;
    Eigen::Vector3d gravity_;
    Eigen::Matrix3d init_R_;
    std::deque<SENSOR_TYPE::IMU> init_imu_deque_;
    double current_time_;
    double init_start_time_;
};

class IESKF
{
public:

    using customObsFunc = std::function<void(const Eigen::Quaterniond& input_q, const Eigen::Vector3d& input_t,
                                            Eigen::Matrix<double, 15, 15>& HT_Vinv_H, Eigen::Matrix<double, 15, 1>& HT_Vinv_r)>;

    struct Options {
        Options() = default;

        Options(double imu_dt,
                double acce_noise,
                double gyro_noise,
                double bias_acce_walk,
                double bias_gyro_walk,
                int num_iterations,
                double quit_eps)
                : imu_dt_(imu_dt),
                  acce_noise_(acce_noise),
                  gyro_noise_(gyro_noise),
                  bias_acce_walk_(bias_acce_walk),
                  bias_gyro_walk_(bias_gyro_walk),
                  num_iterations_(num_iterations),
                  quit_eps_(quit_eps) {}

        int num_iterations_;  // 迭代次数
        double quit_eps_;  // 终止迭代的dx大小

        double imu_dt_;

        // imu parameter
        double acce_noise_;              // 0.08
        double gyro_noise_;             // 0.004
        double bias_acce_walk_;        // 0.0004
        double bias_gyro_walk_;        // 5.0e-6

        void setNoise(double acce_std, double gyro_std)
        {
            acce_noise_ = acce_std;
            gyro_noise_ = gyro_std;
        }
    };

    IESKF();
    void pclCallBack(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void imuCallBack(const sensor_msgs::Imu::ConstPtr &imu_msg);

    void read_param();
    void setIESKFParam(const IESKF::Options& option, const double gravity_norm);

    void setInitialConditions(double acce_std, double gyro_std, const Eigen::Matrix3d& init_R, const Eigen::Vector3d& init_bg, const Eigen::Vector3d& init_ba);
    // bool predict(const SENSOR_TYPE::IMU& imu);

    bool imuAlignment();

    bool midPointPredict(const SENSOR_TYPE::IMU& imu);

    void buildNoise(const IESKF::Options& options);
    void updateState();

    bool updateUsingLidarObs(customObsFunc obs);


    void publish_path();
    void publish_pcl();

    double getTime() const;
    Eigen::Vector3d getP() const;
    Eigen::Vector3d getV() const;
    Eigen::Vector3d getG() const;
    Eigen::Quaterniond getQ() const;

    double imu_current_time_;
    
    // nominal state
    Eigen::Vector3d p_;
    Eigen::Vector3d v_;
    Eigen::Quaterniond q_;
    Eigen::Vector3d ba_;
    Eigen::Vector3d bg_;
    Eigen::Vector3d g_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr undistort_point_cloud_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr undistort_point_imuframe_;

    // error state
    Eigen::Matrix<double, 15, 1> dx_;

    // covariance matrix
    Eigen::Matrix<double, 15, 15> cov_;

    // noise matrix
    Eigen::Matrix<double, 18, 18> Q_;

    Eigen::Matrix<double, 15, 15> Q_euler_;

    Options ieskf_options_;

    bool init_first_pose_flag_;

    StaticIMUInit static_imu_init_;

    string imu_topic_;

    Eigen::Matrix3d R_bi_;

    std::mutex ieskf_mutex_;

    // for midpointintegration
    Eigen::Vector3d acc_0_, gyr_0_;
    Eigen::Vector3d acc_1_, gyr_1_;


    vector<double> R_imu_lidar_vector_;
    vector<double> t_imu_lidar_vector_;
    Eigen::Matrix3d R_imu_lidar_;
    Eigen::Vector3d t_imu_lidar_;
    Eigen::Affine3d T_imu_lidar_;

    Eigen::Affine3d last_pose_;

    double keyframe_pos_thres_;
    double keyframe_ang_thres_;

    ros::NodeHandle nh_;

    bool flg_first_scan_;
    int frame_num_;

    TraNDT3D ndt_;
    // IncNDT3D inc_ndt_;

    bool init_flag_;

    ros::Subscriber sub_cloud_;
    ros::Subscriber sub_imu_;
    ros::Publisher pub_odometry_;
    ros::Publisher pub_path_;
    ros::Publisher pub_local_map_;
    ros::Publisher pub_source_point_;

    nav_msgs::Path ieskf_path_;

    double voxel_left_size_;

    bool first_align_;

    std::deque<pcl::PointCloud<pcl::PointXYZI>::Ptr> scans_in_local_map_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr local_map_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr current_source_point_;

    int max_keyframe_;

    double phi_threshold_;
    double phi_std_;

    double prev_phi_;
    double curr_phi_;
    double forw_phi_;

    double lidar_first_time_;

    double lidar_current_time_;
    bool lidar_first_time_flag_;

    std::mutex imu_mutex_;
    std::deque<SENSOR_TYPE::IMU> imu_queue_;
    std::deque<sensor_msgs::PointCloud2> cloud_queue_;

};

