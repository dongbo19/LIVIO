#include "ieskf.hpp"


StaticIMUInit::StaticIMUInit()
{
    init_R_flag_ = false;
    init_success_ = false;
    cov_gyro_ = Eigen::Vector3d::Zero();
    cov_acce_ = Eigen::Vector3d::Zero();
    init_bg_ = Eigen::Vector3d::Zero();
    init_ba_ = Eigen::Vector3d::Zero();
    init_R_ = Eigen::Matrix3d::Identity();
}


void StaticIMUInit::setIMUInitParam(const StaticIMUInit::Options& option)
{
    init_options_ = option;
    gravity_ << 0.0, 0.0, -init_options_.gravity_norm_;
    current_time_ = 0.0;
    init_start_time_ = 0.0;
}

bool StaticIMUInit::addIMU(const SENSOR_TYPE::IMU& imu)
{
    if(init_success_)
        return true;
    
    if(init_imu_deque_.empty())
    {
        init_start_time_ = imu.timestamp_;
    }

    init_imu_deque_.push_back(imu);

    double init_time = imu.timestamp_ - init_start_time_;
    if(init_time > init_options_.init_time_seconds_)
    {
        tryInit();
    }

    while(static_cast<int>(init_imu_deque_.size()) > init_options_.init_imu_queue_max_size_)
    {
        init_imu_deque_.pop_front();
    }

    current_time_ = imu.timestamp_;
    return false;
}

bool StaticIMUInit::initFirstIMUPose(const Eigen::Vector3d& aver_acc)
{
    if(!init_R_flag_)
    {
        Eigen::Matrix3d R0 = Utility::g2R(aver_acc);
        
        Eigen::Vector3d ypr_tmp = Utility::R2ypr(R0);
        // // double yaw = Utility::R2rpy(R0).z();
        // // R0 = Utility::rpy2R(Eigen::Matrix<T, 3, 1>{0, 0, yaw}) * R0;
        ROS_INFO("[init] roll: %f, pitch: %f, yaw: %f", ypr_tmp.z(), ypr_tmp.y(), ypr_tmp.x());

        init_R_ = R0;

        init_R_flag_ = true;
    }

    return init_R_flag_;
}

bool StaticIMUInit::tryInit()
{
    if(init_imu_deque_.size() < init_options_.init_imu_deque_size_)
    {
        return false;
    }
    
    Eigen::Vector3d mean_gyro, mean_acce;
    computeMeanAndCovDiag(init_imu_deque_, mean_gyro, cov_gyro_, [this](const SENSOR_TYPE::IMU& imu) {return imu.gyro_;});
    computeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [this](const SENSOR_TYPE::IMU& imu) {return imu.acce_;});

    if(initFirstIMUPose(mean_acce))
    {
        // gravity_ = -mean_acce / mean_acce.norm() * options_.gravity_norm_;

        // computeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [this](const SENSOR_TYPE::IMU& imu) {return imu.acce_ + gravity_;});
        computeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [this](const SENSOR_TYPE::IMU& imu) {return imu.acce_ + init_R_.transpose() * gravity_;});


        if(cov_gyro_.norm() > init_options_.max_static_gyro_var_)
        {
            ROS_INFO("[init] too large gyro noise: %f > %f",  cov_gyro_.norm(),init_options_.max_static_gyro_var_);

            return false;
        }

        if(cov_acce_.norm() > init_options_.max_static_acce_var_)
        {
            ROS_INFO("[init] too large acce noise: %f > %f",  cov_acce_.norm(),init_options_.max_static_acce_var_);

            return false;
        }

        init_ba_ = mean_acce;
        init_bg_ = mean_gyro;

        ROS_INFO("!!! IMU Init success !!!");
        ROS_INFO("[init] time:  %f", current_time_ - init_start_time_);
        ROS_INFO("[init] init ba: %f, %f, %f", init_ba_.x(), init_ba_.y(), init_ba_.z());
        ROS_INFO("[init] init bg: %f, %f, %f", init_bg_.x(), init_bg_.y(), init_bg_.z());
        ROS_INFO("[init] acce cov: %10.8f, %10.8f, %10.8f", cov_acce_.x(), cov_acce_.y(), cov_acce_.z());
        ROS_INFO("[init] gyro cov: %10.8f, %10.8f, %10.8f", cov_gyro_.x(), cov_gyro_.y(), cov_gyro_.z());
        ROS_INFO("[init] gravity: %f, %f, %f", gravity_.x(), gravity_.y(), gravity_.z());
        ROS_INFO("[init] gravity norm: %f", gravity_.norm());
        ROS_INFO("[init] mean acce: %f, %f, %f", mean_acce.x(), mean_acce.y(), mean_acce.z());
        ROS_INFO("[init] mean gyro: %f, %f, %f", mean_gyro.x(), mean_gyro.y(), mean_gyro.z());

        init_success_ = true;
        
        return true;
    }
}

bool StaticIMUInit::initSuccess() const 
{
    return init_success_;
}

Eigen::Vector3d StaticIMUInit::getCovGyro() const 
{
    return cov_gyro_;
}

Eigen::Vector3d StaticIMUInit::getCovAcce() const 
{
    return cov_acce_;
}

Eigen::Vector3d StaticIMUInit::getInitBg() const 
{
    return init_bg_;
}
Eigen::Vector3d StaticIMUInit::getInitBa() const 
{
    return init_ba_;
}

Eigen::Vector3d StaticIMUInit::getGravity() const 
{
    return gravity_;
}

Eigen::Matrix3d StaticIMUInit::getInitR() const 
{
    return init_R_;
}

double IESKF::getTime() const 
{
    return imu_current_time_;
}

Eigen::Vector3d IESKF::getP() const 
{
    return p_;
}

Eigen::Vector3d IESKF::getV() const 
{
    return v_;
}

Eigen::Vector3d IESKF::getG() const 
{
    return g_;
}

Eigen::Quaterniond IESKF::getQ() const 
{
    return q_;
}

IESKF::IESKF()
{
    imu_current_time_ = 0.0;

    lidar_current_time_ = 0.0;

    lidar_first_time_ = 0.0;
    lidar_first_time_flag_ = true;

    p_ = Eigen::Vector3d::Zero();
    v_ = Eigen::Vector3d::Zero();
    q_ = Eigen::Quaterniond::Identity();
    ba_ = Eigen::Vector3d::Zero();
    bg_ = Eigen::Vector3d::Zero();

    dx_ = Eigen::Matrix<double, 15, 1>::Zero();

    // cov_ = Eigen::Matrix<double, 15, 15>::Zero();
    cov_ = Eigen::Matrix<double, 15, 15>::Identity();

    Q_ = Eigen::Matrix<double, 18, 18>::Zero();


    init_flag_ = false;

    first_align_ = true;

    prev_phi_ = 0.0;
    curr_phi_ = 0.0;
    forw_phi_ = 0.0;

    last_pose_.setIdentity();

    read_param();

    Q_euler_.setZero();


    T_imu_lidar_.linear() = R_imu_lidar_;
    T_imu_lidar_.translation() = t_imu_lidar_;

    undistort_point_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    undistort_point_imuframe_.reset(new pcl::PointCloud<pcl::PointXYZI>());

    local_map_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    current_source_point_.reset(new pcl::PointCloud<pcl::PointXYZI>());

    flg_first_scan_ = true;
    frame_num_ = 0;

    sub_cloud_ = nh_.subscribe<sensor_msgs::PointCloud2>("/lidar/cloud_deskewed", 100, &IESKF::pclCallBack, this, ros::TransportHints().tcpNoDelay());
    sub_imu_ = nh_.subscribe<sensor_msgs::Imu>(imu_topic_, 10, &IESKF::imuCallBack, this, ros::TransportHints().tcpNoDelay());
    pub_odometry_ = nh_.advertise<nav_msgs::Odometry>("/ieskf/odometry", 1);
    pub_path_ = nh_.advertise<nav_msgs::Path>("/ieskf/path", 1);
    pub_local_map_ = nh_.advertise<sensor_msgs::PointCloud2>("/ieskf/point_cloud", 1);
    pub_source_point_ = nh_.advertise<sensor_msgs::PointCloud2>("/ieskf/source_point", 1);
}

void IESKF::read_param()
{
    nh_.param<std::string>("/imu_topic", imu_topic_, "/zed2i/zed_node/imu/data");
    ROS_INFO("imu_topic: %s", imu_topic_.c_str());

    nh_.param<vector<double>>("/R_imu_lidar", R_imu_lidar_vector_, vector<double>());
    R_imu_lidar_ = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(R_imu_lidar_vector_.data(), 3, 3);

    cout << "R_imu_lidar: " << R_imu_lidar_ << endl;

    nh_.param<vector<double>>("/t_imu_lidar", t_imu_lidar_vector_, vector<double>());
    t_imu_lidar_ = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(t_imu_lidar_vector_.data(), 3, 1);

    cout << "t_imu_lidar: " << t_imu_lidar_ << endl;

    nh_.param<double>("/keyframe_pos_thres", keyframe_pos_thres_, 1.0);
    nh_.param<double>("/keyframe_ang_thres", keyframe_ang_thres_, 0.2);

    nh_.param<double>("/voxel_left_size", voxel_left_size_, 0.4);

    nh_.param<int>("/max_keyframe", max_keyframe_, 30);

    ROS_INFO("keyframe_pos_thres: %5.3f", keyframe_pos_thres_);
    ROS_INFO("keyframe_ang_thres: %5.3f", keyframe_ang_thres_);
    ROS_INFO("voxel_left_size: %5.3f", voxel_left_size_);
    ROS_INFO("max_keyframe: %d", max_keyframe_);

    double gravity_norm;
    nh_.param<double>("/gravity_norm", gravity_norm, 9.81);

    // read initilization parameters
    int init_imu_deque_size;
    double init_time_seconds;
    int init_imu_queue_max_size;
    double max_static_gyro_var;
    double max_static_acce_var;

    nh_.param<int>("/static_init/init_imu_deque_size", init_imu_deque_size, 20);
    nh_.param<double>("/static_init/init_time_seconds", init_time_seconds, 5.0);
    nh_.param<int>("/static_init/init_imu_queue_max_size", init_imu_queue_max_size, 200);
    nh_.param<double>("/static_init/max_static_gyro_var", max_static_gyro_var, 0.5);
    nh_.param<double>("/static_init/max_static_acce_var", max_static_acce_var, 0.05);

    StaticIMUInit::Options init_options(init_imu_deque_size, init_time_seconds, init_imu_queue_max_size, 
                                                max_static_gyro_var, max_static_acce_var, gravity_norm);
    static_imu_init_.setIMUInitParam(init_options);

    ROS_INFO("[................Static init parameter................]");
    ROS_INFO("init_imu_deque_size: %d", init_imu_deque_size);
    ROS_INFO("init_time_seconds: %5.3f", init_time_seconds);
    ROS_INFO("init_imu_queue_max_size: %d", init_imu_queue_max_size);
    ROS_INFO("max_static_gyro_var: %5.3f", max_static_gyro_var);
    ROS_INFO("max_static_acce_var: %5.3f", max_static_acce_var);
    ROS_INFO("gravity_norm: %5.3f", gravity_norm);

    nh_.param<double>("/phi_constraint/phi_threshold", phi_threshold_, 0.0001);
    nh_.param<double>("/phi_constraint/phi_std", phi_std_, 0.01);

    ROS_INFO("[................Phi constraint parameter................]");
    ROS_INFO("phi_threshold: %f", phi_threshold_);
    ROS_INFO("phi_std: %f", phi_std_);

    // read eskf parameters
    double imu_dt;
    double acce_noise;
    double gyro_noise;
    double bias_acce_walk;
    double bias_gyro_walk;
    double num_iteration;
    double quit_eps;

    nh_.param<double>("/ieskf_imu/imu_dt", imu_dt, 0.01);
    nh_.param<double>("/ieskf_imu/acce_noise", acce_noise, 0.08);
    nh_.param<double>("/ieskf_imu/gyro_noise", gyro_noise, 0.004);
    nh_.param<double>("/ieskf_imu/bias_acce_walk", bias_acce_walk, 0.0004);
    nh_.param<double>("/ieskf_imu/bias_gyro_walk", bias_gyro_walk, 5.0e-6);
    nh_.param<double>("/ieskf_imu/num_iteration", num_iteration, 3);
    nh_.param<double>("/ieskf_imu/quit_eps", quit_eps, 0.001);


    ROS_INFO("[................ESKF parameter................]");
    ROS_INFO("eskf_imu.imu_dt: %5.3f", imu_dt);
    ROS_INFO("eskf_imu.acce_noise: %10.6f", acce_noise);
    ROS_INFO("eskf_imu.gyro_noise: %10.6f", gyro_noise);
    ROS_INFO("eskf_imu.bias_acce_walk: %10.6f", bias_acce_walk);
    ROS_INFO("eskf_imu.bias_gyro_walk: %10.6f", bias_gyro_walk);
    ROS_INFO("eskf_imu.num_iteration: %10.6f", num_iteration);
    ROS_INFO("eskf_imu.quit_eps: %10.6f", quit_eps);


    IESKF::Options ieskf_options(imu_dt, acce_noise, gyro_noise, bias_acce_walk, bias_gyro_walk, num_iteration, quit_eps);
    
    setIESKFParam(ieskf_options, gravity_norm);

    int max_iteration;
    double voxel_size;
    int min_effective_pts;
    int min_pts_in_voxel;
    int max_pts_in_voxel;
    double eps;
    double res_outlier_th;
    int capacity;
    double info_ratio;

    nh_.param<int>("/ndt/max_iter", max_iteration, 4);
    nh_.param<double>("/ndt/voxel_size", voxel_size, 0.2);
    nh_.param<int>("/ndt/min_effective_pts", min_effective_pts, 10);
    nh_.param<int>("/ndt/min_pts_in_voxel", min_pts_in_voxel, 5);
    nh_.param<int>("/ndt/max_pts_in_voxel", max_pts_in_voxel, 50);
    nh_.param<double>("/ndt/eps", eps, 0.0001);
    nh_.param<double>("/ndt/res_outlier_th", res_outlier_th, 5.0);
    nh_.param<int>("/ndt/capacity", capacity, 100000);
    nh_.param<double>("/ndt/info_ratio", info_ratio, 1.0);

    ROS_INFO("[................NDT parameter................]");
    ROS_INFO("ndt.max_iter: %d", max_iteration);
    ROS_INFO("ndt.voxel_size: %10.6f", voxel_size);
    ROS_INFO("ndt.min_effective_pts: %d", min_effective_pts);
    ROS_INFO("ndt.min_pts_in_voxel: %d", min_pts_in_voxel);
    ROS_INFO("ndt.max_pts_in_voxel: %d", max_pts_in_voxel);
    ROS_INFO("ndt.eps: %10.6f", eps);
    ROS_INFO("ndt.res_outlier_th: %10.6f", res_outlier_th);
    ROS_INFO("ndt.capacity: %d", capacity);
    ROS_INFO("ndt.info_ratio: %f", info_ratio);

    TraNDT3D::Options ndt_options(max_iteration, voxel_size, min_effective_pts, min_pts_in_voxel, max_pts_in_voxel, 
                                    eps, res_outlier_th, static_cast<size_t>(capacity), info_ratio);
    
    ndt_.initNDT(ndt_options);
}

void IESKF::setIESKFParam(const IESKF::Options& option, const double gravity_norm)
{
    g_ << 0, 0, -gravity_norm;
    ieskf_options_ = option;
    buildNoise(ieskf_options_);
}


void IESKF::setInitialConditions(double acce_std, double gyro_std, const Eigen::Matrix3d& init_R, const Eigen::Vector3d& init_bg, const Eigen::Vector3d& init_ba)
{
    ieskf_options_.setNoise(acce_std, gyro_std);
    buildNoise(ieskf_options_);
    bg_ = init_bg;
    ba_ = init_ba;

    q_ = Eigen::Quaterniond(init_R);
    q_.normalize();

    ROS_INFO("[setInitialConditions] acc noise: %10.6f", ieskf_options_.acce_noise_);
    ROS_INFO("[setInitialConditions] gyr noise: %10.6f", ieskf_options_.gyro_noise_);
    ROS_INFO("[setInitialConditions] ba_: %10.6f, %10.6f, %10.6f", ba_.x(), ba_.y(), ba_.z());
    ROS_INFO("[setInitialConditions] bg_: %10.6f, %10.6f, %10.6f", bg_.x(), bg_.y(), bg_.z());
}

void IESKF::imuCallBack(const sensor_msgs::Imu::ConstPtr &imu_msg)
{

    double t = imu_msg->header.stamp.toSec();
    double dx = imu_msg->linear_acceleration.x;
    double dy = imu_msg->linear_acceleration.y;
    double dz = imu_msg->linear_acceleration.z;
    double rx = imu_msg->angular_velocity.x;
    double ry = imu_msg->angular_velocity.y;
    double rz = imu_msg->angular_velocity.z;

    // ROS_INFO("Base IMU timestamp: %f", t);

    Vector3d acc_inertial(dx, dy, dz);
    Vector3d gyr_inertial(rx, ry, rz);

    const SENSOR_TYPE::IMU imu_meas(t, gyr_inertial, acc_inertial);

    std::lock_guard<std::mutex> imu_lock(imu_mutex_); 
    imu_queue_.push_back(imu_meas);

    if(!static_imu_init_.initSuccess())
    {
        static_imu_init_.addIMU(imu_meas);
    }
    else
    {
        if(!init_flag_)
        {
            double acce_std = sqrt(static_imu_init_.getCovAcce().norm());
            double gyro_std = sqrt(static_imu_init_.getCovGyro().norm());
            ROS_INFO("options.acce_noise_: %10.6f", acce_std);
            ROS_INFO("options.gyro_noise_: %10.6f", gyro_std);

            setInitialConditions(acce_std, gyro_std, static_imu_init_.getInitR(), static_imu_init_.getInitBg(), static_imu_init_.getInitBa());
            init_flag_ = true;
        }
    }
}

bool IESKF::imuAlignment()
{
    std::lock_guard<std::mutex> imu_lock(imu_mutex_); 
    if(imu_queue_.empty() || imu_queue_.back().timestamp_ < lidar_current_time_)
        return false;
    
    while(imu_queue_.front().timestamp_ < lidar_current_time_ + 0.01)
    {
        SENSOR_TYPE::IMU tmp_imu = imu_queue_.front();
        midPointPredict(tmp_imu);
        imu_queue_.pop_front();
    }
    
    return true;

}

// ------------------------- for direct NDT ---------------------------
void IESKF::pclCallBack(const sensor_msgs::PointCloud2::ConstPtr& pcl_msg)
{
    TicToc ieskf_ts;

    if(lidar_first_time_flag_)
    {
        lidar_first_time_ = pcl_msg->header.stamp.toSec();
        lidar_first_time_flag_ = false;
    }

    if(static_imu_init_.initSuccess() && init_flag_)
    {
        lidar_current_time_ = pcl_msg->header.stamp.toSec();

        if(!imuAlignment())
        {
            return;
        }
        
        ros::Time start_time = ros::Time::now();

        // undistort_point_cloud_每次循环结束都要被clear一下更好？
        pcl::fromROSMsg(*pcl_msg, *undistort_point_cloud_);

        // 将去畸变的点云从lidar坐标系转换到imu坐标系
        pcl::transformPointCloud(*undistort_point_cloud_, *undistort_point_imuframe_, T_imu_lidar_);

        pcl::VoxelGrid<pcl::PointXYZI> voxel;
        voxel.setLeafSize(voxel_left_size_, voxel_left_size_, voxel_left_size_);
        voxel.setInputCloud(undistort_point_imuframe_);

        pcl::PointCloud<pcl::PointXYZI>::Ptr current_point_filter(new pcl::PointCloud<pcl::PointXYZI>());
        voxel.filter(*current_point_filter);

        Eigen::Affine3d curr_pose;

        /// the first scan
        if (first_align_) 
        {
            curr_pose.linear() = q_.toRotationMatrix();
            curr_pose.translation() = p_;
            pcl::PointCloud<pcl::PointXYZI>::Ptr first_point_world(new pcl::PointCloud<pcl::PointXYZI>());
            pcl::transformPointCloud(*current_point_filter, *first_point_world, curr_pose);

            local_map_.reset(new pcl::PointCloud<pcl::PointXYZI>());
            scans_in_local_map_.emplace_back(first_point_world);
            *local_map_ += *first_point_world;
            ndt_.setTarget(local_map_);
            first_align_ = false;
            return;

        }

        ndt_.setSource(current_point_filter);


        *current_source_point_ = *current_point_filter;

        updateUsingLidarObs([this](const Eigen::Quaterniond& input_quat, const Eigen::Vector3d& input_trans, 
                                        Eigen::Matrix<double, 15, 15> &HTVH, Eigen::Matrix<double, 15, 1> &HTVr) 
        {
            ndt_.computeResidualAndJacobians(input_quat, input_trans, HTVH, HTVr);
        });

        ros::Time end_time = ros::Time::now();

        cout << "duration time: " << 1000 * (end_time - start_time).toSec() << endl;

        curr_pose.linear() = q_.toRotationMatrix();
        curr_pose.translation() = p_;

        Eigen::Affine3d delta_pose = last_pose_.inverse() * curr_pose;

        double x, y, z, roll, pitch, yaw;
        pcl::getTranslationAndEulerAngles(delta_pose, x, y, z, roll, pitch, yaw);

        roll *= 180.0 / M_PI;
        pitch *= 180.0 / M_PI;
        yaw *= 180.0 / M_PI; 

        if(sqrt(x*x+y*y+z*z)>keyframe_pos_thres_ || fabs(roll) > keyframe_ang_thres_ 
            || fabs(pitch) > keyframe_ang_thres_ || fabs(yaw) > keyframe_ang_thres_)
        {
            last_pose_ = curr_pose;

            pcl::PointCloud<pcl::PointXYZI>::Ptr current_point_world(new pcl::PointCloud<pcl::PointXYZI>());
            pcl::transformPointCloud(*current_point_filter, *current_point_world, curr_pose);

            scans_in_local_map_.emplace_back(current_point_world);

            if(scans_in_local_map_.size() > max_keyframe_)
            {
                scans_in_local_map_.pop_front();
            }
            local_map_.reset(new pcl::PointCloud<pcl::PointXYZI>());
            for(auto & scan : scans_in_local_map_)
            {
                *local_map_ += *scan;
            }
            ndt_.setTarget(local_map_);

        }

        std::ofstream ieskf_ts_file("/home/d/ros_ws/livio_ws/results/time_consumption/ieskf_ndt_ts.txt", std::ios::app);
        ieskf_ts_file.setf(std::ios::fixed, std::ios::floatfield);
        ieskf_ts_file.precision(15);

        ieskf_ts_file << ieskf_ts.toc() << std::endl;
    
        ieskf_ts_file.close();

        cout << "ieskf time consumption: " << ieskf_ts.toc() << "ms" << endl;

        publish_path();
        publish_pcl();
    }
    
    return;
}

bool IESKF::midPointPredict(const SENSOR_TYPE::IMU& imu)
{
    assert(imu.timestamp_ >= imu_current_time_);
    double dt = imu.timestamp_ - imu_current_time_;

    // ROS_INFO("[midPointPredict] Previous IMU timestamp: %f", imu_current_time_);
    // ROS_INFO("[midPointPredict] Current IMU timestamp: %f", imu.timestamp_);
    // ROS_INFO("[midPointPredict] dt: %f", dt);

    if(dt > (5 * ieskf_options_.imu_dt_) ) {
        ROS_INFO("skip this imu because dt = %14.6f, 5 * eskf_options_.imu_dt_ = %14.6f", dt, 5 * ieskf_options_.imu_dt_);
        imu_current_time_ = imu.timestamp_;
        acc_0_ = imu.acce_;
        gyr_0_ = imu.gyro_;
        return false;
    }

    // ------------------------------------------------------------------
    Eigen::Vector3d un_acc_0 = q_ * (acc_0_ - ba_) + g_;
    Eigen::Vector3d un_gyr = 0.5 * (gyr_0_ + imu.gyro_) - bg_;
    Eigen::Quaterniond next_q = q_ * Eigen::Quaterniond(1, un_gyr(0) * dt / 2, un_gyr(1) * dt / 2, un_gyr(2) * dt / 2);
    Eigen::Vector3d un_acc_1 = next_q * (imu.acce_ - ba_) + g_;
    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
    Eigen::Vector3d next_p = p_ + v_ * dt + 0.5 * un_acc * dt * dt;
    Eigen::Vector3d next_v = v_ + un_acc * dt;

    Eigen::Vector3d w_x = 0.5 * (gyr_0_ + imu.gyro_) - bg_;
    Eigen::Vector3d a_0_x = acc_0_ - ba_;
    Eigen::Vector3d a_1_x = imu.acce_ - ba_;
    Matrix3d R_w_x, R_a_0_x, R_a_1_x;

    R_w_x << 0, -w_x(2), w_x(1),
            w_x(2), 0, -w_x(0),
            -w_x(1), w_x(0), 0;
    R_a_0_x << 0, -a_0_x(2), a_0_x(1),
            a_0_x(2), 0, -a_0_x(0),
            -a_0_x(1), a_0_x(0), 0;

    R_a_1_x << 0, -a_1_x(2), a_1_x(1),
            a_1_x(2), 0, -a_1_x(0),
            -a_1_x(1), a_1_x(0), 0;

    Eigen::MatrixXd F = MatrixXd::Zero(15, 15);
    F.block<3, 3>(0, 0) = Matrix3d::Identity();
    F.block<3, 3>(0, 3) = -0.25 * q_.toRotationMatrix() * R_a_0_x * dt * dt + 
                          -0.25 * next_q.toRotationMatrix() * R_a_1_x * (Matrix3d::Identity() - R_w_x * dt) * dt * dt;
    F.block<3, 3>(0, 6) = Matrix3d::Identity() * dt;
    F.block<3, 3>(0, 9) = -0.25 * (q_.toRotationMatrix() + next_q.toRotationMatrix()) * dt * dt;
    F.block<3, 3>(0, 12) = 0.25 * next_q.toRotationMatrix() * R_a_1_x * dt * dt * dt;
    F.block<3, 3>(3, 3) = Matrix3d::Identity() - R_w_x * dt;
    F.block<3, 3>(3, 12) = -1.0 * Matrix3d::Identity() * dt;
    F.block<3, 3>(6, 3) = -0.5 * q_.toRotationMatrix() * R_a_0_x * dt + 
                          -0.5 * next_q.toRotationMatrix() * R_a_1_x * (Matrix3d::Identity() - R_w_x * dt) * dt;
    F.block<3, 3>(6, 6) = Matrix3d::Identity();
    F.block<3, 3>(6, 9) = -0.5 * (q_.toRotationMatrix() + next_q.toRotationMatrix()) * dt;
    F.block<3, 3>(6, 12) = 0.5 * next_q.toRotationMatrix() * R_a_1_x * dt * dt;
    F.block<3, 3>(9, 9) = Matrix3d::Identity();
    F.block<3, 3>(12, 12) = Matrix3d::Identity();

    Eigen::MatrixXd V = MatrixXd::Zero(15, 18);
    V.block<3, 3>(0, 0) = 0.25 * q_.toRotationMatrix() * dt * dt;
    V.block<3, 3>(0, 3) = -0.25 * next_q.toRotationMatrix() * R_a_1_x * dt * dt * 0.5 * dt;
    V.block<3, 3>(0, 6) = 0.25 * next_q.toRotationMatrix() * dt * dt;
    V.block<3, 3>(0, 9) = V.block<3, 3>(0, 3);
    V.block<3, 3>(3, 3) = 0.5 * Matrix3d::Identity() * dt;
    V.block<3, 3>(3, 9) = 0.5 * Matrix3d::Identity() * dt;
    V.block<3, 3>(6, 0) = 0.5 * q_.toRotationMatrix() * dt;
    V.block<3, 3>(6, 3) = -0.5 * next_q.toRotationMatrix() * R_a_1_x * dt * 0.5 * dt;
    V.block<3, 3>(6, 6) = 0.5 * next_q.toRotationMatrix() * dt;
    V.block<3, 3>(6, 9) = V.block<3, 3>(6, 3);
    V.block<3, 3>(9, 12) = Matrix3d::Identity() * dt;
    V.block<3, 3>(12, 15) = Matrix3d::Identity() * dt;
    // ------------------------------------------------------------------------

    // dx_ = F * dx_;
    cov_ = F * cov_.eval() * F.transpose() + V * Q_ * V.transpose();

    imu_current_time_ = imu.timestamp_;

    acc_0_ = imu.acce_;
    gyr_0_ = imu.gyro_;

    p_ = next_p;
    v_ = next_v;
    q_ = next_q;
    q_.normalize();

    prev_phi_ = curr_phi_;
    curr_phi_ = forw_phi_;
    forw_phi_ = Utility::R2ypr(q_.toRotationMatrix()).x();

    return true;
}

void IESKF::updateState() 
{
    p_ += dx_.block<3, 1>(0, 0);

    Eigen::Quaterniond pert_q = Eigen::Quaterniond(1, dx_(3, 0) / 2, dx_(4, 0) / 2, dx_(5, 0) / 2);
    // ROS_INFO("odom pert_rpy: %10.6f, %10.6f, %10.6f", Utility::R2ypr(pert_q.toRotationMatrix()).z(), Utility::R2ypr(pert_q.toRotationMatrix()).y(), Utility::R2ypr(pert_q.toRotationMatrix()).x());

    Eigen::Matrix3d pert_R_Identity = pert_q.toRotationMatrix() * pert_q.toRotationMatrix().transpose();

    // ROS_INFO("pert_R * pert_R^T: %5.3f, %5.3f, %5.3f,", pert_R_Identity(0,0),pert_R_Identity(0,1),pert_R_Identity(0,2));
    // ROS_INFO("                   %5.3f, %5.3f, %5.3f,", pert_R_Identity(1,0),pert_R_Identity(1,1),pert_R_Identity(1,2));
    // ROS_INFO("                   %5.3f, %5.3f, %5.3f",  pert_R_Identity(2,0),pert_R_Identity(2,1),pert_R_Identity(2,2));

    q_ = q_ * pert_q;
    q_.normalize();

    v_ += dx_.block<3, 1>(6, 0);

    // ROS_INFO("odom result_rpy: %10.6f, %10.6f, %10.6f", Utility::R2ypr(q_.toRotationMatrix()).z(), Utility::R2ypr(q_.toRotationMatrix()).y(), Utility::R2ypr(q_.toRotationMatrix()).x());

    ba_ += dx_.block<3, 1>(9, 0);

    bg_ += dx_.block<3, 1>(12, 0);
}


void IESKF::buildNoise(const IESKF::Options& options) {
    double acce_noise = options.acce_noise_;
    double gyro_noise = options.gyro_noise_;
    double acce_walk = options.bias_acce_walk_;
    double gyro_walk = options.bias_gyro_walk_;

    double acce_noise2 = acce_noise;    // * acce_noise
    double gyro_noise2 = gyro_noise;    // * gyro_noise
    double acce_walk2 = acce_walk;      // * acce_walk
    double gyro_walk2 = gyro_walk;      // * gyro_walk

    // set process noise
    Q_.block<3, 3>(0, 0) = (acce_noise) * Matrix3d::Identity();
    Q_.block<3, 3>(3, 3) = (gyro_noise) * Matrix3d::Identity();
    Q_.block<3, 3>(6, 6) = (acce_noise) * Matrix3d::Identity();
    Q_.block<3, 3>(9, 9) = (gyro_noise) * Matrix3d::Identity();
    Q_.block<3, 3>(12, 12) = (acce_walk) * Matrix3d::Identity();
    Q_.block<3, 3>(15, 15) = (gyro_walk) * Matrix3d::Identity();

    Q_euler_.diagonal() << 0,0,0,gyro_noise,gyro_noise,gyro_noise,acce_noise,acce_noise,acce_noise,acce_walk,acce_walk,acce_walk,gyro_walk,gyro_walk,gyro_walk;

}

bool IESKF::updateUsingLidarObs(customObsFunc obs)
{
    // H阵由用户给定
    Eigen::Vector3d start_p = p_;
    Eigen::Quaterniond start_q = q_;
    Eigen::Vector3d start_v = v_;
    Eigen::Vector3d start_ba = ba_;
    Eigen::Vector3d start_bg = bg_;

    Eigen::Matrix<double, 15, 1> dx_new;

    Eigen::Matrix<double, 15, 1> HTVr;
    Eigen::Matrix<double, 15, 15> HTVH;

    Eigen::Matrix<double, 15, 15> Pk, Qk;

    for (int iter = 0; iter < ieskf_options_.num_iterations_; ++iter) 
    {
        obs(q_, p_, HTVH, HTVr);


        dx_new.block<3, 1>(0, 0) = p_ - start_p;
        dx_new.block<3, 1>(3, 0) = 2 * (start_q.inverse() * q_).vec();
        dx_new.block<3, 1>(6, 0) = v_ - start_v;
        dx_new.block<3, 1>(9, 0) = ba_ - start_ba;
        dx_new.block<3, 1>(12, 0) = bg_ - start_bg;

        // 投影P
        Eigen::Matrix<double, 15, 15> J = Eigen::Matrix<double, 15, 15>::Identity();

        J.template block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() - 0.5 * Utility::skewSymmetric(dx_new.block<3, 1>(3, 0));
        Pk = J.inverse() * cov_ * J.inverse().transpose();

        // 卡尔曼更新
        Qk = (Pk.inverse() + HTVH).inverse();

        dx_ = Qk * HTVr + (Qk * HTVH - Eigen::Matrix<double, 15, 15>::Identity()) * J.inverse() * dx_new;

        // dx合入名义变量
        updateState();

        if (dx_.norm() < ieskf_options_.quit_eps_) 
        {
            cout << "iter: " << iter << ", converge" << endl;
            break;
        }
    }

    cov_ = (Eigen::Matrix<double, 15, 15>::Identity() - Qk * HTVH) * Pk;

    return true;
}


void IESKF::publish_path()
{
    cout.precision(15);
    cout << "[pub]imu time: " << imu_current_time_ << endl;
    cout << "[pub]lidar time: " << lidar_current_time_ << endl;
    nav_msgs::Odometry odometry;
    odometry.header.stamp = ros::Time(lidar_current_time_);
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "imu_link";
    odometry.pose.pose.position.x = p_.x();
    odometry.pose.pose.position.y = p_.y();
    odometry.pose.pose.position.z = p_.z();
    odometry.pose.pose.orientation.x = q_.x();
    odometry.pose.pose.orientation.y = q_.y();
    odometry.pose.pose.orientation.z = q_.z();
    odometry.pose.pose.orientation.w = q_.w();

    for(int i = 0; i < 6; i++)
    {
        for(int j = 0; j < 6; j++)
        {
            odometry.pose.covariance[i * 6 + j] = cov_(i, j);
        }
    }

    odometry.twist.twist.linear.x = v_.x();
    odometry.twist.twist.linear.y = v_.y();
    odometry.twist.twist.linear.z = v_.z();
    pub_odometry_.publish(odometry);

    geometry_msgs::PoseStamped pose_stamped;
    pose_stamped.header.stamp = ros::Time(lidar_current_time_);
    pose_stamped.header.frame_id = "odom";
    pose_stamped.pose = odometry.pose.pose;
    
    ieskf_path_.header.stamp = ros::Time(lidar_current_time_);
    ieskf_path_.header.frame_id = "odom";
    ieskf_path_.poses.push_back(pose_stamped);
    pub_path_.publish(ieskf_path_);

    std::ofstream lidar_path_file("/home/d/ros_ws/livio_ws/results/ieskf_ndt_pose.txt", std::ios::app);
    lidar_path_file.setf(std::ios::fixed, std::ios::floatfield);
    lidar_path_file.precision(15);

    lidar_path_file << lidar_current_time_ << " "
                    << p_.x() << " "
                    << p_.y() << " "
                    << p_.z() << " "
                    << q_.x() << " "
                    << q_.y() << " "
                    << q_.z() << " "
                    << q_.w() << std::endl;
    
    lidar_path_file.close();

    static tf::TransformBroadcaster br;

    // transformation from odom to world
    tf::Transform transform_world_odom;
    tf::Quaternion tmp_q_world_odom;

    transform_world_odom.setOrigin(tf::Vector3(0.0, 0.0, 0.0));
    tmp_q_world_odom.setW(1.0);
    tmp_q_world_odom.setX(0.0);
    tmp_q_world_odom.setY(0.0);
    tmp_q_world_odom.setZ(0.0);

    transform_world_odom.setRotation(tmp_q_world_odom);
    br.sendTransform(tf::StampedTransform(transform_world_odom, ros::Time(lidar_current_time_), "world", "odom"));


    tf::Transform transform_odom_imu;
    tf::Quaternion tmp_q_odom_imu;

    transform_odom_imu.setOrigin(tf::Vector3(p_.x(),
                                             p_.y(),
                                             p_.z()));
    tmp_q_odom_imu.setW(q_.w());
    tmp_q_odom_imu.setX(q_.x());
    tmp_q_odom_imu.setY(q_.y());
    tmp_q_odom_imu.setZ(q_.z());

    transform_odom_imu.setRotation(tmp_q_odom_imu);

    br.sendTransform(tf::StampedTransform(transform_odom_imu, ros::Time(lidar_current_time_), "odom", "imu_link"));

    Eigen::Matrix3d tmp_rot_odom_lidar = q_.toRotationMatrix() * R_imu_lidar_;
    Eigen::Quaterniond tmp_quat_odom_lidar(tmp_rot_odom_lidar);

    Eigen::Vector3d tmp_tran_odom_lidar = q_.toRotationMatrix() * t_imu_lidar_ + p_;

    tf::Transform transform_odom_lidar;
    tf::Quaternion tmp_q_odom_lidar;

    transform_odom_lidar.setOrigin(tf::Vector3(tmp_tran_odom_lidar.x(),
                                               tmp_tran_odom_lidar.y(),
                                               tmp_tran_odom_lidar.z()));
    tmp_q_odom_lidar.setW(tmp_quat_odom_lidar.w());
    tmp_q_odom_lidar.setX(tmp_quat_odom_lidar.x());
    tmp_q_odom_lidar.setY(tmp_quat_odom_lidar.y());
    tmp_q_odom_lidar.setZ(tmp_quat_odom_lidar.z());

    transform_odom_imu.setRotation(tmp_q_odom_lidar);

    br.sendTransform(tf::StampedTransform(transform_odom_imu, ros::Time(lidar_current_time_), "odom", "lidar_link"));


}

void IESKF::publish_pcl()
{
    sensor_msgs::PointCloud2 tmp_cloud;
    pcl::toROSMsg(*local_map_, tmp_cloud);
    tmp_cloud.header.stamp = ros::Time(lidar_current_time_);
    tmp_cloud.header.frame_id = "world";
    pub_local_map_.publish(tmp_cloud);

    sensor_msgs::PointCloud2 tmp_source_cloud;
    pcl::toROSMsg(*current_source_point_, tmp_source_cloud);
    tmp_source_cloud.header.stamp = ros::Time(lidar_current_time_);
    tmp_source_cloud.header.frame_id = "lidar_link";
    pub_source_point_.publish(tmp_source_cloud);
}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "ieskf_odometry");

    IESKF ieskf_odom;

    std::ofstream lidar_path_file("/home/d/ros_ws/livio_ws/results/ieskf_ndt_pose.txt", std::ios::out);
    std::ofstream ieskf_ts_file("/home/d/ros_ws/livio_ws/results/time_consumption/ieskf_ndt_ts.txt", std::ios::out);


    ROS_INFO("\033[1;32m----> IESKF odometry Started.\033[0m");

    //对于一些只订阅一个话题的简单节点来说，我们使用ros::spin()进入接收循环，
    //每当有订阅的话题发布时，进入回调函数接收和处理消息数据。
    //但是更多的时候，一个节点往往要接收和处理不同来源的数据，并且这些数据的产生频率也各不相同，
    //当我们在一个回调函数里耗费太多时间时，会导致其他回调函数被阻塞，导致数据丢失。
    //这种场合需要给一个节点开辟多个线程，保证数据流的畅通。

    ros::MultiThreadedSpinner spinner(3);
    spinner.spin();

    return 0;
}