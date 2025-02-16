#include <map>
#include <deque>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PointStamped.h>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/uniform_sampling.h>
#include <tf/LinearMath/Quaternion.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
 
#include "ndt_direct.hpp"

using namespace std;

class DIRECT_NDT_TEST
{
public:

    DIRECT_NDT_TEST();

    void read_param();

    void pclCallBack(const sensor_msgs::PointCloud2::ConstPtr& msg);

    void publish_path();

    void publish_pcl();

    bool isKeyframe(const Eigen::Affine3d& current_pose);

    Eigen::Affine3d alignWithLocalMap(pcl::PointCloud<pcl::PointXYZI>::Ptr curr_scan);

    TraNDT3D ndt_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr undistort_point_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr current_source_point_;

    ros::Subscriber sub_cloud_;
    ros::Publisher pub_path_;
    ros::Publisher pub_local_map_;
    ros::Publisher pub_source_point_;


    nav_msgs::Path ndt_path_;

    Eigen::Matrix3d R_;
    Eigen::Vector3d p_;
    Eigen::Quaterniond q_;

    double curr_time_;

    Eigen::Affine3d last_kf_pose_;

    std::vector<Eigen::Affine3d> estimated_poses_;  // 所有估计出来的pose，用于记录轨迹和预测下一个帧

    double keyframe_pos_thres_;
    double keyframe_ang_thres_;
    double voxel_left_size_;

    std::deque<pcl::PointCloud<pcl::PointXYZI>::Ptr> scans_in_local_map_;

    pcl::PointCloud<pcl::PointXYZI>::Ptr local_map_;

    ros::NodeHandle nh_;

    bool first_align_;

    



};

DIRECT_NDT_TEST::DIRECT_NDT_TEST()
{
    p_ = Eigen::Vector3d::Zero();
    q_ = Eigen::Quaterniond::Identity();

    last_kf_pose_ = Eigen::Affine3d::Identity();
    
    read_param();

    undistort_point_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    current_source_point_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    local_map_.reset(new pcl::PointCloud<pcl::PointXYZI>());

    curr_time_ = 0;

    first_align_ = true;

    sub_cloud_ = nh_.subscribe<sensor_msgs::PointCloud2>("/lidar/cloud_deskewed", 100, &DIRECT_NDT_TEST::pclCallBack, this, ros::TransportHints().tcpNoDelay());
    pub_path_ = nh_.advertise<nav_msgs::Path>("/ndt/path", 1);
    pub_local_map_ = nh_.advertise<sensor_msgs::PointCloud2>("/ndt/point_cloud", 1);
    pub_source_point_ = nh_.advertise<sensor_msgs::PointCloud2>("/ndt/source_point", 1);

}

void DIRECT_NDT_TEST::read_param()
{
    nh_.param<double>("/keyframe_pos_thres", keyframe_pos_thres_, 1.0);
    nh_.param<double>("/keyframe_ang_thres", keyframe_ang_thres_, 0.2);
    nh_.param<double>("/voxel_left_size", voxel_left_size_, 0.5);
    ROS_INFO("keyframe_pos_thres: %10.6f", keyframe_pos_thres_);
    ROS_INFO("keyframe_ang_thres: %10.6f", keyframe_ang_thres_);
    ROS_INFO("voxel_left_size_: %10.6f", voxel_left_size_);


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

void DIRECT_NDT_TEST::pclCallBack(const sensor_msgs::PointCloud2::ConstPtr& pcl_msg)
{
    curr_time_ = pcl_msg->header.stamp.toSec();
    pcl::fromROSMsg(*pcl_msg, *undistort_point_cloud_);

    // pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZI>);

    // for(int i = 0; i < undistort_point_cloud_->size(); i++)
    // {
    //     const auto& pt = undistort_point_cloud_->points[i];
    //     if(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
    //     {
    //         cloud_filtered->points.push_back(pt);
    //     }
    // }

    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setLeafSize(voxel_left_size_, voxel_left_size_, voxel_left_size_);
    voxel.setInputCloud(undistort_point_cloud_);

    pcl::PointCloud<pcl::PointXYZI>::Ptr current_point_filter(new pcl::PointCloud<pcl::PointXYZI>());
    voxel.filter(*current_point_filter);

    // pcl::UniformSampling<pcl::PointXYZI> uniform_sampling;
    // uniform_sampling.setInputCloud(undistort_point_cloud_);
    // uniform_sampling.setRadiusSearch(voxel_left_size_);
    // uniform_sampling.filter(*current_point_filter);

    cout << "[cal] trans: " << p_.transpose() << endl;

    /// the first scan
    if (first_align_) 
    {
        first_align_ = false;
        cout << "11111111111111" << endl;
        local_map_.reset(new pcl::PointCloud<pcl::PointXYZI>());
        scans_in_local_map_.emplace_back(current_point_filter);
        *local_map_ += *current_point_filter;
        ndt_.setTarget(local_map_);
        return;
    }

    *current_source_point_ = *current_point_filter;

    Eigen::Affine3d kf_pose = alignWithLocalMap(current_point_filter);

    q_ = Eigen::Quaterniond(kf_pose.linear());
    p_ = kf_pose.translation();

    pcl::PointCloud<pcl::PointXYZI>::Ptr scan_world(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::transformPointCloud(*current_point_filter, *scan_world, kf_pose);

    if (isKeyframe(kf_pose)) 
    {
        last_kf_pose_ = kf_pose;

        scans_in_local_map_.emplace_back(scan_world);
        if(scans_in_local_map_.size() > 30)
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

    publish_path();
    publish_pcl();
    
    return;
}

bool DIRECT_NDT_TEST::isKeyframe(const Eigen::Affine3d& current_pose) 
{
    bool result = false;

    Eigen::Affine3d delta_pose = last_kf_pose_.inverse() * current_pose;

    double x, y, z, roll, pitch, yaw;
    pcl::getTranslationAndEulerAngles(delta_pose, x, y, z, roll, pitch, yaw);

    roll *= 180.0 / M_PI;
    pitch *= 180.0 / M_PI;
    yaw *= 180.0 / M_PI; 

    cout << "roll: " << roll << ", pitch: " << pitch << ", yaw: " << yaw << endl;

    if(sqrt(x*x+y*y+z*z)>keyframe_pos_thres_ || fabs(roll) > keyframe_ang_thres_ 
            || fabs(pitch) > keyframe_ang_thres_ || fabs(yaw) > keyframe_ang_thres_)
    {
        result = true;
    }

    return result;
}

Eigen::Affine3d DIRECT_NDT_TEST::alignWithLocalMap(pcl::PointCloud<pcl::PointXYZI>::Ptr curr_scan) 
{
    ndt_.setSource(curr_scan);

    Eigen::Affine3d curr_guess;
    Eigen::Quaterniond guess_q;
    guess_q.setIdentity();
    Eigen::Vector3d guess_t;
    guess_t.setZero();
    bool align_success = true;
    if (estimated_poses_.size() < 2) 
    {
        align_success = ndt_.alignNdt(guess_q, guess_t);
    } 
    else 
    {
        // 从最近两个pose来推断
        Eigen::Affine3d T1 = estimated_poses_[estimated_poses_.size() - 1];
        Eigen::Affine3d T2 = estimated_poses_[estimated_poses_.size() - 2];
        curr_guess = T1 * (T2.inverse() * T1);

        guess_q = Eigen::Quaterniond(curr_guess.linear());
        guess_t = curr_guess.translation();

        align_success = ndt_.alignNdt(guess_q, guess_t);
    }

    cout << "trans: " << guess_t.transpose() << endl;

    curr_guess.linear() = guess_q.toRotationMatrix();
    curr_guess.translation() = guess_t;

    estimated_poses_.emplace_back(curr_guess);
    return curr_guess;
}

void DIRECT_NDT_TEST::publish_path()
{
    geometry_msgs::PoseStamped pose_stamped;
    pose_stamped.header.stamp = ros::Time(curr_time_);
    pose_stamped.header.frame_id = "odom";
    pose_stamped.pose.position.x = p_.x();
    pose_stamped.pose.position.y = p_.y();
    pose_stamped.pose.position.z = p_.z();
    // Eigen::Quaterniond tmp_q(R_);
    // pose_stamped.pose.orientation.x = tmp_q.x();
    // pose_stamped.pose.orientation.y = tmp_q.y();
    // pose_stamped.pose.orientation.z = tmp_q.z();
    // pose_stamped.pose.orientation.w = tmp_q.w();
    pose_stamped.pose.orientation.x = q_.x();
    pose_stamped.pose.orientation.y = q_.y();
    pose_stamped.pose.orientation.z = q_.z();
    pose_stamped.pose.orientation.w = q_.w();

    cout << "[pub] trans: " << p_.transpose() << endl;

    std::ofstream pose1("/home/bigo/data/m2dgr/ndt_direct_result/pose1.txt", std::ios::app);
    pose1.setf(std::ios::fixed, std::ios::floatfield);
    pose1.precision(9);
    // if(flag_tum=1){
    static double timeStart = curr_time_;
    // flag_tum=0;
    // }
    auto T1 =ros::Time().fromSec(timeStart) ;
    // tf::Quaternion quat;
    // tf::createQuaternionMsgFromRollPitchYaw(double r, double p, double y);//返回四元数
    pose1<< curr_time_ << " "
        << p_.x() << " "
        << p_.y() << " "
        << p_.z() << " "
        << q_.x() << " "
        << q_.y() << " "
        << q_.z() << " "
        << q_.w() << std::endl;
    pose1.close();

    // cout << "p_: " << p_.transpose() << endl;
    
    ndt_path_.header.stamp = ros::Time(curr_time_);
    ndt_path_.header.frame_id = "odom";
    ndt_path_.poses.push_back(pose_stamped);
    pub_path_.publish(ndt_path_);

    static tf::TransformBroadcaster br;

    tf::Transform transform;
    tf::Quaternion tmp_q;

    transform.setOrigin(tf::Vector3(p_.x(),
                                    p_.y(),
                                    p_.z()));
    tmp_q.setW(q_.w());
    tmp_q.setX(q_.x());
    tmp_q.setY(q_.y());
    tmp_q.setZ(q_.z());

    transform.setRotation(tmp_q);

    br.sendTransform(tf::StampedTransform(transform, ros::Time(curr_time_), "odom", "lidar_link"));


}

void DIRECT_NDT_TEST::publish_pcl()
{
    sensor_msgs::PointCloud2 tmp_cloud;
    pcl::toROSMsg(*local_map_, tmp_cloud);
    tmp_cloud.header.stamp = ros::Time(curr_time_);
    tmp_cloud.header.frame_id = "odom";
    pub_local_map_.publish(tmp_cloud);

    sensor_msgs::PointCloud2 tmp_source_cloud;
    pcl::toROSMsg(*current_source_point_, tmp_source_cloud);
    tmp_source_cloud.header.stamp = ros::Time(curr_time_);
    tmp_source_cloud.header.frame_id = "lidar_link";
    pub_source_point_.publish(tmp_source_cloud);
}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "ndt_test");

    DIRECT_NDT_TEST ndt_odom;

    ROS_INFO("\033[1;32m----> NDT odometry Started.\033[0m");

    //对于一些只订阅一个话题的简单节点来说，我们使用ros::spin()进入接收循环，
    //每当有订阅的话题发布时，进入回调函数接收和处理消息数据。
    //但是更多的时候，一个节点往往要接收和处理不同来源的数据，并且这些数据的产生频率也各不相同，
    //当我们在一个回调函数里耗费太多时间时，会导致其他回调函数被阻塞，导致数据丢失。
    //这种场合需要给一个节点开辟多个线程，保证数据流的畅通。

    ros::MultiThreadedSpinner spinner(3);
    spinner.spin();

    return 0;
}
