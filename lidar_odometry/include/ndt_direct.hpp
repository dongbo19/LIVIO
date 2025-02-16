#pragma once

#include <iostream>
#include <string>
#include <mutex>
#include <deque>
#include <vector>
#include <list>
#include <map>
#include <execution>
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
#include <boost/math/distributions/chi_squared.hpp>

#include <unsupported/Eigen/MatrixFunctions>

#include "utility.hpp"

using namespace std;

class TraNDT3D
{
public:
    enum NearbyType
    {
        CENTER,     //只考虑中心
        NEARBY6,    //上下左右前后
    };

    struct Options {
        Options() = default;
        Options(
            int max_iteration,
            double voxel_size,
            int min_effective_pts,
            int min_pts_in_voxel,
            int max_pts_in_voxel,
            double eps,
            double res_outlier_th,
            size_t capacity,
            double info_ratio,
            NearbyType nearby_type = NearbyType::CENTER)
            : max_iteration_(max_iteration),
              voxel_size_(voxel_size),
              min_effective_pts_(min_effective_pts),
              min_pts_in_voxel_(min_pts_in_voxel),
              max_pts_in_voxel_(max_pts_in_voxel),
              eps_(eps),
              res_outlier_th_(res_outlier_th),
              capacity_(capacity),
              info_ratio_(info_ratio),
              nearby_type_(nearby_type) {}
        
        int max_iteration_;        // 最大迭代次数
        double voxel_size_;      // 体素大小
        int min_effective_pts_;   // 最近邻点数阈值
        int min_pts_in_voxel_;     // 每个栅格中最小点数
        int max_pts_in_voxel_;    // 每个栅格中最大点数
        double eps_;            // 收敛判定条件
        double res_outlier_th_;  // 异常值拒绝阈值
        size_t capacity_;     // 缓存的体素数量
        double info_ratio_;

        NearbyType nearby_type_ = NearbyType::CENTER;
    };

    struct VoxelData
    {
        VoxelData()
        {
            mu_.setZero();
            sigma_.setZero();
            info_.setZero();
        }

        VoxelData(size_t id)
        {
            mu_.setZero();
            sigma_.setZero();
            info_.setZero();
            idx_.emplace_back(id);
        }

        std::vector<size_t> idx_;
        Eigen::Vector3d mu_;
        Eigen::Matrix3d sigma_;
        Eigen::Matrix3d info_;
    };

    void initNDT(const TraNDT3D::Options& option);

    void setTarget(pcl::PointCloud<pcl::PointXYZI>::Ptr target);

    void setSource(pcl::PointCloud<pcl::PointXYZI>::Ptr source);

    void setPose(const Eigen::Quaterniond& gt_q, const Eigen::Vector3d& gt_t);

    bool alignNdt(Eigen::Quaterniond& init_q, Eigen::Vector3d& init_t);

    void buildVoxels();

    void generateNearByGrids();

    void computeResidualAndJacobians(const Eigen::Quaterniond& init_quat, const Eigen::Vector3d init_trans, 
                                            Eigen::Matrix<double, 15, 15>& HTVH, Eigen::Matrix<double, 15, 1>& HTVr);

    pcl::PointCloud<pcl::PointXYZI>::Ptr target_point_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr source_point_cloud_;

    Eigen::Vector3d target_center_;
    Eigen::Vector3d source_center_;

    Eigen::Quaterniond gt_q_;
    Eigen::Vector3d gt_t_;

    bool gt_set_;

    Options ndt_options_;

    std::unordered_map<Eigen::Vector3i, VoxelData, hash_vec> grids_;
    std::vector<Eigen::Vector3i> nearby_grids_;

};