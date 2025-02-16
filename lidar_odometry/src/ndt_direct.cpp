#include "ndt_direct.hpp"

void TraNDT3D::initNDT(const TraNDT3D::Options& option)
{
    ndt_options_ = option;
    target_point_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    source_point_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());

    target_center_.setZero();
    source_center_.setZero();

    gt_set_ = false;

    generateNearByGrids();

    ROS_INFO("[................INIT NDT................]");
    ROS_INFO("max_iter: %d", ndt_options_.max_iteration_);
    ROS_INFO("voxel_size: %10.6f", ndt_options_.voxel_size_);
    ROS_INFO("min_effective_pts: %d", ndt_options_.min_effective_pts_);
    ROS_INFO("min_pts_in_voxel: %d", ndt_options_.min_pts_in_voxel_);
    ROS_INFO("max_pts_in_voxel: %d", ndt_options_.max_pts_in_voxel_);
    ROS_INFO("eps: %10.6f", ndt_options_.eps_);
    ROS_INFO("res_outlier_th: %10.6f", ndt_options_.res_outlier_th_);
    ROS_INFO("capacity: %d", ndt_options_.capacity_);
    ROS_INFO("info_ratio: %f", ndt_options_.info_ratio_);
    ROS_INFO("nearby_type_: %d", ndt_options_.nearby_type_);
}


void TraNDT3D::setPose(const Eigen::Quaterniond& gt_q, const Eigen::Vector3d& gt_t)
{
    gt_q_ = gt_q;
    gt_t_ = gt_t;
}

void TraNDT3D::setTarget(pcl::PointCloud<pcl::PointXYZI>::Ptr target)
{
    target_point_cloud_ = target;
    buildVoxels();
    target_center_ = std::accumulate(target_point_cloud_->points.begin(), target_point_cloud_->points.end(), Eigen::Vector3d::Zero().eval(), 
    [](const Eigen::Vector3d& c, const pcl::PointXYZI& pt) -> Eigen::Vector3d {return c + Utility::toVector3d(pt);})/target_point_cloud_->size();
}

void TraNDT3D::setSource(pcl::PointCloud<pcl::PointXYZI>::Ptr source)
{
    source_point_cloud_ = source;
    source_center_ = std::accumulate(source_point_cloud_->points.begin(), source_point_cloud_->points.end(), Eigen::Vector3d::Zero().eval(), 
    [](const Eigen::Vector3d& c, const pcl::PointXYZI& pt) -> Eigen::Vector3d {return c + Utility::toVector3d(pt);})/source_point_cloud_->size();
}

void TraNDT3D::generateNearByGrids()
{
    if (ndt_options_.nearby_type_ == TraNDT3D::NearbyType::CENTER) 
    {
        nearby_grids_.emplace_back(Eigen::Matrix<int,3,1>::Zero());
    } 
    else if (ndt_options_.nearby_type_ == TraNDT3D::NearbyType::NEARBY6) 
    {
        nearby_grids_ = {Eigen::Vector3i(0, 0, 0),  Eigen::Vector3i(-1, 0, 0), Eigen::Vector3i(1, 0, 0), Eigen::Vector3i(0, 1, 0),
                         Eigen::Vector3i(0, -1, 0), Eigen::Vector3i(0, 0, -1), Eigen::Vector3i(0, 0, 1)};
    }
}

void TraNDT3D::buildVoxels() 
{
    assert(target_point_cloud_ != nullptr);
    assert(target_point_cloud_->empty() == false);
    grids_.clear();

    /// 分配体素
    // cout << "target size: " << target_point_cloud_->size() << endl;
    std::vector<size_t> index(target_point_cloud_->size());
    std::for_each(index.begin(), index.end(), [idx = 0](size_t& i) mutable { i = idx++; });

    std::for_each(index.begin(), index.end(), [this](const size_t& idx) 
    {
        Eigen::Vector3d pt = Utility::toVector3d(target_point_cloud_->points[idx]) / ndt_options_.voxel_size_;
        auto key = Utility::castToInt(pt);
        if (grids_.find(key) == grids_.end()) 
        {
            grids_.insert({key, {idx}});
        } 
        else 
        {
            grids_[key].idx_.emplace_back(idx);
        }
    });

    /// 计算每个体素中的均值和协方差
    std::for_each(std::execution::par_unseq, grids_.begin(), grids_.end(), [this](auto& v) 
    {
        // cout << "grid i size: " << v.second.idx_.size() << endl;
        if (v.second.idx_.size() > ndt_options_.min_pts_in_voxel_) 
        {
            // 要求至少有３个点
            computeMeanAndCov(v.second.idx_, v.second.mu_, v.second.sigma_,
                                    [this](const size_t& idx) { return Utility::toVector3d(target_point_cloud_->points[idx]); });
            // SVD 检查最大与最小奇异值，限制最小奇异值

            Eigen::JacobiSVD svd(v.second.sigma_, Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Vector3d lambda = svd.singularValues();
            if (lambda[1] < lambda[0] * 1e-3) {
                lambda[1] = lambda[0] * 1e-3;
            }

            if (lambda[2] < lambda[0] * 1e-3) {
                lambda[2] = lambda[0] * 1e-3;
            }

            Eigen::Matrix3d inv_lambda = Eigen::Vector3d(1.0 / lambda[0], 1.0 / lambda[1], 1.0 / lambda[2]).asDiagonal();

            // v.second.info_ = (v.second.sigma_ + Mat3d::Identity() * 1e-3).inverse();  // 避免出nan
            v.second.info_ = svd.matrixV() * inv_lambda * svd.matrixU().transpose();
        }
    });

    /// 删除点数不够的
    for (auto iter = grids_.begin(); iter != grids_.end();) 
    {
        if (iter->second.idx_.size() > ndt_options_.min_pts_in_voxel_) 
        {
            iter++;
        } 
        else 
        {
            iter = grids_.erase(iter);
        }
    }

}

bool TraNDT3D::alignNdt(Eigen::Quaterniond& init_q, Eigen::Vector3d& init_t)
{
    ROS_INFO("aligning with ndt");
    assert(grids_.empty() == false);

    Eigen::Quaterniond curr_q = init_q;
    Eigen::Vector3d curr_t = init_t;

    // 对点的索引，预先生成
    int num_residual_per_point = 1;
    if (ndt_options_.nearby_type_ == TraNDT3D::NearbyType::NEARBY6) {
        num_residual_per_point = 7;
    }

    std::vector<int> index(source_point_cloud_->points.size());
    for (int i = 0; i < index.size(); ++i) 
    {
        index[i] = i;
    }

    // 我们来写一些并发代码
    int total_size = index.size() * num_residual_per_point;

    for (int iter = 0; iter < ndt_options_.max_iteration_; ++iter) {
        std::vector<bool> effect_pts(total_size, false);
        std::vector<Eigen::Matrix<double, 3, 6>> jacobians(total_size);
        std::vector<Eigen::Vector3d> errors(total_size);
        std::vector<Eigen::Matrix3d> infos(total_size);

        // gauss-newton 迭代
        // 最近邻，可以并发
        std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](int idx) 
        {
            Eigen::Vector3d lidar_point = Utility::toVector3d(source_point_cloud_->points[idx]);
            Eigen::Vector3d world_point = curr_q.toRotationMatrix() * lidar_point + curr_t;  // 转换之后的q

            // 计算qs所在的栅格以及它的最近邻栅格
            Eigen::Vector3i key = Utility::castToInt(Eigen::Vector3d(world_point / ndt_options_.voxel_size_));

            for (int i = 0; i < nearby_grids_.size(); ++i) 
            {
                Eigen::Vector3i key_off = key + nearby_grids_[i];
                auto it = grids_.find(key_off);
                int real_idx = idx * num_residual_per_point + i;
                if (it != grids_.end()) 
                {
                    VoxelData& curr_voxel = it->second;  // voxel
                    Eigen::Vector3d curr_error = world_point - curr_voxel.mu_;

                    // check chi2 th
                    double res = curr_error.transpose() * curr_voxel.info_ * curr_error;
                    if (std::isnan(res) || res > ndt_options_.res_outlier_th_) 
                    {
                        effect_pts[real_idx] = false;
                        continue;
                    }

                    // build residual
                    Eigen::Matrix<double, 3, 6> J;
                    J.block<3, 3>(0, 0) = -curr_q.toRotationMatrix() * Utility::skewSymmetric(lidar_point);
                    J.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

                    jacobians[real_idx] = J;
                    errors[real_idx] = curr_error;
                    infos[real_idx] = curr_voxel.info_;
                    effect_pts[real_idx] = true;
                } 
                else 
                {
                    effect_pts[real_idx] = false;
                }
            }
        });

        // 累加Hessian和error,计算dx
        // 原则上可以用reduce并发，写起来比较麻烦，这里写成accumulate
        double total_res = 0;
        int effective_num = 0;

        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> err = Eigen::Matrix<double, 6, 1>::Zero();

        for (int idx = 0; idx < effect_pts.size(); ++idx) 
        {
            if (!effect_pts[idx]) 
            {
                continue;
            }

            total_res += errors[idx].transpose() * infos[idx] * errors[idx];
            // chi2.emplace_back(errors[idx].transpose() * infos[idx] * errors[idx]);
            effective_num++;

            H += jacobians[idx].transpose() * infos[idx] * jacobians[idx];
            err += -jacobians[idx].transpose() * infos[idx] * errors[idx];
        }

        if (effective_num < ndt_options_.min_effective_pts_)
        {
            ROS_INFO("effective num too small: %d", effective_num);
            return false;
        }

        // cout << "effective num: " << effective_num << endl;

        // Eigen::Matrix<double, 6, 1> dx = H.inverse() * err;
        Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(err);

        Eigen::Quaterniond pert_q = Eigen::Quaterniond(1, dx(0, 0) / 2, dx(1, 0) / 2, dx(2, 0) / 2);

        Eigen::Quaterniond upd_q = curr_q * pert_q;
        upd_q.normalize();
        curr_q = upd_q;
        Eigen::Vector3d upd_t = curr_t + dx.tail<3>();
        curr_t = upd_t;

        // 更新
        // LOG(INFO) << "iter " << iter << " total res: " << total_res << ", eff: " << effective_num
        //           << ", mean res: " << total_res / effective_num << ", dxn: " << dx.norm()
        //           << ", dx: " << dx.transpose();

        // std::sort(chi2.begin(), chi2.end());
        // LOG(INFO) << "chi2 med: " << chi2[chi2.size() / 2] << ", .7: " << chi2[chi2.size() * 0.7]
        //           << ", .9: " << chi2[chi2.size() * 0.9] << ", max: " << chi2.back();

        if (dx.norm() < ndt_options_.eps_)
        {
            // cout << "converged. iter: " << iter << ", dx = " << dx.transpose();
            break;
        }
    }

    init_q = curr_q;
    init_t = curr_t;
    return true;
}

void TraNDT3D::computeResidualAndJacobians(const Eigen::Quaterniond& init_quat, const Eigen::Vector3d init_trans, 
                                            Eigen::Matrix<double, 15, 15>& HTVH, Eigen::Matrix<double, 15, 1>& HTVr) 
{
    assert(grids_.empty() == false);

    // cout << "[after]q_: " << init_quat.coeffs().transpose() << endl;
    // cout << "[after]p_: " << init_trans.transpose() << endl;
    
    Eigen::Quaterniond update_q = init_quat;
    Eigen::Vector3d update_t = init_trans;

    // 大部分流程和前面的Align是一样的，只是会把z, H, R三者抛出去而非自己处理
    int num_residual_per_point = 1;
    if (ndt_options_.nearby_type_ == TraNDT3D::NearbyType::NEARBY6) {
        num_residual_per_point = 7;
    }

    std::vector<int> index(source_point_cloud_->points.size());
    for (int i = 0; i < index.size(); ++i) 
    {
        index[i] = i;
    }

    int total_size = index.size() * num_residual_per_point;

    std::vector<bool> effect_pts(total_size, false);
    std::vector<Eigen::Matrix<double, 3, 15>> jacobians(total_size);
    std::vector<Eigen::Vector3d> errors(total_size);
    std::vector<Eigen::Matrix3d> infos(total_size);

    // gauss-newton 迭代
    // 最近邻，可以并发
    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](int idx) 
    {
        Eigen::Vector3d lidar_point = Utility::toVector3d(source_point_cloud_->points[idx]);
        Eigen::Vector3d world_point = update_q.toRotationMatrix() * lidar_point + update_t;  // 转换之后的q

        // 计算qs所在的栅格以及它的最近邻栅格
        Eigen::Vector3i key = Utility::castToInt(Eigen::Vector3d(world_point / ndt_options_.voxel_size_));

        for (int i = 0; i < nearby_grids_.size(); ++i) 
        {
            Eigen::Vector3i real_key = key + nearby_grids_[i];
            auto it = grids_.find(real_key);
            int real_idx = idx * num_residual_per_point + i;
            /// 这里要检查高斯分布是否已经估计
            if (it != grids_.end()) 
            {
                VoxelData& curr_voxel = it->second;  // voxel
                Eigen::Vector3d curr_error = world_point - curr_voxel.mu_;

                // check chi2 th
                double res = curr_error.transpose() * curr_voxel.info_ * curr_error;
                if (std::isnan(res) || res > ndt_options_.res_outlier_th_) 
                {
                    effect_pts[real_idx] = false;
                    continue;
                }

                Eigen::Vector3d Quat_wrt_qw = 2 * (update_q.w() * lidar_point + Utility::skewSymmetric(update_q.vec()) * lidar_point);
                Eigen::Matrix3d Quat_wrt_qvec = 2 * (update_q.vec().transpose() * lidar_point * Eigen::Matrix3d::Identity() + update_q.vec() * lidar_point.transpose() -
                                    lidar_point * update_q.vec().transpose() - update_q.w() * Utility::skewSymmetric(lidar_point));

                Eigen::Matrix<double, 3, 4> Quat_wrt_q;
                Quat_wrt_q.block<3, 1>(0, 0) = Quat_wrt_qw;
                Quat_wrt_q.block<3, 3>(0, 1) = Quat_wrt_qvec;

                // build residual
                Eigen::Matrix<double, 3, 16> curr_J;
                curr_J.setZero();
                curr_J.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();         // 对p
                curr_J.block<3, 4>(0, 3) = Quat_wrt_q;                          // 对R

                Eigen::Matrix<double, 16, 15> J_delta_xk = Eigen::Matrix<double, 16, 15>::Zero();
                J_delta_xk.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
                J_delta_xk.block<9, 9>(7, 6) = Eigen::Matrix<double, 9, 9>::Identity();

                Eigen::Matrix<double, 4, 3> tmp_matrix;
                tmp_matrix << 0, 0, 0,
                            1, 0, 0,
                            0, 1, 0,
                            0, 0, 1;
                J_delta_xk.block<4, 3>(3, 3) = Utility::QLeft(update_q) * 0.5 * tmp_matrix;

                jacobians[real_idx] = curr_J * J_delta_xk;
                errors[real_idx] = curr_error;
                infos[real_idx] = curr_voxel.info_;
                effect_pts[real_idx] = true;
            } 
            else 
            {
                effect_pts[real_idx] = false;
            }
        }
    });

    // 累加Hessian和error,计算dx
    double total_res = 0;
    int effective_num = 0;

    HTVH.setZero();
    HTVr.setZero();

    for (int idx = 0; idx < effect_pts.size(); ++idx) 
    {
        if (!effect_pts[idx]) {
            continue;
        }

        total_res += errors[idx].transpose() * infos[idx] * errors[idx];
        effective_num++;

        HTVH += jacobians[idx].transpose() * infos[idx] * jacobians[idx];
        HTVr += -jacobians[idx].transpose() * infos[idx] * errors[idx];
    }

    // cout << "[after2]HTVr: " << HTVr.transpose() << endl;

    ROS_INFO("effective: %d", effective_num);
}