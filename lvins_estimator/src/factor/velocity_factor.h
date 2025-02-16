#pragma once

#include <ros/assert.h>
#include <ceres/ceres.h>
#include <Eigen/Dense>
#include "../utility/utility.h"
#include "../utility/tic_toc.h"
#include "../parameters.h"
#include <unsupported/Eigen/MatrixFunctions>


/* 
**  parameters[0]: position and orientation at time k
**  parameters[1]: velocity and bias at time k
**  parameters[2]: extrinsic parameter of camera to imu
**  parameters[3]: inverse depth
** 
 */
class VelocityFactor : public ceres::SizedCostFunction<2, 7, 9, 7, 1>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    VelocityFactor() = delete;
    VelocityFactor(const Eigen::Vector3d &_normalize_points, const Eigen::Vector2d &_vel, const Eigen::Vector3d &_imu_angular);
    virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const;
    void check(double **parameters);

    const Eigen::Vector3d normalize_points;
    const Eigen::Vector2d optical_vel;
    const Eigen::Vector3d imu_angular;
    static Eigen::Matrix2d sqrt_info;
};
