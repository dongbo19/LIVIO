#pragma once

#include <ros/assert.h>
#include <ceres/ceres.h>
#include <Eigen/Dense>
#include "../utility/utility.h"
#include "../utility/tic_toc.h"
#include "../parameters.h"

/* 
**  parameters[0]: position and orientation at time k
**  parameters[1]: position and orientation at time k + 1
 */
class OdomFactor : public ceres::SizedCostFunction<6, 7, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    OdomFactor() = delete;
    OdomFactor(const Eigen::Vector3d &_pos, const Eigen::Quaterniond &_quat, 
               const Eigen::Matrix<double, 6, 6> &_info, const double _ratio);
    virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const;
    void check(double **parameters);

    private:
        Eigen::Vector3d meas_pos;
        Eigen::Quaterniond meas_quat;
        Eigen::Matrix<double, 6, 6> meas_info;
        const double ratio;
};
