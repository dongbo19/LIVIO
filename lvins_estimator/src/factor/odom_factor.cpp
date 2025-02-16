#include "odom_factor.h"

OdomFactor::OdomFactor(const Eigen::Vector3d &_pos, const Eigen::Quaterniond &_quat, 
                       const Eigen::Matrix<double, 6, 6> &_info, const double _ratio)
    : meas_pos(_pos), meas_quat(_quat), meas_info(_info), ratio(_ratio)
{

}

bool OdomFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
{
    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);
    Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

    const Eigen::Vector3d current_pos = (1.0 - ratio) * Pi + ratio * Pj;
    double scale_i, scale_j;
    Eigen::Quaterniond current_quat = Utility::quatSlerp(Qi, Qj, ratio, scale_i, scale_j);

    // std::cout << "Qi: " << Qi.coeffs().transpose() << ", Qi norm: " << Qi.norm() << std::endl;
    // std::cout << "Qj: " << Qj.coeffs().transpose() << ", Qj norm: " << Qj.norm() << std::endl;
    // std::cout << "curr Q: " << current_quat.coeffs().transpose() << ", curr Q norm: " << current_quat.norm() << std::endl;
    // std::cout << "meas Q: " << meas_quat.coeffs().transpose() << ", meas norm: " << meas_quat.norm() << std::endl;

    Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);

    residual.block<3, 1>(0, 0) = current_pos - meas_pos;
    residual.block<3, 1>(3, 0) = 2 * (meas_quat.inverse() * current_quat).vec();

    Eigen::Matrix<double, 6, 6> sqrt_odom_info = Eigen::LLT<Eigen::Matrix<double, 6, 6>>(meas_info).matrixL().transpose();

    residual = sqrt_odom_info * residual;

    if(jacobians)
    {
        // J_Pi
        if(jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J_Pi(jacobians[0]);
            J_Pi.setZero();

            J_Pi.block<3, 3>(0, 0) = (1.0 - ratio) * Eigen::Matrix3d::Identity();
            J_Pi.block<3, 3>(3, 3) = scale_i * Utility::Qleft(meas_quat.inverse() * Qi).bottomRightCorner<3, 3>();

            J_Pi = sqrt_odom_info * J_Pi;

        }

        // J_Pj
        if(jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J_Pj(jacobians[1]);
            J_Pj.setZero();

            J_Pj.block<3, 3>(0, 0) = ratio * Eigen::Matrix3d::Identity();
            J_Pj.block<3, 3>(3, 3) = scale_j * Utility::Qleft(meas_quat.inverse() * Qj).bottomRightCorner<3, 3>();

            J_Pj = sqrt_odom_info * J_Pj;
        }
    }

    return true;
}

void OdomFactor::check(double **parameters)
{
    double *res = new double[6];
    double **jaco = new double *[2];
    jaco[0] = new double[6 * 7];
    jaco[1] = new double[6 * 7];
    Evaluate(parameters, res, jaco);
    puts("check begins");

    puts("my");

    std::cout << Eigen::Map<Eigen::Matrix<double, 6, 1>>(res).transpose() << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>>(jaco[0]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>>(jaco[1]) << std::endl
              << std::endl;

    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

    const Eigen::Vector3d current_pos = (1.0 - ratio) * Pi + ratio * Pj;

    double scale_i, scale_j;
    Eigen::Quaterniond current_quat = Utility::quatSlerp(Qi, Qj, ratio, scale_i, scale_j);

    Eigen::Matrix<double, 6, 1> residual;

    residual.block<3,1>(0,0) = current_pos - meas_pos;
    residual.block<3,1>(3,0) = 2 * (meas_quat.inverse() * current_quat).vec();
    
    Eigen::Matrix<double, 6, 6> sqrt_odom_info = Eigen::LLT<Eigen::Matrix<double, 6, 6>>(meas_info).matrixL().transpose();

    residual = sqrt_odom_info * residual;

    puts("num");
    std::cout << residual.transpose() << std::endl;

    const double eps = 1e-6;
    Eigen::Matrix<double, 6, 12> num_jacobian;
    for (int k = 0; k < 12; k++)
    {
        Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
        Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

        Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
        Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

        int a = k / 3, b = k % 3;
        Eigen::Vector3d delta = Eigen::Vector3d(b == 0, b == 1, b == 2) * eps;

        if (a == 0)
            Pi += delta;
        else if (a == 1)
            Qi = Qi * Utility::deltaQ(delta);
        else if (a == 2)
            Pj += delta;
        else if (a == 3)
            Qj = Qj * Utility::deltaQ(delta);
        
        const Eigen::Vector3d current_pos = (1.0 - ratio) * Pi + ratio * Pj;

        double scale_i, scale_j;
        Eigen::Quaterniond current_quat = Utility::quatSlerp(Qi, Qj, ratio, scale_i, scale_j);

        Eigen::Matrix<double, 6, 1> tmp_residual;

        tmp_residual.block<3,1>(0,0) = current_pos - meas_pos;
        tmp_residual.block<3,1>(3,0) = 2 * (meas_quat.inverse() * current_quat).vec();
        
        Eigen::Matrix<double, 6, 6> sqrt_odom_info = Eigen::LLT<Eigen::Matrix<double, 6, 6>>(meas_info).matrixL().transpose();

        tmp_residual = sqrt_odom_info * tmp_residual;

        num_jacobian.col(k) = (tmp_residual - residual) / eps;
    }
    std::cout << "num jacobian: " << num_jacobian << std::endl;
}