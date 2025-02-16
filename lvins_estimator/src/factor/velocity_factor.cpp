#include "velocity_factor.h"

Eigen::Matrix2d VelocityFactor::sqrt_info;

VelocityFactor::VelocityFactor(const Eigen::Vector3d &_normalize_points, const Eigen::Vector2d &_vel, const Eigen::Vector3d &_imu_angular)
    : normalize_points(_normalize_points), optical_vel(_vel), imu_angular(_imu_angular)
{

}

bool VelocityFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
{
    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Vi(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Vector3d Bai(parameters[1][3], parameters[1][4], parameters[1][5]);
    Eigen::Vector3d Bgi(parameters[1][6], parameters[1][7], parameters[1][8]);

    Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
    Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

    double inv_dep_i = parameters[3][0];

    const Eigen::Vector3d camera_velocity = Vi + Utility::skewSymmetric(Qi.toRotationMatrix() * imu_angular) * tic;

    const Eigen::Vector3d pts_cam = (1.0 / inv_dep_i) * normalize_points;

    Eigen::Vector3d pts_velocity_in_cam = - Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * pts_cam 
                                    - qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * camera_velocity;
    
    Eigen::Matrix<double, 2, 3> trans_mat;
    trans_mat << inv_dep_i, 0, -pts_cam.x() * inv_dep_i * inv_dep_i,
                 0, inv_dep_i, -pts_cam.y() * inv_dep_i * inv_dep_i;
    
    Eigen::Matrix<double, 2, 3> trans_mat_1;
    trans_mat_1 << -1, 0, pts_cam.x() * inv_dep_i,
                   0, -1, pts_cam.y() * inv_dep_i;

    Eigen::Vector2d com_vel = trans_mat * pts_velocity_in_cam;

    Eigen::Map<Eigen::Vector2d> residual(residuals);

    residual = com_vel - optical_vel;

    residual = sqrt_info * residual;

    if(jacobians)
    {
        // J_Pi
        if(jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> J_Pi(jacobians[0]);
            J_Pi.setZero();
            Eigen::Matrix3d v_to_rot = - qic.toRotationMatrix().transpose() * Utility::skewSymmetric(Qi.toRotationMatrix().transpose() * Vi)
                                     - qic.toRotationMatrix().transpose() * Utility::skewSymmetric(imu_angular) * Utility::skewSymmetric(Qi.toRotationMatrix().transpose() * tic);
            
            Eigen::Matrix<double, 2, 3> nv_to_rot = trans_mat * v_to_rot;

            J_Pi.block<2, 3>(0, 3) = nv_to_rot;

            J_Pi = sqrt_info * J_Pi;
        }

        if(jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 2, 9, Eigen::RowMajor>> J_Vi(jacobians[1]);
            J_Vi.setZero();
            Eigen::Matrix3d v_to_vel = -qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose();

            Eigen::Matrix<double, 2, 3> nv_to_vel = trans_mat * v_to_vel;

            J_Vi.block<2, 3>(0, 0) = nv_to_vel;

            J_Vi = sqrt_info * J_Vi;
        }

        if(jacobians[2])
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> J_Ex(jacobians[2]);
            J_Ex.setZero();
            Eigen::Matrix3d v_to_extra = -qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * Utility::skewSymmetric(Qi.toRotationMatrix() * imu_angular);

            Eigen::Matrix<double, 2, 3> nv_to_extra = trans_mat * v_to_extra;

            J_Ex.block<2, 3>(0, 0) = nv_to_extra;

            Eigen::Matrix3d v_to_exrot = -(Utility::skewSymmetric(Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * pts_cam) 
                    - Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * Utility::skewSymmetric(pts_cam)
                    + Utility::skewSymmetric(qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * (Vi + Utility::skewSymmetric(Qi.toRotationMatrix()*imu_angular) * tic)));


            Eigen::Matrix<double, 2, 3> nv_to_exrot = trans_mat * v_to_exrot;
            J_Ex.block<2, 3>(0, 3) = nv_to_exrot;

            J_Ex = sqrt_info * J_Ex;
        }

        if(jacobians[3])
        {
            Eigen::Map<Eigen::Vector2d> J_inv(jacobians[3]);

            Eigen::Matrix<double, 2, 3> jaco_inver;
            jaco_inver << -1, 0, normalize_points.x(),
                            0, -1, normalize_points.y();
            
            J_inv = jaco_inver * qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * camera_velocity;

            J_inv = sqrt_info * J_inv;

        }
    }

    return true;
}

void VelocityFactor::check(double **parameters)
{
    double *res = new double[2];
    double **jaco = new double *[4];
    jaco[0] = new double[2 * 7];
    jaco[1] = new double[2 * 9];
    jaco[2] = new double[2 * 7];
    jaco[3] = new double[2 * 1];

    Evaluate(parameters, res, jaco);
    puts("check begins");

    puts("my");

    std::cout << Eigen::Map<Eigen::Vector2d>(res).transpose() << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>>(jaco[0]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 9, Eigen::RowMajor>>(jaco[1]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>>(jaco[2]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Vector2d>(jaco[3]) << std::endl
              << std::endl;

    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Vi(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Vector3d Bai(parameters[1][3], parameters[1][4], parameters[1][5]);
    Eigen::Vector3d Bgi(parameters[1][6], parameters[1][7], parameters[1][8]);

    Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
    Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

    double inv_dep_i = parameters[3][0];

    Eigen::Vector3d camera_velocity = Vi + Utility::skewSymmetric(Qi.toRotationMatrix() * imu_angular) * tic;

    Eigen::Vector3d pts_cam = (1.0 / inv_dep_i) * normalize_points;

    Eigen::Vector3d pts_velocity_in_cam = - Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * pts_cam 
                                    - qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * camera_velocity;
    
    Eigen::Matrix<double, 2, 3> trans_mat;
    trans_mat << inv_dep_i, 0, -pts_cam.x() * inv_dep_i * inv_dep_i,
                 0, inv_dep_i, -pts_cam.y() * inv_dep_i * inv_dep_i;

    Eigen::Matrix<double, 2, 3> trans_mat_1;
    trans_mat_1 << 1, 0, pts_cam.x() * inv_dep_i,
                   0, 1, pts_cam.y() * inv_dep_i;

    // Eigen::Vector2d com_vel = trans_mat_1 * Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * normalize_points - trans_mat * qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * camera_velocity;

    Eigen::Vector2d com_vel = trans_mat * pts_velocity_in_cam;

    Eigen::Vector2d residual;

    residual = com_vel - optical_vel;

    residual = sqrt_info * residual;

    puts("num");
    std::cout << residual.transpose() << std::endl;

    const double eps = 1e-6;
    Eigen::Matrix<double, 2, 22> num_jacobian;
    for (int k = 0; k < 22; k++)
    {
        Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
        Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

        Eigen::Vector3d Vi(parameters[1][0], parameters[1][1], parameters[1][2]);
        Eigen::Vector3d Bai(parameters[1][3], parameters[1][4], parameters[1][5]);
        Eigen::Vector3d Bgi(parameters[1][6], parameters[1][7], parameters[1][8]);

        Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
        Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

        double inv_dep_i = parameters[3][0];

        int a = k / 3, b = k % 3;
        Eigen::Vector3d delta = Eigen::Vector3d(b == 0, b == 1, b == 2) * eps;

        if (a == 0)
            Pi += delta;
        else if (a == 1)
            Qi = Qi * Utility::deltaQ(delta);
        else if (a == 2)
            Vi += delta;
        else if (a == 3)
            Bai += delta;        
        else if (a == 4)
            Bgi += delta;
        else if (a == 5)
            tic += delta;
        else if (a == 6)
            qic = qic * Utility::deltaQ(delta);
        else if (a == 7)
            inv_dep_i += delta.x();

        Eigen::Vector3d camera_velocity = Vi + Utility::skewSymmetric(Qi.toRotationMatrix() * imu_angular) * tic;

        Eigen::Vector3d pts_cam = (1.0 / inv_dep_i) * normalize_points;

        Eigen::Vector3d pts_velocity_in_cam = - Utility::skewSymmetric(qic.toRotationMatrix().transpose() * imu_angular) * pts_cam 
                                        - qic.toRotationMatrix().transpose() * Qi.toRotationMatrix().transpose() * camera_velocity;
        
        Eigen::Matrix<double, 2, 3> trans_mat;
        trans_mat << inv_dep_i, 0, -pts_cam.x() * inv_dep_i * inv_dep_i,
                     0, inv_dep_i, -pts_cam.y() * inv_dep_i * inv_dep_i;
        
        Eigen::Vector2d com_vel = trans_mat * pts_velocity_in_cam;

        Eigen::Vector2d tmp_residual;

        tmp_residual = com_vel - optical_vel;

        tmp_residual = sqrt_info * tmp_residual;

        std::cout << "tmp residual: " << tmp_residual.transpose() << std::endl;

        num_jacobian.col(k) = (tmp_residual - residual) / eps;
    }
    std::cout << "num jacobian: " << num_jacobian << std::endl;
}