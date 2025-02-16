#pragma once

#include <iostream>
#include <vector>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

#include "utility.hpp"

using namespace std;
using namespace Eigen;

namespace SENSOR_TYPE
{
struct IMU {
    IMU() = default;
    IMU(double t, const Vector3d& gyro, const Vector3d& acce) : timestamp_(t), gyro_(gyro), acce_(acce) {}

    double timestamp_ = 0.0;
    Vector3d gyro_ = Vector3d::Zero();
    Vector3d acce_ = Vector3d::Zero();
};
}