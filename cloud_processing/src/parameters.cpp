#include "parameters.h"

std::string IMU_TOPIC;
std::string POINT_TOPIC;
std::string TIME_FIELD;
Eigen::Matrix3d R_IMU_LIDAR;
Eigen::Vector3d T_IMU_LIDAR;
double MIN_RANGE;
double MAX_RANGE;
std::string SENSOR_TYPE;

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)
{
    T ans;
    if (n.getParam(name, ans))
    {
        ROS_INFO_STREAM("[cloud processing] Loaded " << name << ": " << ans);
    }
    else
    {
        ROS_ERROR_STREAM("[cloud processing] Failed to load " << name);
        n.shutdown();
    }
    return ans;
}

void readParameters(ros::NodeHandle &n)
{
    std::string config_file;
    config_file = readParam<std::string>(n, "config_file");
    std::cout << "config file: " << config_file << std::endl;
    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["imu_topic"] >> IMU_TOPIC;

    std::cout << "imu topic: " << IMU_TOPIC << std::endl;

    fsSettings["point_topic"] >> POINT_TOPIC;

    std::cout << "point topic: " << POINT_TOPIC << std::endl;
    
    fsSettings["sensor_type"] >> SENSOR_TYPE;

    std::cout << "sensor type: " << SENSOR_TYPE << std::endl;

    fsSettings["time_field"] >> TIME_FIELD;

    std::cout << "time field: " << TIME_FIELD << std::endl;

    cv::Mat cv_R, cv_T;
    fsSettings["LidarToIMUExRot"] >> cv_R;
    fsSettings["LidarToIMUExTra"] >> cv_T;

    cv::cv2eigen(cv_R, R_IMU_LIDAR);
    cv::cv2eigen(cv_T, T_IMU_LIDAR);

    MIN_RANGE = fsSettings["min_point_range"];
    MAX_RANGE = fsSettings["max_point_range"];

    std::cout << "min range: " << MIN_RANGE << std::endl;
    std::cout << "max range: " << MAX_RANGE << std::endl;
    
    fsSettings.release();
}