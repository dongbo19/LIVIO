#include "cloud_processing.h"

CloudProcessing::CloudProcessing(ros::NodeHandle& nh) : nh_(nh)
{
    
    allocateMemory();

    laser_cloudIn_->clear();
    extracted_cloud_->clear();
    tmp_ouster_cloudIn_->clear();

    vec_length_ = 500;
    imu_rot_x_.resize(vec_length_, 0.0);
    imu_rot_y_.resize(vec_length_, 0.0);
    imu_rot_z_.resize(vec_length_, 0.0);
    imu_rot_time_.resize(vec_length_, 0.0);

    imu_compensate_flag_ = false;
    curr_imu_pointer_ = 0;
    first_point_flag_ = true;

    deskew_flag_ = 0;

    sub_imu_ = nh_.subscribe<sensor_msgs::Imu>(IMU_TOPIC, 2000, &CloudProcessing::imuCallback, this, ros::TransportHints().tcpNoDelay());
    sub_laser_cloud_ = nh_.subscribe<sensor_msgs::PointCloud2>(POINT_TOPIC, 10, &CloudProcessing::cloudCallback, this, ros::TransportHints().tcpNoDelay());
    pub_extracted_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar/cloud_deskewed", 10);
}

void CloudProcessing::allocateMemory()
{
    laser_cloudIn_.reset(new pcl::PointCloud<PointXYZIRT>());
    extracted_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    tmp_ouster_cloudIn_.reset(new pcl::PointCloud<OusterPointXYZIRT>());
}

void CloudProcessing::resetParameters()
{
    laser_cloudIn_->clear();
    extracted_cloud_->clear();

    curr_imu_pointer_ = 0;
    first_point_flag_ = true;
    imu_compensate_flag_ = false;
    deskew_flag_ = 0;

    for (int i = 0; i < vec_length_; ++i)
    {
        imu_rot_x_[i] = 0;
        imu_rot_y_[i] = 0;
        imu_rot_z_[i] = 0;
        imu_rot_time_[i] = 0;
    }
}

sensor_msgs::Imu CloudProcessing::imuConverter(const sensor_msgs::Imu& imu_in)
{
    sensor_msgs::Imu imu_out = imu_in;
    // rotate acceleration
    Eigen::Vector3d acc(imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);

    acc = R_IMU_LIDAR.transpose() * acc;

    imu_out.linear_acceleration.x = acc.x();
    imu_out.linear_acceleration.y = acc.y();
    imu_out.linear_acceleration.z = acc.z();
    // rotate gyroscope
    Eigen::Vector3d gyr(imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);

    gyr = R_IMU_LIDAR.transpose() * gyr;
    
    imu_out.angular_velocity.x = gyr.x();
    imu_out.angular_velocity.y = gyr.y();
    imu_out.angular_velocity.z = gyr.z();

    return imu_out;
}

void CloudProcessing::imuCallback(const sensor_msgs::Imu::ConstPtr &imu_msg)
{
    sensor_msgs::Imu curr_imu = imuConverter(*imu_msg);
    std::lock_guard<std::mutex> lock1(imu_mutex_);
    imu_queue_.push_back(curr_imu);
}

bool CloudProcessing::pointCloudFilter(const sensor_msgs::PointCloud2ConstPtr &laser_cloud_msg)
{
    cloud_queue_.push_back(*laser_cloud_msg);

    if (cloud_queue_.size() <= 2)
        return false;
    else
    {
        // 取出激光点云队列中最早的一帧
        current_cloud_msg_ = cloud_queue_.front();
        cloud_queue_.pop_front();

        cloud_header_ = current_cloud_msg_.header;
        curr_pt_time_ = cloud_header_.stamp.toSec();

        std::cout.precision(18);
        std::cout << "raw point data time: " << curr_pt_time_ << endl;
        next_pt_time_ = cloud_queue_.front().header.stamp.toSec();
    }

    // convert cloud
    if(SENSOR_TYPE == "velodyne")
    {
        pcl::fromROSMsg(current_cloud_msg_, *laser_cloudIn_);
    }
    else if(SENSOR_TYPE == "ouster")
    {
        
        pcl::fromROSMsg(current_cloud_msg_, *tmp_ouster_cloudIn_);
        laser_cloudIn_->points.resize(tmp_ouster_cloudIn_->size());
        laser_cloudIn_->is_dense = tmp_ouster_cloudIn_->is_dense;
        for(size_t i = 0; i < tmp_ouster_cloudIn_->size(); i++)
        {
            auto& src = tmp_ouster_cloudIn_->points[i];
            auto& dst = laser_cloudIn_->points[i];
            dst.x = src.z;
            dst.y = src.y;
            dst.z = -src.x;
            // dst.x = src.x;
            // dst.y = src.y;
            // dst.z = src.z;
            dst.intensity = src.intensity;
            dst.ring = src.ring;
            dst.time = src.t * 1e-9f;
        }
    }
    
    // check dense flag
    if (laser_cloudIn_->is_dense == false)
    {
        ROS_ERROR("Point cloud is not in dense format, please remove NaN points first!");
        ros::shutdown();
    }


    // check point time
    if (deskew_flag_ == 0)
    {
        deskew_flag_ = -1;
        for (int i = 0; i < (int)current_cloud_msg_.fields.size(); ++i)
        {
            if (current_cloud_msg_.fields[i].name == TIME_FIELD)
            {
                deskew_flag_ = 1;
                break;
            }
        }
        if (deskew_flag_ == -1)
            ROS_WARN("Point cloud timestamp not available, deskew function disabled, system will drift significantly!");
    }


    return true;
}

void CloudProcessing::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &laser_cloud_msg)
{
    if(!pointCloudFilter(laser_cloud_msg))
        return;
    
    // 当前帧起止时刻对应的imu数据、imu里程计数据处理
    if (!deskewInfo())
        return;
    
    projectPointCloud();

    sensor_msgs::PointCloud2 temp_cloud;
    pcl::toROSMsg(*extracted_cloud_, temp_cloud);
    temp_cloud.header.stamp = cloud_header_.stamp;
    temp_cloud.header.frame_id = "lidar_link";

    pub_extracted_cloud_.publish(temp_cloud);

    resetParameters();   
}

bool CloudProcessing::deskewInfo()
{
    std::lock_guard<std::mutex> lock1(imu_mutex_);

    // make sure IMU data available for the scan
    /*
        timeScanCur: cloudQueue中最早的那个点云的时间戳
        timeScanNext: cloudQueue中最早的那个点云的下一个点云的时间戳
        其实这个判断应该是这个意思：
            ------------------------------------> time axis
            ******timeScanCur--------------------timeScanNext********
            如果imuQueue中的数据都在相邻两个点云数据的中间，那么就返回false；也就是要等待IMU数据能够包住两帧点云数据
    */ 
    if (imu_queue_.empty() || imu_queue_.front().header.stamp.toSec() > curr_pt_time_ || imu_queue_.back().header.stamp.toSec() < next_pt_time_)
    {
        ROS_INFO("Waiting for IMU data ...");
        return false;
    }

    imuDeskewInfo();

    return true;
}

void CloudProcessing::imuDeskewInfo()
{
    // 从imu队列中删除当前激光帧0.01s前面时刻的imu数据
    while (!imu_queue_.empty())
    {
        if (imu_queue_.front().header.stamp.toSec() < curr_pt_time_ - 0.01)
            imu_queue_.pop_front();
        else
            break;
    }

    if (imu_queue_.empty())
        return;

    curr_imu_pointer_ = 0;

    // 遍历当前激光帧起止时刻（前后扩展0.01s）之间的imu数据
    for (int i = 0; i < (int)imu_queue_.size(); ++i)
    {
        sensor_msgs::Imu curr_imu = imu_queue_[i];
        double curr_imu_time = curr_imu.header.stamp.toSec();

        if (curr_imu_time > next_pt_time_ + 0.01)
            break;

        if (curr_imu_pointer_ == 0)
        {
            imu_rot_x_[0] = 0;
            imu_rot_y_[0] = 0;
            imu_rot_z_[0] = 0;
            imu_rot_time_[0] = curr_imu_time;
            ++curr_imu_pointer_;
            continue;
        }

        // get angular velocity
        // IMU的角速度之前已经被转换到了lidar坐标系下

        // integrate rotation
        double time_diff = curr_imu_time - imu_rot_time_[curr_imu_pointer_ - 1];
        imu_rot_x_[curr_imu_pointer_] = imu_rot_x_[curr_imu_pointer_ - 1] + curr_imu.angular_velocity.x * time_diff;
        imu_rot_y_[curr_imu_pointer_] = imu_rot_y_[curr_imu_pointer_ - 1] + curr_imu.angular_velocity.y * time_diff;
        imu_rot_z_[curr_imu_pointer_] = imu_rot_z_[curr_imu_pointer_ - 1] + curr_imu.angular_velocity.z * time_diff;

        imu_rot_time_[curr_imu_pointer_] = curr_imu_time;
        ++curr_imu_pointer_;
    }

    --curr_imu_pointer_;

    if (curr_imu_pointer_ <= 0)
        return;
    
    imu_compensate_flag_ = true;
}

/**
 * 在当前激光帧起止时间范围内，计算某一时刻的旋转（相对于起始时刻的旋转增量）
*/
void CloudProcessing::findRotation(double point_time, double& rot_x, double& rot_y, double& rot_z)
{
    rot_x = 0;
    rot_y = 0;
    rot_z = 0;

    // 查找当前时刻在imuTime下的索引
    int imu_front_pointer = 0;
    // imuDeskewInfo中，对imuPointerCur进行计数(计数到超过当前激光帧结束时刻0.01s)
    while (imu_front_pointer < curr_imu_pointer_)
    {
        // imuTime存储的就是前后点云个0.01s之内的数据
        // imuTime在imuDeskewInfo（deskewInfo中调用，deskewInfo在cloudHandler中调用）被赋值，从imuQueue中取值
        // pointTime为当前时刻，由此函数的函数形参传入,要找到imu积分列表里第一个大于当前时间的索引
        if (point_time < imu_rot_time_[imu_front_pointer])
            break;
        ++imu_front_pointer;
    }

    // cout << "curr_imu_pointer_: " << curr_imu_pointer_ << endl;
    // cout << "imu_front_pointer: " << imu_front_pointer << endl;

    // 设为离当前时刻最近的旋转增量
    // 如果计数为0或该次imu时间戳小于了当前时间戳(异常退出)
    if (point_time > imu_rot_time_[imu_front_pointer] || imu_front_pointer == 0)
    {
        //未找到大于当前时刻的imu积分索引
        //imuRotX等为之前积分出的内容.(imuDeskewInfo中)
        rot_x = imu_rot_x_[imu_front_pointer];
        rot_y = imu_rot_y_[imu_front_pointer];
        rot_z = imu_rot_z_[imu_front_pointer];
    }
    else
    {
        // 前后时刻插值计算当前时刻的旋转增量
        //此时front的时间是大于当前pointTime时间，back=front-1刚好小于当前pointTime时间，前后时刻插值计算
        int imu_back_pointer = imu_front_pointer - 1;
        double ratio_front = (point_time - imu_rot_time_[imu_back_pointer]) / (imu_rot_time_[imu_front_pointer] - imu_rot_time_[imu_back_pointer]);
        double ratio_back = (imu_rot_time_[imu_front_pointer] - point_time) / (imu_rot_time_[imu_front_pointer] - imu_rot_time_[imu_back_pointer]);
        rot_x = imu_rot_x_[imu_front_pointer] * ratio_front + imu_rot_x_[imu_back_pointer] * ratio_back;
        rot_y = imu_rot_y_[imu_front_pointer] * ratio_front + imu_rot_y_[imu_back_pointer] * ratio_back;
        rot_z = imu_rot_z_[imu_front_pointer] * ratio_front + imu_rot_z_[imu_back_pointer] * ratio_back;
    }

    cout.precision(10);
}

void CloudProcessing::findPosition(double rel_time, double& pos_x, double& pos_y, double& pos_z)
{

    // 如果传感器移动速度较慢，例如人行走的速度，那么可以认为激光在一帧时间范围内，平移量小到可以忽略不计
    pos_x = 0;
    pos_y = 0;
    pos_z = 0;

    // if (cloudInfo.odomAvailable == false || odomDeskewFlag == false)
    //     return;

    // float ratio = relTime / (timeScanNext - timeScanCur);

    // pos_x = ratio * odomIncreX;
    // pos_y = ratio * odomIncreY;
    // pos_z = ratio * odomIncreZ;
}

pcl::PointXYZI CloudProcessing::deskewPoint(const pcl::PointXYZI& point, double rel_time)
{
    if (deskew_flag_ == -1 || imu_compensate_flag_ == false)
        return point;

    // 我认为：timeScanCur是每个扫描周期开始时记录到第一个点云时的时间戳，而relTime是相对于timeScanCur的相对时间
    double point_time = curr_pt_time_ + rel_time;

    double rot_x, rot_y, rot_z;
    findRotation(point_time, rot_x, rot_y, rot_z);

    double pos_x, pos_y, pos_z;
    findPosition(rel_time, pos_x, pos_y, pos_z);

    if (first_point_flag_ == true)
    {
        trans_start_inverse_ = (pcl::getTransformation(pos_x, pos_y, pos_z, rot_x, rot_y, rot_z)).inverse();
        first_point_flag_ = false;
    }

    // transform points to start
    Eigen::Affine3f trans_final = pcl::getTransformation(pos_x, pos_y, pos_z, rot_x, rot_y, rot_z);
    /*
        扫描该点相对扫描本次scan第一个点的lidar变换矩阵=
        第一个点时lidar世界坐标系下变换矩阵的逆×当前点时lidar世界坐标系下变换矩阵
        Tij=Twi^-1 * Twj
        注：这里准确的来说，不是世界坐标系,
        根据代码来看，是把imu积分:
        从imuDeskewInfo函数中，在当前激光帧开始的前0.01秒的imu数据开始积分，
        把它作为原点，然后获取当前激光帧第一个点时刻的位姿增量transStartInverse，
        和当前点时刻的位姿增量transFinal，根据逆矩阵计算二者变换transBt。
        因此相对的不是“世界坐标系”，
        而是“当前激光帧开始前的0.01秒的雷达坐标系（在imucallback函数中已经把imu转换到了雷达坐标系了）
    */
    Eigen::Affine3f trans_bt = trans_start_inverse_ * trans_final;

    // cout << "trans_rotation: " << trans_bt.rotation() << endl;
    // cout << "trans_translation: " << trans_bt.translation().transpose() << endl;

    pcl::PointXYZI new_point;
    new_point.x = trans_bt(0, 0) * point.x + trans_bt(0, 1) * point.y + trans_bt(0, 2) * point.z + trans_bt(0, 3);
    new_point.y = trans_bt(1, 0) * point.x + trans_bt(1, 1) * point.y + trans_bt(1, 2) * point.z + trans_bt(1, 3);
    new_point.z = trans_bt(2, 0) * point.x + trans_bt(2, 1) * point.y + trans_bt(2, 2) * point.z + trans_bt(2, 3);
    new_point.intensity = point.intensity;

    return new_point;
}

void CloudProcessing::projectPointCloud()
{
    int cloud_size = (int)laser_cloudIn_->points.size();

    for(int i = 0; i < cloud_size; i++)
    {
        pcl::PointXYZI this_point;
        this_point.x = laser_cloudIn_->points[i].x;
        this_point.y = laser_cloudIn_->points[i].y;
        this_point.z = laser_cloudIn_->points[i].z;
        this_point.intensity = laser_cloudIn_->points[i].intensity;

        if(std::isnan(this_point.x) || std::isnan(this_point.y) || std::isnan(this_point.z))
            continue;

        double range = sqrt(this_point.x * this_point.x + this_point.y * this_point.y + this_point.z * this_point.z);

        if(range < MIN_RANGE || range > MAX_RANGE)
            continue;

        pcl::PointXYZI deskewed_point;

        deskewed_point = deskewPoint(this_point, laser_cloudIn_->points[i].time); // Velodyne

        extracted_cloud_->push_back(deskewed_point);
        
    }

}
