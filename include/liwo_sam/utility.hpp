#pragma once
#ifndef _UTILITY_LIDAR_ODOMETRY_H_
#define _UTILITY_LIDAR_ODOMETRY_H_

#include <iostream>
#include <ros/ros.h>

#include <std_msgs/Header.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/NavSatFix.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <opencv2/opencv.hpp>

#include <pcl/kdtree/kdtree_flann.h>
#define PCL_NO_PRECOMPILE
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <vector>
#include <cmath>
#include <algorithm>
#include <queue>
#include <deque>
#include <iostream>
#include <fstream>
#include <ctime>
#include <cfloat>
#include <iterator>
#include <sstream>
#include <string>
#include <limits>
#include <iomanip>
#include <array>
#include <thread>
#include <mutex>

using namespace std;

typedef pcl::PointXYZI PointType;

enum class SensorType { VELODYNE, OUSTER, LIVOX };

class ParamServer
{
public:
    ros::NodeHandle nh;

    std::string robot_id;

    // Topics
    string pointCloudTopic;
    string imuTopic;
    string odomTopic;
    string gpsTopic;

    // Frames
    string lidarFrame;
    string baselinkFrame;
    string odometryFrame;
    string mapFrame;

    // GPS Settings
    bool useImuHeadingInitialization;
    bool useGpsElevation;
    float gpsCovThreshold;
    float poseCovThreshold;

    // Save pcd
    bool savePCD;
    string savePCDDirectory;

    // Lidar Sensor Configuration
    SensorType sensor = SensorType::OUSTER;
    int N_SCAN;
    int Horizon_SCAN;
    int downsampleRate;
    float lidarMinRange;
    float lidarMaxRange;

    // IMU
    float imuAccNoise;
    float imuGyrNoise;
    float imuAccBiasN;
    float imuGyrBiasN;
    float imuGravity;
    float imuRPYWeight;
    vector<double> extRotV;
    vector<double> extRPYV;
    vector<double> extTransV;
    Eigen::Matrix3d extRot;
    Eigen::Matrix3d extRPY;
    Eigen::Vector3d extTrans;
    Eigen::Quaterniond extQRPY;

    // LOAM
    float edgeThreshold;
    float surfThreshold;
    int edgeFeatureMinValidNum;
    int surfFeatureMinValidNum;

    // voxel filter params
    float odometrySurfLeafSize;
    float mappingCornerLeafSize;
    float mappingSurfLeafSize;

    float z_tollerance;
    float rotation_tollerance;

    // CPU Params
    int numberOfCores;
    double mappingProcessInterval;

    // Surrounding map
    float surroundingkeyframeAddingDistThreshold;
    float surroundingkeyframeAddingAngleThreshold;
    float surroundingKeyframeDensity;
    float surroundingKeyframeSearchRadius;

    // Loop closure
    bool  loopClosureEnableFlag;
    float loopClosureFrequency;
    int   surroundingKeyframeSize;
    float historyKeyframeSearchRadius;
    float historyKeyframeSearchTimeDiff;
    int   historyKeyframeSearchNum;
    float historyKeyframeFitnessScore;

    // global map visualization radius
    float globalMapVisualizationSearchRadius;
    float globalMapVisualizationPoseDensity;
    float globalMapVisualizationLeafSize;

    bool diffDriveRobot;
    std::string wheelOdomTopic;
    std::vector<double> wheelOdomFactorNoise;
    double wheelOdomPositionNoise;
    double wheelOdomRotationNoise;
    double wheelOdomStuckVelocity;

    // TF
    bool publishOdomToLidarTF;
    bool publishOdomToBaseTF;

    ParamServer() : nh("~")
    {
        nh.param<std::string>("pointCloudTopic", pointCloudTopic, "points");
        nh.param<std::string>("imuTopic", imuTopic, "imu/data");
        nh.param<std::string>("odomTopic", odomTopic, "lio_sam/odometry/imu");
        nh.param<std::string>("gpsTopic", gpsTopic, "lio_sam/odometry/gps");

        nh.param<std::string>("lidarFrame", lidarFrame, "laser_data_frame");
        nh.param<std::string>("baselinkFrame", baselinkFrame, "base_link");
        nh.param<std::string>("odometryFrame", odometryFrame, "odom");
        nh.param<std::string>("mapFrame", mapFrame, "map");

        nh.param<bool>("useImuHeadingInitialization", useImuHeadingInitialization, false);
        nh.param<bool>("useGpsElevation", useGpsElevation, false);
        nh.param<float>("gpsCovThreshold", gpsCovThreshold, 2.0);
        nh.param<float>("poseCovThreshold", poseCovThreshold, 25.0);

        nh.param<bool>("savePCD", savePCD, false);
        nh.param<std::string>("savePCDDirectory", savePCDDirectory, "/Downloads/LOAM/");

        std::string sensorStr;
        nh.param<std::string>("sensor", sensorStr, "ouster");
        if (sensorStr == "velodyne")
            sensor = SensorType::VELODYNE;
        else if (sensorStr == "ouster")
            sensor = SensorType::OUSTER;
        else if (sensorStr == "livox")
            sensor = SensorType::LIVOX;
        else
            ROS_ERROR_STREAM("Invalid sensor type: " << sensorStr);

        nh.param<int>("N_SCAN", N_SCAN, 64);
        nh.param<int>("Horizon_SCAN", Horizon_SCAN, 512);
        nh.param<int>("downsampleRate", downsampleRate, 1);
        nh.param<float>("lidarMinRange", lidarMinRange, 5.5);
        nh.param<float>("lidarMaxRange", lidarMaxRange, 1000.0);

        nh.param<float>("imuAccNoise", imuAccNoise, 9e-4);
        nh.param<float>("imuGyrNoise", imuGyrNoise, 1.6e-4);
        nh.param<float>("imuAccBiasN", imuAccBiasN, 5e-4);
        nh.param<float>("imuGyrBiasN", imuGyrBiasN, 7e-5);
        nh.param<float>("imuGravity", imuGravity, 9.80511);
        nh.param<float>("imuRPYWeight", imuRPYWeight, 0.01);

        nh.param<vector<double>>("extrinsicRot", extRotV, {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
        nh.param<vector<double>>("extrinsicRPY", extRPYV, {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
        nh.param<vector<double>>("extrinsicTrans", extTransV, {0.0, 0.0, 0.0});

        extRot = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRotV.data(), 3, 3);
        extRPY = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRPYV.data(), 3, 3);
        extTrans = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extTransV.data(), 3, 1);
        extQRPY = Eigen::Quaterniond(extRPY);

        nh.param<float>("edgeThreshold", edgeThreshold, 1.0);
        nh.param<float>("surfThreshold", surfThreshold, 0.1);
        nh.param<int>("edgeFeatureMinValidNum", edgeFeatureMinValidNum, 10);
        nh.param<int>("surfFeatureMinValidNum", surfFeatureMinValidNum, 100);

        nh.param<float>("odometrySurfLeafSize", odometrySurfLeafSize, 0.4);
        nh.param<float>("mappingCornerLeafSize", mappingCornerLeafSize, 0.2);
        nh.param<float>("mappingSurfLeafSize", mappingSurfLeafSize, 0.4);

        nh.param<float>("z_tollerance", z_tollerance, 1000.0);
        nh.param<float>("rotation_tollerance", rotation_tollerance, 1000.0);

        nh.param<int>("numberOfCores", numberOfCores, 4);
        nh.param<double>("mappingProcessInterval", mappingProcessInterval, 0.15);

        nh.param<float>("surroundingkeyframeAddingDistThreshold", surroundingkeyframeAddingDistThreshold, 1.0);
        nh.param<float>("surroundingkeyframeAddingAngleThreshold", surroundingkeyframeAddingAngleThreshold, 0.2);
        nh.param<float>("surroundingKeyframeDensity", surroundingKeyframeDensity, 2.0);
        nh.param<float>("surroundingKeyframeSearchRadius", surroundingKeyframeSearchRadius, 50.0);

        nh.param<bool>("loopClosureEnableFlag", loopClosureEnableFlag, true);
        nh.param<float>("loopClosureFrequency", loopClosureFrequency, 1.0);
        nh.param<int>("surroundingKeyframeSize", surroundingKeyframeSize, 50);
        nh.param<float>("historyKeyframeSearchRadius", historyKeyframeSearchRadius, 15.0);
        nh.param<float>("historyKeyframeSearchTimeDiff", historyKeyframeSearchTimeDiff, 30.0);
        nh.param<int>("historyKeyframeSearchNum", historyKeyframeSearchNum, 25);
        nh.param<float>("historyKeyframeFitnessScore", historyKeyframeFitnessScore, 0.3);

        nh.param<float>("globalMapVisualizationSearchRadius", globalMapVisualizationSearchRadius, 1000.0);
        nh.param<float>("globalMapVisualizationPoseDensity", globalMapVisualizationPoseDensity, 10.0);
        nh.param<float>("globalMapVisualizationLeafSize", globalMapVisualizationLeafSize, 1.0);

        nh.param<bool>("publishOdomToLidarTF", publishOdomToLidarTF, false);
        nh.param<bool>("publishOdomToBaseTF", publishOdomToBaseTF, true);

        nh.param<bool>("diffDriveRobot", diffDriveRobot, true);
        nh.param<std::string>("wheelOdomTopic", wheelOdomTopic, "/diff_drive_controller/odom");
        nh.param<vector<double>>("wheelOdomFactorNoise", wheelOdomFactorNoise, {0.01, 100.0, 100.0, 0.1, 100.0, 100.0});
        nh.param<double>("wheelOdomPositionNoise", wheelOdomPositionNoise, 0.01);
        nh.param<double>("wheelOdomRotationNoise", wheelOdomRotationNoise, 0.1);
        nh.param<double>("wheelOdomStuckVelocity", wheelOdomStuckVelocity, 0.05);
    }

    sensor_msgs::Imu imuConverter(const sensor_msgs::Imu& imu_in)
    {
        sensor_msgs::Imu imu_out = imu_in;
        // rotate acceleration
        Eigen::Vector3d acc(imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);
        acc = extRot * acc;
        imu_out.linear_acceleration.x = acc.x();
        imu_out.linear_acceleration.y = acc.y();
        imu_out.linear_acceleration.z = acc.z();
        // rotate gyroscope
        Eigen::Vector3d gyr(imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);
        gyr = extRot * gyr;
        imu_out.angular_velocity.x = gyr.x();
        imu_out.angular_velocity.y = gyr.y();
        imu_out.angular_velocity.z = gyr.z();
        // rotate roll pitch yaw
        Eigen::Quaterniond q_from(imu_in.orientation.w, imu_in.orientation.x, imu_in.orientation.y, imu_in.orientation.z);
        Eigen::Quaterniond q_final = q_from * extQRPY;
        imu_out.orientation.x = q_final.x();
        imu_out.orientation.y = q_final.y();
        imu_out.orientation.z = q_final.z();
        imu_out.orientation.w = q_final.w();

        if (sqrt(q_final.x()*q_final.x() + q_final.y()*q_final.y() + q_final.z()*q_final.z() + q_final.w()*q_final.w()) < 0.1)
        {
            ROS_ERROR("Invalid quaternion, please use a 9-axis IMU!");
        }

        return imu_out;
    }
};


sensor_msgs::PointCloud2 publishCloud(ros::Publisher& thisPub, pcl::PointCloud<PointType>::Ptr thisCloud, ros::Time thisStamp, std::string thisFrame)
{
    sensor_msgs::PointCloud2 tempCloud;
    pcl::toROSMsg(*thisCloud, tempCloud);
    tempCloud.header.stamp = thisStamp;
    tempCloud.header.frame_id = thisFrame;
    if (thisPub.getNumSubscribers() != 0)
        thisPub.publish(tempCloud);
    return tempCloud;
}

template<typename T>
double stamp2Sec(const T& stamp)
{
    return stamp.toSec();
}

template<typename T>
void imuAngular2rosAngular(sensor_msgs::Imu *thisImuMsg, T *angular_x, T *angular_y, T *angular_z)
{
    *angular_x = thisImuMsg->angular_velocity.x;
    *angular_y = thisImuMsg->angular_velocity.y;
    *angular_z = thisImuMsg->angular_velocity.z;
}

template<typename T>
void imuAccel2rosAccel(sensor_msgs::Imu *thisImuMsg, T *acc_x, T *acc_y, T *acc_z)
{
    *acc_x = thisImuMsg->linear_acceleration.x;
    *acc_y = thisImuMsg->linear_acceleration.y;
    *acc_z = thisImuMsg->linear_acceleration.z;
}

template<typename T>
void imuRPY2rosRPY(sensor_msgs::Imu *thisImuMsg, T *rosRoll, T *rosPitch, T *rosYaw)
{
    double imuRoll, imuPitch, imuYaw;
    tf2::Quaternion orientation;
    tf2::fromMsg(thisImuMsg->orientation, orientation);
    tf2::Matrix3x3(orientation).getRPY(imuRoll, imuPitch, imuYaw);

    *rosRoll = imuRoll;
    *rosPitch = imuPitch;
    *rosYaw = imuYaw;
}

float pointDistance(PointType p)
{
    return sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
}

float pointDistance(PointType p1, PointType p2)
{
    return sqrt((p1.x-p2.x)*(p1.x-p2.x) + (p1.y-p2.y)*(p1.y-p2.y) + (p1.z-p2.z)*(p1.z-p2.z));
}

#endif
