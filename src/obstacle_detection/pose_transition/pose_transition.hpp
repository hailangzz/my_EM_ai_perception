#ifndef _POSE_TRANSITION_HPP_
#define _POSE_TRANSITION_HPP_

#include "common_struct.hpp"
#include "cv_bridge/cv_bridge.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "pcl_conversions/pcl_conversions.h"
#include "ros/init.h"
#include "ros/message_traits.h"
#include "ros/publisher.h"
#include "ros/spinner.h"
#include "ros/time.h"
#include "sensor_msgs/PointCloud2.h"
#include "sensor_msgs/image_encodings.h"
#include "std_msgs/String.h"
#include "tf/LinearMath/Vector3.h"
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>
#include <actionlib/client/simple_action_client.h>
#include <chrono> //time
#include <ctime>  //time
#include <cv_bridge/cv_bridge.h>
#include <eigen_conversions/eigen_msg.h>
#include <ios>
#include <math.h>
#include <memory>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <mutex>
#include <opencv2/core/eigen.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/traits.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <pcl/ModelCoefficients.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/impl/point_types.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>
#include <queue>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <string>
#include <tf/transform_listener.h> //tf
#include <thread>
#include <unistd.h>
#include <utility>

class PoseTransition
{
public:
    PoseTransition();
    PoseTransition(int &cameraId, ros::NodeHandle &nodeHandle);
    ~PoseTransition();

    // 初始化
    int PoseTransitionInit();

    // 读取参数(launch)
    int ReadParameters();

    // 将点云映射到图像，一次性获取所有检测框对应的点云
    int GetObjectPointcloud(std::vector<DetectObjectInfo> &DetectObjects, pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw);

    // 检测框内点云进行排序后选取最近的几个用于进行代表目标所在的点云
    int GetObjectNearestPointcloud(DetectObjectInfo &ObjectInfo, pcl::PointCloud<pcl::PointXYZ> &RectAlignLaserPoint, pcl::PointCloud<pcl::PointXYZ> &NearestAlignLaserPoint, std::vector<cv::Point> &NearestAlignLaserPointOnImage);

    // 将目标位置坐标转换到地图（基于激光点云）
    int GetObjectPose(pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw, Eigen::Isometry3d &RT_base_link_to_map);

public:
    // 相机id
    int camera_Id_;
    // 传进入的节点
    ros::NodeHandle g_nodeHandle_;

public:
    cv::Mat cam1_K_;
    Eigen::Matrix4d E_lidar_2_camera_;
    Eigen::Matrix4d E_lidar_2_base_;

    cv::Mat lidar_2_camera_mat_;

    // lidar 转换到相机的转换矩阵
    cv::Mat lidar_to_camera_trans_;

    // 激光传感器在map的位置
    Eigen::Matrix4d E_lidar_to_map_;

    // 存储目标所在map位置
    Eigen::Vector4d object_position_;
};
#endif