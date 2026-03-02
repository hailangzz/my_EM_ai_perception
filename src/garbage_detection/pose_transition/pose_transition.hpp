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
#include <chrono>  //time
#include <ctime>   //time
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
#include <tf/transform_listener.h>  //tf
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

  // 获取 rgb_image 的分辨率
  int GetRgbImageResolution(int img_width, int img_height);

  // 坐标转换
  int ProcessPoseTransition(DetectionRect &DetectRectResult, Eigen::Isometry3d &RT_base_link_to_map);

  // 计算高度
  int ComputeObjectHeightByCloud(DetectionRect &DetectRectResult);

  // 将下采样的点云转换回图像坐标系（和RGB图像对齐）
  int DownSamplingCloudPointToImage(pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw);

  // 大白相机位姿计算
  int DBProcessPose(const float &XDistance, const float &YDistance, Eigen::Isometry3d &RT_base_link_to_map);
  
  public:
  // 相机id
  int CameraId_;
  // 传进入的节点
  ros::NodeHandle GNodeHandle_;

  public:
  Eigen::Matrix4d E_camera_to_map_;
  Eigen::Matrix4d E_camera1_to_base_footprint_;

  public:
  // 点云图像的宽高
  int image_width_ = 640;
  int image_height_ = 480;

  // 检测框做点云的偏移
  int x_pixel_shift_;
  int y_pixel_shift_;

  public:
  // 存储垃圾所在位置，当作历史信息
  Eigen::Vector4d position_map_cloud_;

  // 存储大白图像没有点云的估计位置
  Eigen::Vector4d PositionMapDB_;
  // 返回目标高度
  float object_height_ = 0.0;

  // 返回离群点所占点云的比例
  float outlier_point_rate_ = 0.0;

  // 存储障碍物垃圾点云（发给规控）
  pcl::PointCloud<pcl::PointXYZ> point_cloud_map_obj_;

  // 存储障碍物垃圾和其补集点云(障碍物点云深度值1,其补集点云0)
  pcl::PointCloud<pcl::PointXYZ> point_cloud_map_objCom_;

  // 存储发布给ogm的点云
  pcl::PointCloud<pcl::PointXYZ> ObjectPointCloud_;

  // point cloud filter param
  int ransac_iter_num_ = 50;
  double ransac_dist_ = 0.01;
  double voxel_grid_size_ = 0.01;

  // 重要障碍物点云（水平镜头）
  cv::Mat cam1_K;

  Eigen::Matrix4d E_camera_2_base_;
  Eigen::Matrix4d E_lidar_2_camera_;
  cv::Mat lidar_2_camera_mat_;

  // 存储在检测框内的点云，且点云转换到图像上（水平镜头）
  std::vector<cv::Point> lidar_2_camera_cvpoint;

  public:
  // 订阅到深度点云是否有下采样
  // bool RawPointCloudHasDownSampling = false;

  // 转换经过下采样的映射到图像坐标系下（将下采样的点云和RGB图像对齐的点云）
  pcl::PointCloud<pcl::PointXYZ> pcl_cloud_to_image_;
};
#endif
