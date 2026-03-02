#ifndef _SUB_PUB_CALLBACK_HPP_
#define _SUB_PUB_CALLBACK_HPP_

#include "common_struct.hpp"
#include "common_util.hpp"
#include <geometry_msgs/Twist.h>
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "ros/message_traits.h"
#include "ros/publisher.h"
#include "ros/spinner.h"
#include "sensor_msgs/image_encodings.h"
#include "std_msgs/String.h"
#include "nav_msgs/Odometry.h"
#include "nav_msgs/Path.h"

#include <chrono>  //time
#include <ctime>   //time
#include <math.h>
#include <memory>
#include <mutex>
#include <queue>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <sensor_msgs/CameraInfo.h>
#include <string>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <pcl/PCLPointCloud2.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/extract_indices.h>
#include <pcl/search/kdtree.h>
#include <pcl/search/search.h>
#include <pcl/segmentation/conditional_euclidean_clustering.h>
#include <pcl/segmentation/extract_clusters.h>

#include <eigen_conversions/eigen_msg.h>
#include <tf/transform_listener.h>  //tf
#include <thread>

// eigen
#include <Eigen/Core>
#include <Eigen/Dense>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core/eigen.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/opencv.hpp>

#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PoseArray.h"
#include "laser_geometry/laser_geometry.h"
#include <geometry_msgs/Pose.h>
#include <tf/tf.h>
#include <tf_conversions/tf_eigen.h>

#include <ai_result_msgs/AiCleanMsg.h>
#include <ai_result_msgs/AIObject.h>

#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <sstream>

using std::chrono::system_clock;

typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::PointCloud2, geometry_msgs::PoseWithCovarianceStamped> ImgCloudPoseSyncPolicy;

typedef struct
{
  sensor_msgs::ImageConstPtr Image;
  sensor_msgs::ImageConstPtr ImageSy;
  sensor_msgs::PointCloud2ConstPtr PointCloud;
  geometry_msgs::PoseWithCovarianceStampedConstPtr Pose;
  sensor_msgs::LaserScan::ConstPtr Scan;
} InterActiveData;

class SubPubCallback
{
  public:
  SubPubCallback(int &cameraId, ros::NodeHandle &nodeHandle);
  SubPubCallback();
  ~SubPubCallback();

  // 初始化
  int SubPubCallbackInit();

  // 回调
  int ImageCallback();

  int PointsCloudCallback();

  int PoseCallback();

  void OdomCallback(const nav_msgs::OdometryConstPtr &Odom);

  // 发布可清扫与不可清扫垃圾位置坐标
  int PubGarbagePoseToPlatform(const std::vector<CosmapPoint> &PubObjectToPlatform);

  // 发布障碍物点云
  void PubPointCloud(const pcl::PointCloud<pcl::PointXYZ> &cloud_in, const std_msgs::Header &header, ros::Publisher &point_Pub);

  // 同步器
  int MsgSynchronizer();

  void CameraDBCallback(const sensor_msgs::ImageConstPtr &ImageSub_,
                        const sensor_msgs::PointCloud2ConstPtr &PointCloudSub_,
                        const geometry_msgs::PoseWithCovarianceStampedConstPtr &PoseSub_);

  void CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& CameraInfo);
  
  public:
  // 图像、点云、位姿同步器
  std::unique_ptr<message_filters::Synchronizer<ImgCloudPoseSyncPolicy>> ImgCloudPoseSyncPolicy_;

  // 回调存储图像、点云、位姿三个msg, 用于转换成对应的格式
  InterActiveData InterActiveMsgs_;
  // 指示回调的消息是否需要更新(确保图像、点云、位姿是同一个状态的)
  bool InterActiveMsgsFlag_ = true;

  // 相机 id
  int CameraId_;
  // 节点
  ros::NodeHandle GNodeHandle_;

  // 队列缓存大小
  int bufferSize = 50;

  // 1号相机
  message_filters::Subscriber<sensor_msgs::Image> ImageSub_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> PointCloudSub_;
  message_filters::Subscriber<geometry_msgs::PoseWithCovarianceStamped> PoseSub_;

  // 机器人速度
  ros::Subscriber OdomSub_;
  // 转换后存储机器的速度
  geometry_msgs::Twist Twist_;

  // 存储大白图像
  cv::Mat DBImage_;

  // 存储位姿
  geometry_msgs::PoseWithCovarianceStampedConstPtr PoseCovMsg_;
  Eigen::Isometry3d RT_base_link_to_map_;

  // 存储点云
  sensor_msgs::PointCloud2ConstPtr PointCloudMsg_;
  pcl::PointCloud<pcl::PointXYZ> pcl_cloud_raw_;

  ros::Publisher obstacle_pub_;

  // 发布障碍物点云给ogm
  ros::Publisher obstacle_point_cloud_;

  // 发布障碍物点云给ogm
  ros::Publisher garbage_point_cloud_;

  // 发布垃圾位置
  ros::Publisher pose_pub_;

  // 相机内参
  ros::Subscriber CameraInfoSub_;

  std::vector<CosmapPoint> HistoryObjectToPlatform_;

  // 相机参数
  double fx_ = 0.0;
  double fy_ = 0.0;
  double cx_ = 0.0;
  double cy_ = 0.0;
};

#endif