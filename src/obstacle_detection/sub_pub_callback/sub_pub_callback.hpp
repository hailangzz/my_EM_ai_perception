#ifndef _SUB_PUB_CALLBACK_HPP_
#define _SUB_PUB_CALLBACK_HPP_

#include "common_struct.hpp"

#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "ros/message_traits.h"
#include "ros/publisher.h"
#include "ros/spinner.h"
#include "sensor_msgs/image_encodings.h"
#include "std_msgs/String.h"
#include <chrono> //time
#include <ctime>  //time
#include <math.h>
#include <memory>
#include <mutex>
#include <queue>
#include <ros/callback_queue.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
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
#include <tf/transform_listener.h> //tf
#include <thread>

// eigen
#include <Eigen/Core>
#include <Eigen/Dense>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core/eigen.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/opencv.hpp>

#include "geometry_msgs/PoseStamped.h"
#include "laser_geometry/laser_geometry.h"
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <tf/tf.h>
#include <tf_conversions/tf_eigen.h>

#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <ai_result_msgs/AiObjectsSemantics.h>

using std::chrono::system_clock;
typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::LaserScan, geometry_msgs::PoseWithCovarianceStamped> ImageLaserPosePolicy;
typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::PointCloud2, geometry_msgs::PoseWithCovarianceStamped> ImagePointPosePolicy;

typedef struct
{
    sensor_msgs::ImageConstPtr color_image_msg;
    sensor_msgs::LaserScan::ConstPtr laser_msg;
    sensor_msgs::PointCloud2ConstPtr point_cloud_msg;
    geometry_msgs::PoseWithCovarianceStampedConstPtr pose_cov_msg;
} InterActiveData;

typedef struct
{
    sensor_msgs::ImageConstPtr color_image_msg;
    sensor_msgs::LaserScan::ConstPtr laser_msg;
    geometry_msgs::PoseWithCovarianceStampedConstPtr pose_cov_msg;
} MultiTopicSubData;

class MultiTopicsSubscribe
{
public:
    MultiTopicsSubscribe();
    ~MultiTopicsSubscribe();
    void ImageCallback(const sensor_msgs::ImageConstPtr &color_image_msg);
    void LaserScanCallback(const sensor_msgs::LaserScan::ConstPtr &laser_msg);
    void PoseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg);

    void StartCallback();
    void CallbackWork();

public:
    ros::Subscriber ImageSub_;
    ros::Subscriber LaserScanSub_;
    ros::Subscriber PoseSub_;

    int BufferSize_ = 10;

    MultiTopicSubData TopicSubData_;
};

class SubPubCallback
{
public:
    SubPubCallback(int &cameraId, ros::NodeHandle &nodeHandle);
    SubPubCallback();
    ~SubPubCallback();

    // 初始化
    int SubPubCallbackInit();

    // 将 ROS 图像转成 RGB 图像
    int RosImage2CvImage();

    // 将 ROS Laser点云转成 pcl 点云
    int RosLaser2PclPointcloud();

    // 将 ROS PointCloud2 点云转成 pcl 点云
    int RosCloud2PclPointcloud();

    // 将 ROS 点云转成 pcl 点云
    int RosCloud2PclCloudWork();

    // 将 ROS 位姿转换成 Eigen
    int RosPose2EigenPos();

    // work 函数
    int SubPubCallbackWork();

    // 得到不用同步获取到的 Callback 结果
    int GetCallbackResult();

    // 图像点云位置回调函数
    void ImageLaserPoseCallback(const sensor_msgs::ImageConstPtr &color_image_msg,
                                const sensor_msgs::LaserScan::ConstPtr &laser_msg,
                                const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg);

    void ImagePointPoseCallback(const sensor_msgs::ImageConstPtr &color_image_msg,
                                const sensor_msgs::PointCloud2ConstPtr &point_cloud_msg,
                                const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg);

    int PubAiObjectsSemantics(std::vector<DetectObjectInfo> &DetectObjectInfoQueue);

    // 发布目标框内的点云(调试使用)
    int PubPointCloud(std::vector<DetectObjectInfo> &DetectObjectInfoQueue);

    // 发布目标框内的点云(调试使用)
    int PubDegbugImage(cv::Mat &RgbImage, ros::Publisher &ImagePub);

    // 发布目标的位置数组
    int PubObjectPoseArray(std::vector<DetectObjectInfo> &DetectObjectInfoQueue);

public:
    // 图像、点云、位姿同步器
    std::unique_ptr<message_filters::Synchronizer<ImageLaserPosePolicy>> ImageLaserPoseSyncPolicy_;
    std::unique_ptr<message_filters::Synchronizer<ImagePointPosePolicy>> ImagePointPoseSynPolicy_;

public:
    // 回调存储图像、点云、位姿三个msg, 用于转换成对应的格式
    InterActiveData interActiveMsgs_;
    // 指示回调的消息是否需要更新(确保图像、点云、位姿是同一个状态的)
    bool interActiveMsgsFlag_ = true;

public:
    // 存储 ROS 下的 color_image_msg_
    sensor_msgs::ImageConstPtr color_image_msg_;

    // 转换后存储的 rgb 图像
    cv_bridge::CvImageConstPtr image_ptr_;
    cv::Mat rgb_image_;

public:
    // 存储 ROS 下的 laser_cloud_msg_
    sensor_msgs::LaserScan::ConstPtr laser_cloud_msg_;

    // 存储 ROS 下的 point_cloud_msg_
    sensor_msgs::PointCloud2ConstPtr point_cloud_msg_;

    // 转换后存储点云
    pcl::PointCloud<pcl::PointXYZ> pcl_point_cloud_;

public:
    // 存储 ROS 下的 pose_cov_msg_
    geometry_msgs::PoseWithCovarianceStampedConstPtr pose_cov_msg_;

    // 储存机器人map上的坐标位置
    Eigen::Isometry3d RT_base_link_to_map_;

public:
    // 相机 id
    int camera_id_;
    // 节点
    ros::NodeHandle g_nodeHandle_;

    // 队列缓存大小
    int BufferSize_ = 200;

    message_filters::Subscriber<sensor_msgs::Image> color_image_sub_;
    message_filters::Subscriber<sensor_msgs::LaserScan> Laser_sub_;
    message_filters::Subscriber<sensor_msgs::PointCloud2> point_cloud_sub_;
    message_filters::Subscriber<geometry_msgs::PoseWithCovarianceStamped> pose_sub_;

    // 是否使用去畸变后的激光scan点云
    bool UseDescrewCloud_ = false;

public:
    // 发布 AI 感知对象
    ros::Publisher AiObjectsSemanticsPub_;

    // 发布 AI 感知到的对象的点云（调试使用）
    ros::Publisher AiObjectsPointCloudPub_;

    // 发布 AI 感知到带信息叠加的图像（调试使用）
    ros::Publisher AiObjectsDebugImagePub_;

    // 发布垃圾位置数组调试使用
    ros::Publisher PoseArrayDebugPub_;

public:
    // 是否使用 message_filters 的同步机制
    bool UseMessageFilters_ = false;
    MultiTopicsSubscribe *PtrMultiTopicsSubscribe_ = NULL;
};

#endif
