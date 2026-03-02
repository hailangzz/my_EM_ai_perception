#ifndef _SUB_PUB_CALLBACK_HPP_
#define _SUB_PUB_CALLBACK_HPP_

#include "common_struct.hpp"
#include "common_util.hpp"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "nav_msgs/Odometry.h"
#include "nav_msgs/Path.h"
#include "ros/message_traits.h"
#include "ros/publisher.h"
#include "ros/spinner.h"
#include "sensor_msgs/image_encodings.h"
#include "std_msgs/String.h"
#include <geometry_msgs/Twist.h>

#include <chrono> //time
#include <ctime>  //time
#include <math.h>
#include <memory>
#include <mutex>
#include <queue>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <string>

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

#include "geometry_msgs/PoseArray.h"
#include "geometry_msgs/PoseStamped.h"
#include "laser_geometry/laser_geometry.h"
#include <geometry_msgs/Pose.h>
#include <tf/tf.h>
#include <tf_conversions/tf_eigen.h>

#include <sstream>

class SubPubCallback
{
public:
  SubPubCallback(ros::NodeHandle &nodeHandle);

  ~SubPubCallback();

  int SubPubCallbackInit();

  void ImageCallback(const sensor_msgs::ImageConstPtr &msg);

  ros::NodeHandle GNodeHandle_;
  ros::Subscriber ImageSub_;
  cv_bridge::CvImageConstPtr ImagePtr_;

  int BufferSize_ = 10;
  cv::Mat DeviceImage_;
  bool ImageCallbackFlag_ = true;
};

#endif