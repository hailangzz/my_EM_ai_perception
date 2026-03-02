#ifndef _GATHER_IMAGE_
#define _GATHER_IMAGE_

#include <iostream>
#include <opencv2/highgui.hpp>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include <iostream>
#include <string>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/time.h>

#include "common_util.hpp"
#include "opencv2/core.hpp"
#include "opencv2/highgui.hpp"

#include <actionlib/server/simple_action_server.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <nav_msgs/Odometry.h>

#include "ai_result_msgs/AiGatherImageAction.h"
#include <message_filters/subscriber.h>

#include <ctime>
#include <iomanip>
#include <sstream>
typedef actionlib::SimpleActionServer<ai_result_msgs::AiGatherImageAction> GatherImageServer;

class DynamicImageSubscriber {
public:
    DynamicImageSubscriber(int &GatherType_, ros::NodeHandle &nodeHandle);
    void GetTopicName(int &Gathertype, char* TopicName);
    void ImageCallback(const sensor_msgs::ImageConstPtr& msg);
    void UpdateSubscriber(const std::string& new_topic);
    void OdomCallback(const nav_msgs::OdometryConstPtr &Odom);

public:
    ros::NodeHandle nh_;
    ros::Subscriber ImageSub_;
    ros::Subscriber OdomSub_;
    std::string default_topic_;
    cv::Mat DynamicSubscriberImage_;
    geometry_msgs::Twist Twist_;
    bool SaveFlag_ = true;
};

class Gather
{
public:

  Gather(ros::NodeHandle &nodeHandle);
  ~Gather();

  void GatherImage(const ai_result_msgs::AiGatherImageGoalConstPtr &goal);
  int SaveImage(cv::Mat &Image);
  int GetSavePath(std::string &SavePath);
  void Start();
  std::string GetCurrentFormattedTime();

public:
  GatherImageServer Gatherserver;
  DynamicImageSubscriber *DynamicSubscriber_ = NULL;
  ros::Subscriber RgbSubscribe_; 
  ros::NodeHandle GatherNh_;

  int GatherType_ = 1;
  int GatherNum_ = 0;
  int ValidNum_ = 0;
  std::string Date_ = "";
};

#endif
