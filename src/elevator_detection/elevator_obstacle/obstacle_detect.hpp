#ifndef _OBSTACLE_DETECT_
#define _OBSTACLE_DETECT_

#include <iostream>
#include <opencv2/highgui.hpp>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include "ros/publisher.h"

#include "opencv2/core.hpp"
#include <dirent.h>
#include <sys/stat.h>
#include <sys/time.h>

#include "detection.hpp"

#include "ai_result_msgs/AiElevatorObstacleDetectAction.h"
#include "common_struct.hpp"
#include "common_util.hpp"
#include "detection.hpp"
#include "sub_pub_callback.hpp"
#include <actionlib/server/simple_action_server.h>

typedef actionlib::SimpleActionServer<ai_result_msgs::AiElevatorObstacleDetectAction> AiElevatorServer;

class CartDetect
{
public:
  CartDetect(ros::NodeHandle &nodeHandle);
  ~CartDetect();

  int CartDetetctInit();
  int CartDetetctDeInit();
  void ElevatorObstacleDetect(const ai_result_msgs::AiElevatorObstacleDetectGoalConstPtr &goal);
  void Start();
  int CameraShowoffDebug();
  int PubDegbugImage(cv::Mat &RgbImage, ros::Publisher &ElevatorImagePub_);

public:
  ros::NodeHandle NodeHandle_;
  bool StartDetect_ = false;
  int CountId_ = 0;

  AiElevatorServer CartDetectServer;
  SubPubCallback *PtrSubPubCallback_ = NULL;
  Detector *PtrDetector_ = NULL;

  std::string ImageDirPath_;

  int DetectFrameNum_ = 12;

  std::vector<bool> ResultSequence_;

  ros::Publisher ElevatorImagePub_;
  bool OpenDebugImage_ = false;
};
#endif
