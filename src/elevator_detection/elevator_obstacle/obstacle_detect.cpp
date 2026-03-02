#include "obstacle_detect.hpp"

CartDetect::CartDetect(ros::NodeHandle &nodeHandle) : CartDetectServer(nodeHandle, "/elevatorAiDetectStart", boost::bind(&CartDetect::ElevatorObstacleDetect, this, _1), false)
{
  this->NodeHandle_ = nodeHandle;
  ImageDirPath_ = "/media/ssd/ai/debugpicture/cartdetect";
  FolderCheck(ImageDirPath_.c_str());
  DelCheckDir(ImageDirPath_);
  MakeDir(ImageDirPath_);

  std::cout << "Info, Waiting for the request to arrive ..." << std::endl;
}

CartDetect::~CartDetect()
{
  int ret = CartDetetctDeInit();
}

int CartDetect::CartDetetctInit()
{
  std::string RootPath = ros::package::getPath("elevator_detection");
  std::cout << "Info, RootPath : " << RootPath << std::endl;
  std::string TempStr;
  char ModelPath[256];

  if (NULL == PtrDetector_)
  {
    TempStr.clear();
    NodeHandle_.getParam("ModelPath", TempStr);
    sprintf(ModelPath, "%s/%s", RootPath.c_str(), TempStr.c_str());
    std::cout << " === model_path = " << ModelPath << std::endl;

    PtrDetector_ = new Detector(ModelPath, 2);
    ROS_INFO("=== Success, PtrDetector_ Init finished!");

    if (NULL == PtrDetector_)
    {
      ROS_ERROR("=== Error, ImortantObstacleInit PtrDetector_ failed!");
      return 0;
    }
  }

  if (NULL == PtrSubPubCallback_)
  {
    PtrSubPubCallback_ = new SubPubCallback(NodeHandle_);
    ROS_INFO("=== Success, PtrSubPubCallback_ Init finished!");

    if (NULL == PtrSubPubCallback_)
    {
      ROS_ERROR("=== Error, ImortantObstacleInit PtrSubPubCallback_ failed!");
      return 0;
    }
  }

  NodeHandle_.param("OpenDebugImage", OpenDebugImage_, false);
  std::cout << "=== Info, OpenDebugImage_ :" << OpenDebugImage_ << std::endl;

  ElevatorImagePub_ = NodeHandle_.advertise<sensor_msgs::Image>("/AiElevatorDebugImage", 10);

  return 1;
}

int CartDetect::CartDetetctDeInit()
{
  ResultSequence_.clear();
  if (NULL != PtrSubPubCallback_)
  {
    delete PtrSubPubCallback_;
    PtrSubPubCallback_ = NULL;
  }

  if (NULL != PtrDetector_)
  {
    delete PtrDetector_;
    PtrDetector_ = NULL;
  }

  if (NULL != PtrSubPubCallback_ || NULL != PtrDetector_)
  {
    ROS_ERROR_STREAM("=== Error, CartDetetctDeInit failed!");
    return 0;
  }

  std::cout << "Info, once request execution Finished, wiat next request to arrive ..." << std::endl;

  return 1;
}

int CartDetect::PubDegbugImage(cv::Mat &RgbImage, ros::Publisher &ElevatorImagePub_)
{
  cv_bridge::CvImage CvImg;
  CvImg.header.stamp = ros::Time::now();
  CvImg.encoding = "rgb8";

  CvImg.image = RgbImage;
  sensor_msgs::Image MsgsImage;
  CvImg.toImageMsg(MsgsImage);

  ElevatorImagePub_.publish(MsgsImage);
  return 1;
}

void CartDetect::ElevatorObstacleDetect(const ai_result_msgs::AiElevatorObstacleDetectGoalConstPtr &goal)
{
  int ret = 0;
  ros::Rate rate(10);
  ai_result_msgs::AiElevatorObstacleDetectFeedback feedback;
  ai_result_msgs::AiElevatorObstacleDetectResult result;

  CountId_ = 0;
  bool StartInit = true;

  while (ros::ok())
  {
    ros::spinOnce();
    rate.sleep();

    StartDetect_ = goal->start;
    ROS_INFO_STREAM("ElevatorObstacleDetect Goal:" << StartDetect_);
    if (false == StartDetect_)
    {
      printf("=== No ElevatorObstacleDetect Task Or Task Cancal, goal->start = %d.\n", StartDetect_);
      break;
    }

    CountId_++;

    // 每请求一次检测 DetectFrameNum_ 帧数后就释放掉一些资源
    if (CountId_ == (DetectFrameNum_ + 1))
    {
      CountId_ = 0;
      ret = CartDetetctDeInit();
      StartDetect_ = false;
      StartInit = true;
      return;
    }

    // 每次请求需要初始化检测和订阅器
    if (StartInit && StartDetect_)
    {
      ret = CartDetetctInit();
      if (ret <= 0)
      {
        ROS_INFO_STREAM("Error, CartDetetctInit Failed!");
        continue;
      }
      StartInit = false;
    }

    ret = PtrDetector_->DetectorWork(PtrSubPubCallback_->DeviceImage_);
    int ObjectNum = PtrDetector_->DetectRectResults_.size();
    if (ObjectNum >= 1)
    {
      ROS_INFO_STREAM("CountId_:" << CountId_ << ", Detect Num:" << ObjectNum);
      ResultSequence_.push_back(true);
      ret = CameraShowoffDebug();
    }
    else
    {
      ResultSequence_.push_back(false);
    }

    PtrSubPubCallback_->ImageCallbackFlag_ = true;
    std::cout << "[ElevatorObstacleObject] Detect Num:" << ObjectNum << std::endl;

    // 如果执行力指定DetectFrameNum_检测帧数，则需要计算最终的结果
    if (CountId_ == DetectFrameNum_)
    {
      int TrueCount = 0;
      int FalseCount = 0;
      for (auto Val : ResultSequence_)
      {
        if (Val)
        {
          TrueCount++;
        }
        else
        {
          FalseCount++;
        }
      }
      ROS_INFO_STREAM("[ElevatorObstacleObject] Elevator Obstacle Detect Result, Total:" << ResultSequence_.size() << ",True:" << TrueCount << ",False:" << FalseCount);

      if (TrueCount >= FalseCount)
      {
        result.is_blocked = true;
        ROS_INFO_STREAM("[ElevatorObstacleObject] ==== Elevator Obstacle Detect. Result: True====");
      }
      else
      {
        result.is_blocked = false;
        ROS_INFO_STREAM("[ElevatorObstacleObject] ==== Elevator Obstacle Detect. Result: False====");
      }

      feedback.success = true;
      CartDetectServer.publishFeedback(feedback);
      CartDetectServer.setPreempted(result);
    }
    else
    {
      feedback.success = false;
      CartDetectServer.publishFeedback(feedback);
    }

    if (CartDetectServer.isPreemptRequested())
    {
      CountId_ = 0;
      int ret = CartDetetctDeInit();
      printf("=== CartDetectServer task cancelled.\n");
      result.is_blocked = false;
      StartInit = true;
      CartDetectServer.setPreempted(result);
      return;
    }
  }

  return;
}

void CartDetect::Start()
{
  CartDetectServer.start();
}

int CartDetect::CameraShowoffDebug()
{
  char text[256];
  cv::Mat DebugImage = PtrSubPubCallback_->DeviceImage_.clone();

  for (auto &Val : PtrDetector_->DetectRectResults_)
  {
    sprintf(text, "%d:%.2f", Val.classNum, Val.score);
    putText(DebugImage, text, cv::Point(Val.xmin, Val.ymin + 15), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 0, 0), 1);
    rectangle(DebugImage, cv::Point(Val.xmin, Val.ymin), cv::Point(Val.xmax, Val.ymax), cv::Scalar(255, 0, 0), 1);
  }

  if (OpenDebugImage_)
  {
    int ret = PubDegbugImage(DebugImage, ElevatorImagePub_);
  }

  cv::cvtColor(DebugImage, DebugImage, cv::COLOR_RGB2BGR);
  cv::imwrite(ImageDirPath_ + std::to_string(CountId_) + "_pub.jpg", DebugImage);

  return 1;
}