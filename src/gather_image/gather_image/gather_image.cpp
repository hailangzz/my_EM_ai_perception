#include "gather_image.hpp"

DynamicImageSubscriber::DynamicImageSubscriber(int &GatherType_, ros::NodeHandle &nodeHandle) : nh_("~") {
    // nh_.param<std::string>("/camera_01/rgb/image_raw", default_topic_, "/default_topic");
    char TopicName[128];
    std::cout << "GatherType_:" << GatherType_ << std::endl;
    GetTopicName(GatherType_, TopicName);
    ImageSub_ = nh_.subscribe(TopicName, 5, &DynamicImageSubscriber::ImageCallback, this);
    OdomSub_ = nh_.subscribe("/odom", 5, &DynamicImageSubscriber::OdomCallback, this);
}

void DynamicImageSubscriber::OdomCallback(const nav_msgs::OdometryConstPtr &Odom)
{
  if (nullptr == Odom)
  {
    std::cout << "--- Error, OdomMsg Twist is nullptr" << std::endl;
    return;
  }
  Twist_ = Odom->twist.twist;

  return;
}

void DynamicImageSubscriber::GetTopicName(int &Gathertype, char* TopicName)
{
  if (0 == Gathertype)
  {
    sprintf(TopicName, "%s", "/default_topic");
  }
  else if (1 == Gathertype)
  {
    sprintf(TopicName, "%s", "/camera_01/rgb/image_raw");
  }
  else if (2 == Gathertype)
  {
    sprintf(TopicName, "%s", "/camera_02/rgb/image_raw");
  }
  else if (3 == Gathertype)
  {
    sprintf(TopicName, "%s", "/camera_03/rgb/image_raw");
  }
  else if (4 == Gathertype)
  {
    sprintf(TopicName, "%s", "/camera_04/rgb/image_raw");
  }
  else if (5 == Gathertype)
  {
    sprintf(TopicName, "%s", "/device_0/color/image_raw");
  }
  else if (6 == Gathertype)
  {
    sprintf(TopicName, "%s", "/device_1/color/image_raw");
  }
  else
  {
    sprintf(TopicName, "%s", "/error");
  }
  return;
}

Gather::Gather(ros::NodeHandle &nodeHandle) : Gatherserver(nodeHandle, "/gatherImageStart", boost::bind(&Gather::GatherImage, this, _1), false)
// Gather::Gather(ros::NodeHandle &nodeHandle)
{
  this->GatherNh_ = nodeHandle;
    // 验证是否存在, 否则创建
  const char *FolderPath = "/media/ssd/ai/gatherpicture/";
  int ret = FolderCheck(FolderPath);
  // DetectStartServer Gatherserver(GatherNh_, "/gatherImageStart", boost::bind(&Gather::GatherImage, _1, &Gatherserver), false);
}

Gather::~Gather()
{
}

std::string Gather::GetCurrentFormattedTime()
{
  // 获取当前系统时间
  std::time_t currentTime = std::time(nullptr);
  std::tm* localTime = std::localtime(&currentTime);

  // 提取年月日时分
  int year = localTime->tm_year + 1900;
  int month = localTime->tm_mon + 1;
  int day = localTime->tm_mday;
  int hour = localTime->tm_hour;
  int minute = localTime->tm_min;

  // 使用ostringstream构建字符串
  std::ostringstream oss;
  oss << std::setfill('0') << std::setw(4) << year << "_"
      << std::setw(2) << month << "_"
      << std::setw(2) << day << "_"
      << std::setw(2) << hour << "_"
      << std::setw(2) << minute << "_";

  // 返回格式化后的时间字符串
  return oss.str();
}

int Gather::SaveImage(cv::Mat &Image)
{
  std::string temp;
  int ret = GetSavePath(temp);
  if (1 == GatherNum_)
  {
    Date_ = GetCurrentFormattedTime();
  }
  temp = temp + Date_ + std::to_string(GatherNum_ + 1000000) + ".jpg";
  if (Image.empty())
  {
    return 0;
  }
  else
  {
    std::cout << "SavePath:" << temp << std::endl;
    cv::Mat rgbImage;
    cv::cvtColor(Image, rgbImage, cv::COLOR_BGR2RGB);
    cv::imwrite(temp, rgbImage);
  }
  return 1;
}

int Gather::GetSavePath(std::string &SavePath)
{
  if (0 == GatherType_)
  {
    SavePath = "Camera00_";
  }
  else if (1 == GatherType_)
  {
    SavePath = "Camera01_";
  }
  else if (2 == GatherType_)
  {
    SavePath = "Camera02_";
  }
  else if (3 == GatherType_)
  {
    SavePath = "Camera03_";
  }
  else if (4 == GatherType_)
  {
    SavePath = "Camera04_";
  }
  else if (5 == GatherType_)
  {
    SavePath = "Device01_";
  }
  else if (6 == GatherType_)
  {
    SavePath = "Device02_";
  }
  SavePath = "/media/ssd/ai/gatherpicture/"+ SavePath;
  return 1;
}

void DynamicImageSubscriber::ImageCallback(const sensor_msgs::ImageConstPtr& msg)
{
  if (nullptr == msg)
  {
    std::cout << "--- Error, img_msg is nullptr" << std::endl;
    return;
  }
  cv_bridge::CvImageConstPtr ImagePtr;
  try
  {
      ImagePtr = cv_bridge::toCvCopy(msg, "rgb8");
  }
  catch (cv_bridge::Exception &e)
  {
      printf("=== Error, cv_bridge exception: %s. \n", e.what());
      return;
  }
  if (SaveFlag_)
  {
    DynamicSubscriberImage_ = ImagePtr->image;
    std::cout<< "[GatherImage] Image.cols:"<<DynamicSubscriberImage_.cols<<" "<<DynamicSubscriberImage_.rows<<std::endl;
    SaveFlag_ = false;
  }
}

void DynamicImageSubscriber::UpdateSubscriber(const std::string& new_topic) {
    // 停止原有订阅器
    ImageSub_.shutdown();
    // 创建新的订阅器
    std::cout << "================ image_sub_ Switched ================" << std::endl;
    ImageSub_ = nh_.subscribe(new_topic, 1, &DynamicImageSubscriber::ImageCallback, this);
    ROS_INFO("Switched to topic: %s", new_topic.c_str());
}

void Gather::GatherImage(const ai_result_msgs::AiGatherImageGoalConstPtr &goal)
{
  ros::Rate rate(2);
  ai_result_msgs::AiGatherImageFeedback feedback;
  ai_result_msgs::AiGatherImageResult result;

  GatherNum_ = 0;
  ValidNum_ = 0;
  GatherType_ = 0;
  bool InitFlag = true;
  while (ros::ok())
  {
    ros::spinOnce();
    GatherType_ = goal->gather_type;
    std::cout << "GatherType:" << GatherType_ << std::endl; 
    
    if (0 == GatherType_)
    {
      printf("=== no gather task or task cancal, goal->GatherType = %d.\n", GatherType_);    
      break;
    }
    if (GatherType_ <= 6 && GatherType_ >=1 && InitFlag)
    {
      DynamicSubscriber_ = new DynamicImageSubscriber(GatherType_, GatherNh_);
      InitFlag = false;
    }

    // if (GatherType_ != GatherType_ && GatherType_ <= 6 && GatherType_ >=1)
    // {
    //   char TopicName[128];
    //   // DynamicSubscriber_ = new DynamicImageSubscriber(GatherType_, GatherNh_);
    //   DynamicSubscriber_->GetTopicName(GatherType_, TopicName);
    //   DynamicSubscriber_->UpdateSubscriber(TopicName);
    // }
    
    if (DynamicSubscriber_ == nullptr)
    {
      InitFlag = true;
      std::cout << "error dynamic_subscriber is null " << std::endl;
      continue;
    }
    else
    {
      if (0 == DynamicSubscriber_->Twist_.linear.x && 0 == DynamicSubscriber_->Twist_.linear.y && 0 == DynamicSubscriber_->Twist_.linear.z)
      {
        feedback.robot_move = false;
        printf("[GatherImage] ===Robot Not Nove, Image Gather Pause===\n");
      }
      else
      {
        feedback.robot_move = true;
        int ret = SaveImage(DynamicSubscriber_->DynamicSubscriberImage_);
        ValidNum_++;
      }
      GatherNum_++;
      DynamicSubscriber_->SaveFlag_ = true;
    }
    feedback.gather_num = GatherNum_;   
    feedback.valid_num = ValidNum_;

    Gatherserver.publishFeedback(feedback);

    if (Gatherserver.isPreemptRequested() || GatherNum_ == 20000)
    {
      delete DynamicSubscriber_;
      DynamicSubscriber_ = NULL;
      printf("=== Detection task cancelled.\n");
      result.gather_success = false;
      InitFlag = true;
      GatherType_ = 0;
      Gatherserver.setPreempted(result);
      return;
    }
    rate.sleep();
  }
}

void Gather::Start()
{
    Gatherserver.start();
}
