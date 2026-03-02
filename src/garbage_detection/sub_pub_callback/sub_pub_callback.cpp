#include "sub_pub_callback.hpp"

SubPubCallback::SubPubCallback()
{
  std::cout << "------ SubPubCallback constructor! ------" << std::endl;
}

SubPubCallback::SubPubCallback(int &cameraId, ros::NodeHandle &nodeHandle) : GNodeHandle_("~")
{
  this->CameraId_ = cameraId;
  this->GNodeHandle_ = nodeHandle;

  int ret = SubPubCallbackInit();
  ret = MsgSynchronizer();

  if (ret > 0)
  {
    std::cout << "---Success, Garbage Detect SubPubCallback Carmera0" << CameraId_ << "work success!" << std::endl;
  }
  else
  {
    std::cout << "---Error, Garbage Detect SubPubCallback Carmera0" << CameraId_ << "work failed!" << std::endl;
  }
}

SubPubCallback::~SubPubCallback()
{
  std::cout << "------ SubPubCallback Destructor! ------" << std::endl;
}

int SubPubCallback::ImageCallback()
{
  if (nullptr == InterActiveMsgs_.Image)
  {
    std::cout << "---Error, ImagePointPoseCallback color_image is nullptr!" << std::endl;
    return 0;
  }
  else
  {
    cv_bridge::CvImageConstPtr image_ptr;
    try
    {
      image_ptr = cv_bridge::toCvCopy(InterActiveMsgs_.Image, "rgb8");
    }
    catch (cv_bridge::Exception &e)
    {
      printf("=== Error, cv_bridge exception: %s. \n", e.what());
      return 0;
    }
    DBImage_ = image_ptr->image;
  }
  return 1;
}

int SubPubCallback::PointsCloudCallback()
{
  if (nullptr == InterActiveMsgs_.PointCloud)
  {
    std::cout << "--- Error, pointcloud size is : " << InterActiveMsgs_.PointCloud->data.size() << std::endl;
    return 0;
  }
  else
  {
    PointCloudMsg_ = InterActiveMsgs_.PointCloud;
    pcl::fromROSMsg(*(InterActiveMsgs_.PointCloud), pcl_cloud_raw_);
  }
  return 1;
}

int SubPubCallback::PoseCallback()
{
  if (nullptr == InterActiveMsgs_.Pose)
  {
    std::cout << "--- Error, PoseSub_ is nullptr" << std::endl;
    return 0;
  }
  else
  {
    PoseCovMsg_ = InterActiveMsgs_.Pose;
    tf::poseMsgToEigen(InterActiveMsgs_.Pose->pose.pose, RT_base_link_to_map_);
  }
  return 1;
}

void SubPubCallback::OdomCallback(const nav_msgs::OdometryConstPtr &Odom)
{
  if (nullptr == Odom)
  {
    std::cout << "--- Error, OdomMsg Twist is nullptr" << std::endl;

    return;
  }
  Twist_ = Odom->twist.twist;
  return;
}

void SubPubCallback::CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& CameraInfo)
{

  if (nullptr == CameraInfo)
  {
    std::cout << "--- Error, CameraInfo is nullptr" << std::endl;
    return;
  }
  // 提取相机内参
  fx_ = CameraInfo->K[0];  // 焦点在K数组的第一个元素
  fy_ = CameraInfo->K[4];  // 焦点在K数组的第五个元素
  cx_ = CameraInfo->K[2];  // 主点在K数组的第三个元素
  cy_ = CameraInfo->K[5];  // 主点在K数组的第六个元素
  return;
}

int SubPubCallback::MsgSynchronizer()
{
  // 非水平相机订阅图像、深度图、位置、Odom；水平相机（2号相机）订阅图像、Laser、位置
  ImgCloudPoseSyncPolicy_.reset(new message_filters::Synchronizer<ImgCloudPoseSyncPolicy>(ImgCloudPoseSyncPolicy(bufferSize), ImageSub_, PointCloudSub_, PoseSub_));
  ImgCloudPoseSyncPolicy_->registerCallback(boost::bind(&SubPubCallback::CameraDBCallback, this, _1, _2, _3));
  return 1;
}

void SubPubCallback::CameraDBCallback(const sensor_msgs::ImageConstPtr &ImageSub_,
                                      const sensor_msgs::PointCloud2ConstPtr &PointCloudSub_,
                                      const geometry_msgs::PoseWithCovarianceStampedConstPtr &PoseSub_)
{
  if (nullptr == ImageSub_)
  {
    std::cout << "---Error, ImagePointPoseCallback color_image is nullptr!" << std::endl;
    return;
  }

  if (nullptr == PointCloudSub_)
  {
    std::cout << "---Error, ImagePointPoseCallback point_cloud is nullptr!" << std::endl;
    return;
  }

  if (nullptr == PoseSub_)
  {
    std::cout << "---Error, ImagePointPoseCallback pose_cov_msg is nullptr!" << std::endl;
    return;
  }

  // 指示回调的消息是否需要更新(确保图像、点云、位姿是同一个状态的)
  if (InterActiveMsgsFlag_)
  {
    InterActiveMsgs_.Image = ImageSub_;
    InterActiveMsgs_.PointCloud = PointCloudSub_;
    InterActiveMsgs_.Pose = PoseSub_;
    InterActiveMsgsFlag_ = false;
  }
}

int SubPubCallback::SubPubCallbackInit()
{
  char temps[128];

  if (1 == CameraId_)
  {
    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/camera_0%d/rgb/image_raw", CameraId_);
    ImageSub_.subscribe(GNodeHandle_, temps, bufferSize);
    // ImageSub_ = GNodeHandle_.subscribe<sensor_msgs::Image>(temps, bufferSize, &SubPubCallback::ImageCallback, this);

    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/camera_0%d/depth/points", CameraId_);
    PointCloudSub_.subscribe(GNodeHandle_, temps, bufferSize);
    // PointCloudSub_ = GNodeHandle_.subscribe<sensor_msgs::PointCloud2>(temps, bufferSize, &SubPubCallback::PointsCloudCallback, this);
  }

  memset(temps, '\0', sizeof(temps));
  sprintf(temps, "/pose_with_cov");
  PoseSub_.subscribe(GNodeHandle_, temps, bufferSize);

  memset(temps, '\0', sizeof(temps));
  sprintf(temps, "/odom");
  OdomSub_ = GNodeHandle_.subscribe<nav_msgs::Odometry>(temps, bufferSize, &SubPubCallback::OdomCallback, this);

  CameraInfoSub_ = GNodeHandle_.subscribe<sensor_msgs::CameraInfo>("/camera_01/rgb/camera_info", bufferSize, &SubPubCallback::CameraInfoCallback, this);

  // 发布障碍物点云给ogm
  obstacle_point_cloud_ = GNodeHandle_.advertise<sensor_msgs::PointCloud2>("/obstacle_point_cloud", bufferSize);

  // 垃圾点云给ogm
  garbage_point_cloud_ = GNodeHandle_.advertise<sensor_msgs::PointCloud2>("/garbage_point_cloud", bufferSize);

  // 发布可清扫与不可清扫垃圾位置坐标给软件平台
  pose_pub_ = GNodeHandle_.advertise<ai_result_msgs::AiCleanMsg>("/AiCleanMsgPub", bufferSize);

  return 1;
}

int SubPubCallback::PubGarbagePoseToPlatform(const std::vector<CosmapPoint> &PubObjectToPlatform)
{
  while (HistoryObjectToPlatform_.size() > 50)
  {
    HistoryObjectToPlatform_.erase(HistoryObjectToPlatform_.begin());
  }

  if (PubObjectToPlatform.size() <= 0)
  {
    ROS_INFO_STREAM("Error, PubObjectToPlatform Size Error!");
    return 0;
  }

  float MapX;
  float MapY;
  DetectionRect TempRect;
  std::stringstream StrStream;

  ai_result_msgs::AiCleanMsg GarabgePose;
  geometry_msgs::PoseStamped ObjectPose;
  GarabgePose.time.data = ros::Time::now();
  bool Flag = true;
  cv::Mat image_result = DBImage_.clone();
  for (int i = 0; i < PubObjectToPlatform.size(); i++)
  {
    CosmapPoint Temp = PubObjectToPlatform[i];

    // 时间在60s之内，距离在20cm内的目标的图片只发一次
    for (auto Val : HistoryObjectToPlatform_)
    {
      float Distacne = std::sqrt(std::pow((Temp.x - Val.x), 2) + std::pow((Temp.y - Val.y), 2));

      if ((Temp.id - Val.id) <= 600 && Distacne <= 0.2)
      {
        std::cout << "==============Same object in 600s and 0.2m ===============" << std::endl;
        Flag = false;
        break;
      }
    }

    if (Flag)
    {
      HistoryObjectToPlatform_.push_back(Temp);
    }

    ObjectPose.header.frame_id = "map";
    ObjectPose.header.stamp = ros::Time::now();
    ObjectPose.pose.position.x = Temp.x;
    ObjectPose.pose.position.y = Temp.y;
    ObjectPose.pose.position.z = 0;
    ObjectPose.pose.orientation = PoseCovMsg_->pose.pose.orientation;
    GarabgePose.pose.push_back(ObjectPose);

    if (1 == Temp.objectCategory)
    {
      GarabgePose.type.push_back("solid");
      GarabgePose.is_clean.push_back(true);
    }
    else if (2 == Temp.objectCategory)
    {
      GarabgePose.type.push_back("uncleanable");
      GarabgePose.is_clean.push_back(false);
    }
    else if (3 == Temp.objectCategory)
    {
      GarabgePose.type.push_back("liquid");
      GarabgePose.is_clean.push_back(true);
    }
    else
    {
      GarabgePose.type.push_back("unknow");
      GarabgePose.is_clean.push_back(false);
    }
    TempRect = Temp.DetectRect;
    MapX = Temp.x;
    MapY = Temp.y;
    rectangle(image_result, cv::Point(Temp.DetectRect.xmin, Temp.DetectRect.ymin), cv::Point(Temp.DetectRect.xmax, Temp.DetectRect.ymax), cv::Scalar(0, 255, 255), 1);
  }

  if (Flag)
  {
    StrStream << "_pos_xy_" << MapX << "_" << MapY << "_rect_xyxy_" << TempRect.xmin << "_" << TempRect.ymin << "_" << TempRect.xmax << "_" << TempRect.ymax;
    std::string image_name = stamp() + StrStream.str();
    GarabgePose.photo_uuid = image_name;

    ROS_INFO_STREAM("PubGarbagePoseToPlatform ImageName: " << image_name);
    cv::cvtColor(image_result, image_result, cv::COLOR_RGB2BGR);
    cv::imwrite("/home/robot/resource/picture/" + image_name + ".jpg", image_result);
    pose_pub_.publish(GarabgePose);
  }
  return 1;
}

void SubPubCallback::PubPointCloud(const pcl::PointCloud<pcl::PointXYZ> &cloud_in, const std_msgs::Header &header, ros::Publisher &point_Pub)
{
  sensor_msgs::PointCloud2 msg_cloud;
  pcl::toROSMsg(cloud_in, msg_cloud);
  msg_cloud.header = header;
  point_Pub.publish(msg_cloud);
}
