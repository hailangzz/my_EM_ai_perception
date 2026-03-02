#include "pub_garbage_state.hpp"

GarbageState::GarbageState()
{
}

GarbageState::~GarbageState()
{
}

GarbageState::GarbageState(ros::NodeHandle &nodeHandle) : NodeHandle_("~")
{
  this->NodeHandle_ = nodeHandle;
}

// 室内固体液体多垃圾发布
int GarbageState::MultPubGarbagePoseToBehaviorTree(ComputeCategory *pComputeCategory, DetectResultData &pDetectResultData, std::mutex &mutex_lock)
{
  // 如果pub线程上一帧有数据则当前检测线程先等待50ms
  if (pDetectResultData.have_object)
  {
    usleep(50 * 1000);
  }
  mutex_lock.lock();
  geometry_msgs::PoseStamped object_pose;
  AIObject SingleGarabgePose;

  pDetectResultData.objects.clear();
  pDetectResultData.frame_id = pComputeCategory->pObjectInfo_->frame_index;

  if (PubFrameMultObjectAfter_.empty())
  {
    pDetectResultData.have_object = false;
    pDetectResultData.objects.clear();
  }
  else
  {
    CosmapPoint FrameSingleObject;
    pDetectResultData.have_object = true;

    for (int i = 0; i < PubFrameMultObjectAfter_.size(); i++)
    {
      memset(&FrameSingleObject, 0, sizeof(FrameSingleObject));
      FrameSingleObject = PubFrameMultObjectAfter_[i];
      object_pose.header.frame_id = "map";
      object_pose.header.stamp = ros::Time::now();
      object_pose.pose.position.x = FrameSingleObject.x;
      object_pose.pose.position.y = FrameSingleObject.y;
      object_pose.pose.position.z = 0;
      object_pose.pose.orientation = pComputeCategory->pSubPubCallback_->PoseCovMsg_->pose.pose.orientation;

      SingleGarabgePose.pose = object_pose;

      SingleGarabgePose.length = FrameSingleObject.l / 100;
      SingleGarabgePose.width = FrameSingleObject.w / 100;

      if (1 == FrameSingleObject.objectCategory)
      {
        SingleGarabgePose.label = "solid";
      }
      else if (2 == FrameSingleObject.objectCategory)
      {
        SingleGarabgePose.label = "obstacle";
      }
      else if (3 == FrameSingleObject.objectCategory)
      {
        SingleGarabgePose.label = "liquid";
      }
      pDetectResultData.objects.push_back(SingleGarabgePose);
    }
  }
  mutex_lock.unlock();
  return 1;
}

int GarbageState::ComputeRepateObject(ComputeCategory *pComputeCategory)
{
  while (HistoricalPubObject_.size() > 20)
  {
    mutex_lock_.lock();
    HistoricalPubObject_.erase(HistoricalPubObject_.begin());
    mutex_lock_.unlock();
  }

  float Distacne = 0;
  int TimeInterval = 0;
  PubFrameMultObjectAfter_.clear();
  CosmapPoint Temp = {0};
  bool RepeatObject = false;

  for (int i = 0; i < pComputeCategory->PubFrameMultObject_.size(); i++)
  {
    RepeatObject = false;
    Temp = pComputeCategory->PubFrameMultObject_[i];
    Temp.id = FrameCount_;

    for (int j = 0; j < HistoricalPubObject_.size(); j++)
    {
      Distacne = std::sqrt(std::pow((Temp.x - HistoricalPubObject_[j].x), 2) + std::pow((Temp.y - HistoricalPubObject_[j].y), 2));
      TimeInterval = Temp.id - HistoricalPubObject_[j].id;
      if (Distacne < 0.2)
      {
        if (2 == Temp.objectCategory)
        {
          // 障碍物5s内只发送1次
          if (TimeInterval <= 50)
          {
            std::cout << "=== Camera01 Current Num:" << i + 1 << " Object Is Repeat Object" << std::endl;
            RepeatObject = true;
            break;
          }
        }
        else if (1 == Temp.objectCategory || 3 == Temp.objectCategory)
        {
          std::cout << "=== Camera01 Current Num:" << i + 1 << " Object Is Repeat Object" << std::endl;
          RepeatObject = true;
          break;
        }
      }
    }
    if (!RepeatObject)
    {
      PubFrameMultObjectAfter_.push_back(Temp);
      // ROS_INFO_STREAM("Caculate Object Cls And Pose:" << Temp.objectCategory << " x:" << Temp.x << " y:" << Temp.y);
      HistoricalPubObject_.push_back(Temp);
    }
  }
  return 1;
}

int GarbageState::EliminateRepaetObjectByDistance(ComputeCategory *pComputeCategory)
{
  float RobotPoseX = pComputeCategory->pSubPubCallback_->RT_base_link_to_map_(0, 3);
  float RobotPoseY = pComputeCategory->pSubPubCallback_->RT_base_link_to_map_(1, 3);

  auto DistanceCheck = [&RobotPoseX, &RobotPoseY](const CosmapPoint &P)
  {
    return (std::sqrt(std::pow((RobotPoseX - P.x), 2) + std::pow((RobotPoseY - P.y), 2))) > 2.0;
  };
  HistoricalPubObject_.erase(std::remove_if(HistoricalPubObject_.begin(), HistoricalPubObject_.end(), DistanceCheck), HistoricalPubObject_.end());

  return 1;
}

int GarbageState::PrintPubGarbage(ComputeCategory *pComputeCategory)
{
  int Temp = 0;
  for (int i = 0; i < PubFrameMultObjectAfter_.size(); i++)
  {
    Temp = PubFrameMultObjectAfter_[i].objectCategory;
    if (1 == Temp)
    {
      PubC_++;
    }
    else if (2 == Temp)
    {
      PubUC_++;
    }
    else if (3 == Temp)
    {
      PubL_++;
    }
  }
  std::cout << "Camera0" << pComputeCategory->CameraId_ << " Pub Garbage Num is:" << PubC_ + PubL_ + PubUC_ << ", C:" << PubC_ << ", L:" << PubL_ << ", UC:" << PubUC_ << std::endl;
  return 1;
}

int GarbageState::SoftwareRequestStart(ComputeCategory *pComputeCategory, int &CleanType, bool &DetectStart)
{
  // 软件请求启动,  如果没有启动或者巡检结束需要释放资源
  if (CleanType < 0)
  {
    std::cout << "No garbage patrol task ! CleanType:" << CleanType << std::endl;
    return 0;
  }

  if (false == DetectStart && CleanType >= 0)
  {
    if (NULL == pComputeCategory->pSubPubCallback_ && NULL == pComputeCategory->pObjectInfo_ && NULL == pComputeCategory->pPoseTransition_)
    {
      int ret = pComputeCategory->ComputeCategoryInit();
      if (ret > 0)
      {
        std::cout << "=== garbage patrol start!" << std::endl;
      }
      DetectStart = true;  // 开始工作
    }
    else
    {
      if (NULL != pComputeCategory->pSubPubCallback_ && NULL != pComputeCategory->pObjectInfo_ && NULL != pComputeCategory->pPoseTransition_)
      {
        DetectStart = true;  // 开始工作
      }
      else
      {
        std::cout << "=== garbage patrol task start failed!" << std::endl;
        return 0;
      }
    }
  }
  return 1;
}

int GarbageState::GarbageStateWork(ComputeCategory *pComputeCategory, int &CleanType, bool &AiConvert, bool &DetectStart, DetectResultData &pDetectResultData, std::mutex &mutex_lock)
{
  int ret = 0;

  // 判断上传功能存图文件夹是否存在，不存在则创建
  const char *FolderPath = "/home/robot/resource/picture/";
  ret = FolderCheck(FolderPath);

  std::cout << "=======Camera01 GarbageStateWork Start ..." << std::endl;
  ros::Rate loop_rate(10);
  usleep(50 * 1000);  // 休眠 50 ms

  NodeHandle_.getParam("OpenAiAssistant", AiAssistant_);

  while (ros::ok())
  {
    FrameCount_ += 1;

    ros::spinOnce();
    loop_rate.sleep();

    // 软件请求启动巡检, 若没有请求启动则不进行检测和后续操作
    if (0 == SoftwareRequestStart(pComputeCategory, CleanType, DetectStart))
    {
      continue;
    }
    // unsigned long long t1 = GetMicroSecond();
    // ROS_INFO_STREAM("Ros Start Time:" << ros::Time::now());

    // 使用距离函数更新历史目标队列
    int ret = EliminateRepaetObjectByDistance(pComputeCategory);

    if (5 == FrameCount_ % 600)
    {
      ROS_INFO_STREAM("The Garbage Detect Task Is In Progress.CleanType:" << CleanType << ".AiConvert:" << AiConvert);
    }

    // 计算出垃圾类别
    ret = pComputeCategory->ComputeCategoryWork(CleanType, AiConvert);

    if (ret == 0)
    {
      continue;
    }

    ret = ComputeRepateObject(pComputeCategory);

    // 打印垃圾发布情况
    ret = PrintPubGarbage(pComputeCategory);

    // 多目标发1,3垃圾
    if (1 == AiAssistant_)
    {
      ret = MultPubGarbagePoseToBehaviorTree(pComputeCategory, pDetectResultData, mutex_lock);
      // 将障碍物点云发布给ogm, 只发布一次 todo 只发当前判断成功的点云
      for (auto Val : PubFrameMultObjectAfter_)
      {
        if (2 == Val.objectCategory)
        {
          pComputeCategory->pSubPubCallback_->PubPointCloud(pComputeCategory->FrameAttribute_.FrameMultObstaclePointCloud, pComputeCategory->pSubPubCallback_->PointCloudMsg_->header, pComputeCategory->pSubPubCallback_->obstacle_point_cloud_);
        }
        if (1 == Val.objectCategory || 3 == Val.objectCategory)
        {
          pComputeCategory->pSubPubCallback_->PubPointCloud(pComputeCategory->FrameAttribute_.FrameMultGarbagePointCloud, pComputeCategory->pSubPubCallback_->PointCloudMsg_->header, pComputeCategory->pSubPubCallback_->garbage_point_cloud_);
        }
      }

      // 巡检模式才会发给平台
      if (pComputeCategory->PubToPlatform_ && 0 == CleanType)
      {
        // 多目标垃圾发送到平台
        ret = MultPubGarbageToPlatform(pComputeCategory);
      }
    }      

    // 调试保存图像函数
    if (pComputeCategory->DBSaveResult_)
    {
      if ((FrameCount_ % pComputeCategory->SaveFrequency_ == 1) && (pComputeCategory->pObjectInfo_->RectResult_.size() >= 1))
      {
        // 如果是false，则不会使用PubFrameMultObjectAfter_
        int ret = pComputeCategory->DBCameraShowoffDebug(false, PubFrameMultObjectAfter_, CleanType, AiConvert);
      }
    }

    // 存图函数
    if (PubFrameMultObjectAfter_.size() > 0)
    {
      int ret = pComputeCategory->DBCameraShowoffDebug(true, PubFrameMultObjectAfter_, CleanType, AiConvert);
    }

    // unsigned long long t2 = GetMicroSecond();
    // std::cout << "Camera01 time:" << t2 - t1 << std::endl;
    // ROS_INFO_STREAM("Ros End Time:" << ros::Time::now());
  }
  return 1;
}

int GarbageState::MultPubGarbageToPlatform(ComputeCategory *pComputeCategory)
{
  if (PubFrameMultObjectAfter_.size() > 0)
  {
    int ret = pComputeCategory->pSubPubCallback_->PubGarbagePoseToPlatform(PubFrameMultObjectAfter_);
  }
  return 1;
}