#include "compute_category.hpp"

ComputeCategory::ComputeCategory()
{
}

ComputeCategory::ComputeCategory(int CameraId, ros::NodeHandle &NodeHandle) : NodeHandle_("~")
{
  this->CameraId_ = CameraId;
  this->NodeHandle_ = NodeHandle;
  int ret = ComputeCategoryInit();
  ImageDirPath_ = "/media/ssd/ai/debugpicture";
  // 创建文件夹、删除历史存储文件、创建存图文件夹
  FolderCheck(ImageDirPath_.c_str());
  DelCheckDir(ImageDirPath_);
  MakeDir(ImageDirPath_);
}

ComputeCategory::~ComputeCategory()
{
  int ret = ComputeCategoryDeInit();
}

int ComputeCategory::CameraInfoKInit()
{
  if (0 == pSubPubCallback_->fx_)
  {
    ROS_INFO_STREAM("Use Camera K In Config.");
    return 0;
  }
  else
  {
    pPoseTransition_->cam1_K.at<double>(0, 0) = pSubPubCallback_->fx_;
    pPoseTransition_->cam1_K.at<double>(0, 2) = pSubPubCallback_->cx_;
    pPoseTransition_->cam1_K.at<double>(1, 1) = pSubPubCallback_->fy_;
    pPoseTransition_->cam1_K.at<double>(1, 2) = pSubPubCallback_->cy_;
    ROS_INFO_STREAM("Use Camera K In CameraInfo.");
  }
  return 1;
}

int ComputeCategory::ComputeCategoryInit()
{
  if (NULL == pSubPubCallback_)
  {
    pSubPubCallback_ = new SubPubCallback(CameraId_, NodeHandle_);
    ROS_INFO_STREAM("=== Success, pSubPubCallback_ Init finished!");
  }

  if (NULL == pObjectInfo_)
  {
    pObjectInfo_ = new ObjectInfo(CameraId_, NodeHandle_);
    std::cout << "=== Success, pObjectInfo_ Init finished!" << std::endl;
  }

  if (NULL == pPoseTransition_)
  {
    pPoseTransition_ = new PoseTransition(CameraId_, NodeHandle_);
    ROS_INFO_STREAM("=== Success, pPoseTransition_ Init finished!");
  }

  // 相机内参初始化
  int ret = CameraInfoKInit();

  if (NULL == pSubPubCallback_ || NULL == pObjectInfo_ || NULL == pPoseTransition_)
  {
    MODULE_STATUS_SET(ERROR_GARBAGE_PATROL_COMPUTE_CATEGORY, true);
    ROS_ERROR_STREAM("=== Error, ComputeCategoryInit failed!");
    return 0;
  }
  else
  {
    ROS_INFO_STREAM("=== Success, ComputeCategoryInit success.");
  }

  NodeHandle_.param("ObjectHeightThres", ObjectHeightThres_, 0.025);
  std::cout << "ObjectHeightThres_: " << ObjectHeightThres_ << std::endl;

  NodeHandle_.param("ObjectLengthThres_", ObjectLengthThres_, 30);
  std::cout << "ObjectLengthThres_: " << ObjectLengthThres_ << std::endl;

  NodeHandle_.param("ObjectWidthThres_", ObjectWidthThres_, 30);
  std::cout << "ObjectWidthThres_: " << ObjectWidthThres_ << std::endl;

  NodeHandle_.param("save_frequency", SaveFrequency_, 5);
  std::cout << "SaveFrequency_: " << SaveFrequency_ << std::endl;

  NodeHandle_.param("AntiShakeMaintainNum", AntiShakeMaintainNum_, 3);
  std::cout << "AntiShakeMaintainNum_: " << AntiShakeMaintainNum_ << std::endl;

  NodeHandle_.getParam("HistoryGarbage", HistoryGarbage_);
  std::cout << "HistoryGarbage: " << HistoryGarbage_ << std::endl;

  NodeHandle_.getParam("RobotMove", RobotMove_);
  std::cout << "RobotMove: " << RobotMove_ << std::endl;

  NodeHandle_.getParam("UseClassfily", UseClassfily);
  std::cout << "UseClassfily: " << UseClassfily << std::endl;

  NodeHandle_.getParam("DBSaveResult", DBSaveResult_);
  std::cout << "DBSaveResult_: " << DBSaveResult_ << std::endl;

  NodeHandle_.param("PubToPlatform", PubToPlatform_, false);

  ImportantAreaRect_.xmin = 15;
  ImportantAreaRect_.ymin = 15;
  ImportantAreaRect_.xmax = 625;
  ImportantAreaRect_.ymax = 400;

  return 1;
}

int ComputeCategory::ComputeCategoryDeInit()
{
  if (NULL != pSubPubCallback_)
  {
    delete pSubPubCallback_;
    pSubPubCallback_ = NULL;
  }

  if (NULL != pObjectInfo_)
  {
    delete pObjectInfo_;
    pObjectInfo_ = NULL;
  }

  if (NULL != pPoseTransition_)
  {
    delete pPoseTransition_;
    pPoseTransition_ = NULL;
  }

  if (NULL != pSubPubCallback_ || NULL != pObjectInfo_ || NULL != pPoseTransition_)
  {
    ROS_ERROR_STREAM("=== Error, ComputeCategoryDeInit failed!");
    MODULE_STATUS_SET(ERROR_GARBAGE_PATROL_COMPUTE_CATEGORY, true);
    return 0;
  }
  return 1;
}

int ComputeCategory::GetDetectResult()
{
  memset(&ValueRect, 0, sizeof(DetectionRect));

  RectResultValidQueue_.clear();
  int ObjextNum = 0;
  // 回调图像
  if (pSubPubCallback_->InterActiveMsgsFlag_)
  {
    std::cout << "==== INFO, No MsgSynchronizer! ====" << std::endl;
    return 0;
  }

  if (1 == CameraId_)
  {
    if (pSubPubCallback_->ImageCallback() <= 0)
    {
      ROS_ERROR_STREAM("=== Error, RosImage2CvImage failed!");
      pSubPubCallback_->InterActiveMsgsFlag_ = true;
      return 0;
    }
  }

  int ret = EnvironmentalIdentification();
  if (0 == ret)
  {
    pSubPubCallback_->InterActiveMsgsFlag_ = true;
    return 0;
  }

  if (0 == pSubPubCallback_->DBImage_.rows || 0 == pSubPubCallback_->DBImage_.cols)
  {
    return 0;
  }
  ObjextNum = pObjectInfo_->WorkGetObjectNum(pSubPubCallback_->DBImage_);

  if (pSubPubCallback_->PoseCallback() <= 0)
  {
    std::cout << "=== Error, PoseCallback failed! " << std::endl;
    pSubPubCallback_->InterActiveMsgsFlag_ = true;
    return 0;
  }

  if (ObjextNum >= 1)
  {
    if (pSubPubCallback_->PointsCloudCallback() <= 0)
    {
      std::cout << "=== Error, RosCloud2PclCloud failed! " << std::endl;
      pSubPubCallback_->InterActiveMsgsFlag_ = true;
      return 0;
    }
  }

  if (ObjextNum >= 1)
  {
    for (auto val : pObjectInfo_->RectResult_)
    {
      if (val.ymax > ImportantAreaRect_.ymax)
      {
        continue;
      }
      if ((val.xmin < ImportantAreaRect_.xmin || val.xmax > ImportantAreaRect_.xmax) && MinIou(val.xmin, val.ymin, val.xmax, val.ymax, ImportantAreaRect_.xmin, ImportantAreaRect_.ymin, ImportantAreaRect_.xmax, ImportantAreaRect_.ymax) < 0.7)
      {
        continue;
      }
      else
      {
        RectResultValidQueue_.push_back(val);
      }
    }
  }
  // 点云、位姿更新完了, 可以回调获取下一个消息了
  pSubPubCallback_->InterActiveMsgsFlag_ = true;
  return RectResultValidQueue_.size();
}

int ComputeCategory::GetClassifyResult(DetectionRect &DetectRect, float &ClassifyScore_, bool solid)
{
  cv::Rect roi;
  roi.x = DetectRect.xmin - (DetectRect.xmax - DetectRect.xmin) * 0.1 > 0 ? int(DetectRect.xmin - (DetectRect.xmax - DetectRect.xmin) * 0.1) : 0;
  roi.y = DetectRect.ymin - (DetectRect.ymax - DetectRect.ymin) * 0.1 > 0 ? int(DetectRect.ymin - (DetectRect.ymax - DetectRect.ymin) * 0.1) : 0;
  roi.width = DetectRect.xmax + (DetectRect.xmax - DetectRect.xmin) * 0.1 < pSubPubCallback_->DBImage_.cols ? int((DetectRect.xmax - DetectRect.xmin) * 1.2) : pSubPubCallback_->DBImage_.cols - 1 - roi.x;
  roi.height = DetectRect.ymax + (DetectRect.ymax - DetectRect.ymin) * 0.1 < pSubPubCallback_->DBImage_.rows ? int((DetectRect.ymax - DetectRect.ymin) * 1.2) : pSubPubCallback_->DBImage_.rows - 1 - roi.y;

  std::vector<float> classifyResult;

  // true 执行固体分类 false 执行液体分类
  int ret = 0;
  if (solid)
  {
    ret = pObjectInfo_->classifierWork(pSubPubCallback_->DBImage_, pObjectInfo_->SolidPclassifier_, roi, classifyResult);
  }
  else
  {
    ret = pObjectInfo_->classifierWork(pSubPubCallback_->DBImage_, pObjectInfo_->LiquidPclassifier_, roi, classifyResult);
  }

  if (ret <= 0)
  {
    ROS_INFO_STREAM("Error, Classifier Work Failed!");
    ClassifyScore_ = 0;
    return -1;
  }

  int label_index = -2;
  float score = 0.0;

  for (int i = 0; i < classifyResult.size(); i += 2)
  {
    if (classifyResult[i + 1] > score)
    {
      label_index = int(classifyResult[i]);
      score = classifyResult[i + 1];
    }
  }
  ClassifyScore_ = score;

  return label_index;
}

int ComputeCategory::ComputeDistanceWidthHeightByImage(float &ObjectDistance, float &ObjectLength, float &ObjectWidth)
{
  float xmin = float(ValueRect.xmin);
  float ymin = float(ValueRect.ymin);
  float xmax = float(ValueRect.xmax);
  float ymax = float(ValueRect.ymax);

  if (480 == pObjectInfo_->img_height)
  {
    ObjectDistance = -0.000000680412534 * (ymax * ymax * ymax) + 0.000888827698 * (ymax * ymax) - 0.501760681 * ymax + 117.749809; // 相机高度52cm

    float temp = -0.000244107744 * (ObjectDistance * ObjectDistance * ObjectDistance) + 0.0472871573 * (ObjectDistance * ObjectDistance) - 3.87652718 * ObjectDistance + 234.896825;
    ObjectLength = 21.0 / temp * float(xmax - xmin); // 用A4纸的短边测试的参数

    temp = -0.000000680412534 * (ymin * ymin * ymin) + 0.000888827698 * (ymin * ymin) - 0.501760681 * ymin + 117.749809; // 相机高度52cm
    ObjectWidth = temp - ObjectDistance;
  }
  else
  {
    ObjectDistance = -0.0000021106949 * (ymax * ymax * ymax) + 0.00163331228 * (ymax * ymax) - 0.61000125 * ymax + 120.839358; // 相机高度52cm

    float temp = -0.000125000000 * (ObjectDistance * ObjectDistance * ObjectDistance) + 0.0367857143 * (ObjectDistance * ObjectDistance) - 4.36428571 * ObjectDistance + 326.400000;
    ObjectLength = 29.7 / temp * float(xmax - xmin);

    temp = -0.0000021106949 * (ymin * ymin * ymin) + 0.00163331228 * (ymin * ymin) - 0.61000125 * ymin + 120.839358; // 相机高度52cm
    ObjectWidth = temp - ObjectDistance;
  }
  return 1;
}

// 计算垃圾位置
int ComputeCategory::GetObjectMapPoseByCloud()
{
  int ret = pPoseTransition_->ProcessPoseTransition(ValueRect, pSubPubCallback_->RT_base_link_to_map_);
  if (ret <= 0)
  {
    std::cout << "[GarbageDetect] === Warn, No Valid Point Cloud Data !" << std::endl;
  }
  return ret;
}

// 计算垃圾高度
float ComputeCategory::GetObjectHeightByCloud(DetectionRect InRect, int ObjCategory, float ObjWidth)
{
  int ret = 0;

  // 若类别是线束则对宽（水平）方向扩10cm
  if (WIRE == ObjCategory)
  {
    DetectionRect WireRect;
    float ScaleFactor = (ObjWidth + 10.0) / ObjWidth;
    float NewXmin = (InRect.xmin + InRect.xmax) / 2.0 - (InRect.xmax - InRect.xmin) / 2.0 * ScaleFactor;
    float NewXmax = (InRect.xmin + InRect.xmax) / 2.0 + (InRect.xmax - InRect.xmin) / 2.0 * ScaleFactor;
    WireRect.xmin = (NewXmin >= 0) ? int(NewXmin) : 0;
    WireRect.xmax = (NewXmax <= pSubPubCallback_->DBImage_.cols) ? int(NewXmax) : pSubPubCallback_->DBImage_.cols;

    WireRect.ymin = InRect.ymin;
    WireRect.ymax = InRect.ymax;

    ret = pPoseTransition_->ComputeObjectHeightByCloud(WireRect);
  }
  else
  {
    ret = pPoseTransition_->ComputeObjectHeightByCloud(InRect);
  }

  if (ret <= 0)
  {
    std::cout << "Error ComputeObjectHeightByCloud Is Zero!" << std::endl;
  }
  return pPoseTransition_->object_height_;
}

float ComputeCategory::IOU(DetectionRect &Rect1, DetectionRect &Rect2)
{
  int maxX = (Rect1.xmin > Rect2.xmin) ? Rect1.xmin : Rect2.xmin;
  int maxY = (Rect1.ymin > Rect2.ymin) ? Rect1.ymin : Rect2.ymin;
  int minX = (Rect1.xmax > Rect2.xmax) ? Rect2.xmax : Rect1.xmax;
  int minY = (Rect1.ymax > Rect2.ymax) ? Rect2.ymax : Rect1.ymax;

  maxX = ((minX - maxX) > 0) ? (minX - maxX) : 0;
  maxY = ((minY - maxY) > 0) ? (minY - maxY) : 0;

  float iou = maxX * maxY;
  float area1 = (Rect1.xmax - Rect1.xmin) * (Rect1.ymax - Rect1.ymin);
  float area2 = (Rect2.xmax - Rect2.xmin) * (Rect2.ymax - Rect2.ymin);
  iou = iou / (area1 + area2 - iou + 0.005);

  return iou;
}

int ComputeCategory::Vote()
{
  // 对于队列的第一次防抖，先传入四帧空数据
  FrameAttribute Temp = {0};
  float DistacneTemp = 0;
  if (1 == CameraId_)
  {
    DistacneTemp = 0.1;
  }

  while (FrameAttributeQuene_.size() < (AntiShakeMaintainNum_ - 1))
  {
    FrameAttributeQuene_.push_back(Temp);
  }

  // 当前帧每个目标
  for (int i = 0; i < FrameAttribute_.ObjAttQuene.size(); i++)
  {
    ObjectAttribute CurrentObject = FrameAttribute_.ObjAttQuene[i];

    // 检测时没有获取高度和忽略的垃圾不用参与投票
    // if (0 == CurrentObject.ObjectCategory || 1 == CurrentObject.Step)
    if (0 == CurrentObject.ObjectCategory || 0 == CurrentObject.PointCloud.size())
    {
      continue;
    }
    bool Flag = true;
    int Count = 1;
    // 历史帧
    for (int j = 0; j < FrameAttributeQuene_.size() && Flag == true; j++)
    {
      Temp = FrameAttributeQuene_[j];
      // 历史帧每个目标
      for (int k = 0; k < FrameAttributeQuene_[j].ObjAttQuene.size() && Flag == true; k++)
      {
        ObjectAttribute HisObject = FrameAttributeQuene_[j].ObjAttQuene[k];
        float distacne = 0.0;
        distacne = std::sqrt(std::pow((CurrentObject.Position.x() - HisObject.Position.x()), 2) + std::pow((CurrentObject.Position.y() - HisObject.Position.y()), 2));
        if (distacne < DistacneTemp && CurrentObject.ObjectCategory == HisObject.ObjectCategory)
        {
          Count += 1;
          if (Count >= int(AntiShakeMaintainNum_ / 2.0) + 1)
          {
            CosmapPoint ObjectTemp = {0};
            ObjectTemp.x = CurrentObject.Position.x();
            ObjectTemp.y = CurrentObject.Position.y();
            ObjectTemp.l = CurrentObject.ObjectLength;
            ObjectTemp.w = CurrentObject.ObjectWidth;
            ObjectTemp.DetectRect = CurrentObject.DetectResult;
            ObjectTemp.objectCategory = CurrentObject.ObjectCategory;

            PubFrameMultObject_.push_back(ObjectTemp);
            Flag = false;
          }
          break;
        }
      }
    }
  }
  FrameAttributeQuene_.push_back(FrameAttribute_);
  FrameAttributeQuene_.erase(FrameAttributeQuene_.begin());
  return 1;
}

// 判断机器人位置是否改变
int ComputeCategory::ComputerRobotIsMove()
{
  float DisX = RobotPoseX - pSubPubCallback_->RT_base_link_to_map_(0, 3);
  float DisY = RobotPoseY - pSubPubCallback_->RT_base_link_to_map_(1, 3);

  if (std::sqrt(std::pow(DisX, 2) + std::pow(DisY, 2)) < 0.01)
  {
    RobotPoseX = pSubPubCallback_->RT_base_link_to_map_(0, 3);
    RobotPoseY = pSubPubCallback_->RT_base_link_to_map_(1, 3);
    return 0;
  }
  RobotPoseX = pSubPubCallback_->RT_base_link_to_map_(0, 3);
  RobotPoseY = pSubPubCallback_->RT_base_link_to_map_(1, 3);
  return 1;
}

int ComputeCategory::EnvironmentalIdentification()
{
  if (100 == DarkRecogQueue_.size())
  {
    EnvironmentalQueneTrueCount_ = std::count(DarkRecogQueue_.begin(), DarkRecogQueue_.end(), true);
    EnvironmentalQueneFalseCount_ = DarkRecogQueue_.size() - EnvironmentalQueneTrueCount_;
  }

  if (DarkRecogQueue_.size() > 100)
  {
    DarkRecogQueue_.erase(DarkRecogQueue_.begin());
  }

  Mean_.clear();
  Stddev_.clear();
  cv::Scalar Mean;
  cv::Scalar Stddev;
  cv::Mat RoiImage;
  cv::Mat GrayImage;

  int count = 0;
  bool Dark = false;
  for (int i = 0; i < CheckRects_.size(); i++)
  {
    // cv::Mat RoiImage = pSubPubCallback_->DBImage_(CheckRects_[FrameAttribute_.FrameId % 4]);
    RoiImage = pSubPubCallback_->DBImage_(CheckRects_[i]).clone();
    cv::cvtColor(RoiImage, GrayImage, cv::COLOR_BGR2GRAY);
    cv::meanStdDev(RoiImage, Mean, Stddev);
    Mean_.push_back(Mean[0]);
    Stddev_.push_back(Stddev[0]);
    // 图像均值小于30，方差小于10 认定为dark
    if (Mean[0] <= 30 & Stddev_[0] <= 10)
    {
      count += 1;
    }
    if (count >= 4)
    {
      DarkCount_ += 1;
      std::cout << "Dark Environment, Donot Execute Garbage Detect" << std::endl;
      EnvironmentalQueneTrueCount_ = (EnvironmentalQueneTrueCount_ >= 100) ? EnvironmentalQueneTrueCount_ : EnvironmentalQueneTrueCount_ += 1;
      EnvironmentalQueneFalseCount_ = (EnvironmentalQueneFalseCount_ <= 0) ? EnvironmentalQueneFalseCount_ : EnvironmentalQueneFalseCount_ -= 1;
      DarkRecogQueue_.push_back(true);
      Dark = true;

      if (1 == DarkCount_ % 100)
      {
        // ROS_INFO_STREAM("Dark Environment, Donot Execute Garbage Detect");
        if (1 == DarkCount_ % 1800)
        {
          cv::imwrite(ImageDirPath_ + "/" + "Camera0" + std::to_string(CameraId_) + "_" + stamp() + "dark.jpg", pSubPubCallback_->DBImage_);
        }
      }
    }
  }

  if (!Dark)
  {
    EnvironmentalQueneFalseCount_ = EnvironmentalQueneFalseCount_ >= 100 ? EnvironmentalQueneFalseCount_ : EnvironmentalQueneFalseCount_ += 1;
    EnvironmentalQueneTrueCount_ = EnvironmentalQueneTrueCount_ <= 0 ? EnvironmentalQueneTrueCount_ : EnvironmentalQueneTrueCount_ -= 1;
    DarkRecogQueue_.push_back(false);
  }

  // std::cout << "DarkRecogQueue_.size():" << DarkRecogQueue_.size() << "TrueCount:"<<EnvironmentalQueneTrueCount_<<"FalseCount:" << EnvironmentalQueneFalseCount_ << std::endl;

  if (100 <= DarkRecogQueue_.size() && EnvironmentalQueneTrueCount_ >= EnvironmentalQueneFalseCount_)
  {
    // std::cout << "Current Envir is: Dark" << std::endl;
    return 0;
  }
  // std::cout << "Current Envir is: Light" << std::endl;
  return 1;
}

int ComputeCategory::JudgePixelIsLight()
{
  PixelRGB_ = pSubPubCallback_->DBImage_.at<cv::Vec3b>((ValueRect.ymax + ValueRect.ymin) / 2, (ValueRect.xmax + ValueRect.xmin) / 2);
  if (PixelRGB_[0] > 230 && PixelRGB_[1] > 230 && PixelRGB_[2] > 230)
  {
    return 1;
  }
  return 0;
}

int ComputeCategory::GetPossitionByImage(DetectionRect &DetectResult)
{
  float InputX = (DetectResult.xmin + DetectResult.xmax) / 2;
  float InputY = (DetectResult.ymin + DetectResult.ymax) / 2;

  float Fx = 456.1639099121094, Fy = 456.1639099121094;
  float Ui = 324.1278991699219, Vi = 247.71176147460938;

  float CameraHeight = 0.535;
  float Theta = -0.907571;

  float XDistance = (Fy * CameraHeight * (Ui - InputX)) / (Fx * (Vi - InputY) * cos(Theta) + Fx * Fy * sin(Theta));
  float YDistance = (CameraHeight * ((Vi - InputY) * sin(Theta) - Fy * cos(Theta))) / ((Vi - InputY) * cos(Theta) + Fy * sin(Theta));

  int ret = pPoseTransition_->DBProcessPose(XDistance, YDistance, pSubPubCallback_->RT_base_link_to_map_);

  return 1;
}

int ComputeCategory::GarbageChangeByCleanType(int CleanType, int &ObjectCategory)
{
  // 0:巡逻清洁;1:洗地;2:扫地;3:拖地;4:吸尘;5:推尘;
  if (CleanType == WASH_FLOOR || CleanType == STANDBY)
  {
  }
  else if (CleanType == SCRUB_FLOOR)
  {
    if (3 == ObjectCategory)
    {
      if (AiConvert_)
      {
        ObjectCategory = 2;
      }
      else
      {
        ObjectCategory = 0;
      }
      return 1;
    }
    // 扫地模式下垃圾不主动发送
    if (1 == ObjectCategory)
    {
      ObjectCategory = 0;
    }
    std::cout << "!!! CleanType == Sweep, Liquid Garbage Change To Uncleanable." << std::endl;
  }
  else if (CleanType == MOP_FLOOR)
  {
    if (1 == ObjectCategory)
    {
      if (AiConvert_)
      {
        ObjectCategory = 2;
      }
      else
      {
        ObjectCategory = 0;
      }
      return 1;
    }
    // 拖地模式下液体不主动发送
    if (3 == ObjectCategory)
    {
      ObjectCategory = 0;
    }
    std::cout << "!!! CleanType == Mopping, Cleanable Garbage Change To Uncleanable." << std::endl;
  }
  else if (CleanType == SUCK_DUST || CleanType == DUST_CRUSH)
  {
    if (1 == ObjectCategory || 3 == ObjectCategory)
    {
      ObjectCategory = 2;
      return 1;
    }
    std::cout << "!!! CleanType == SUCK_DUST, DUST_CRUSH Cleanable Garbage And Liquid Change To Uncleanable." << std::endl;
  }
  else
  {
    std::cout << "Error Clean Mode." << std::endl;
  }
  return 0;
}

int ComputeCategory::ComputeCategoryWork(int &CleanType, bool &AiConvert)
{
  AiConvert_ = AiConvert;
  // 当前帧检测和发布
  FrameMultObject_.clear();
  PubFrameMultObject_.clear();

  FrameAttribute_.FrameId = pObjectInfo_->frame_index;
  FrameAttribute_.CameraId = CameraId_;
  FrameAttribute_.ObjAttQuene.clear();
  FrameAttribute_.HaveGarbage = false;
  FrameAttribute_.HaveObstacle = false;
  FrameAttribute_.FrameMultObstaclePointCloud.clear();
  FrameAttribute_.FrameMultGarbagePointCloud.clear();
  FrameAttribute_.DetectNum = 0;
  FrameAttribute_.ValidNum = 0;
  FrameAttribute_.GarbageNum = 0;
  FrameAttribute_.ObstacleNum = 0;
  FrameAttribute_.CleanlinessScore = 0;
  FrameAttribute_.RobotMove = true;

  // 获取检测目标个数
  if (GetDetectResult() <= 0)
  {
    return 0;
  }

  FrameAttribute_.DetectNum = pObjectInfo_->RectResult_.size();
  FrameAttribute_.ValidNum = RectResultValidQueue_.size();
  FrameAttribute_.CleanlinessScore = float(RectResultValidQueue_.size()) + 0.5 * pObjectInfo_->RectResult_.size();

  // 校验机器人odom位置是否变化(和上帧相比移动距离小于2cm)
  if (!RobotMove_)
  {
    if (ComputerRobotIsMove() >= 0)
    {
      FrameAttribute_.RobotMove = false;
    }
  }

  FrameAttribute_.RobotPoseX = pSubPubCallback_->RT_base_link_to_map_(0, 3);
  FrameAttribute_.RobotPoseY = pSubPubCallback_->RT_base_link_to_map_(1, 3);
  FrameAttribute_.Speed = pSubPubCallback_->Twist_;

  // 点云逆变换
  if (RectResultValidQueue_.size() >= 1)
  {
    if (pPoseTransition_->DownSamplingCloudPointToImage(pSubPubCallback_->pcl_cloud_raw_) <= 0)
    {
      std::cout << "=== Error, DownSamplingCloudPointToImage input is error." << std::endl;
      return 0;
    }
  }

  for (int i = 0; i < RectResultValidQueue_.size() && i < 5; i++)
  {
    ObjectAttribute ObjAtt;
    memset(&ValueRect, 0, sizeof(DetectionRect));
    int ClassifyId = -1;
    float ClassifyScore = 0;
    float ObjectWidth = 0;
    float ObjectLength = 0;
    float ObjectDistance = 0;
    ValueRect.ClassId = 0;

    ValueRect = RectResultValidQueue_[i];

    ObjAtt.Classify = false;
    ObjAtt.Step = 0;
    ObjAtt.Upload = false;
    ObjAtt.ObjectHeight = 0;
    ObjAtt.PointCloud.clear();

    // 0:RESERVENONE, 1:CLEANABLE, 2:UNCLEANABLE, 3:LIQUID, 4:WIRE, 5:PAPER, 6:NOPROCESS, 7:UNKNOW

    if (RESERVENONE == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = RESERVENONE;
      ObjAtt.ObjectCategory = RESERVENONE;
    }
    else if (CLEANABLE == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = CLEANABLE;
      ObjAtt.ObjectCategory = CLEANABLE;
    }
    else if (UNCLEANABLE == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = UNCLEANABLE;
      ObjAtt.ObjectCategory = UNCLEANABLE;
    }
    else if (LIQUID == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = LIQUID;
      ObjAtt.ObjectCategory = LIQUID;
    }
    else if (WIRE == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = WIRE;
      ObjAtt.ObjectCategory = WIRE;
    }
    else if (NOPROCESS == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = NOPROCESS;
      ObjAtt.ObjectCategory = NOPROCESS;
    }
    else if (UNKNOW == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = UNKNOW;
      ObjAtt.ObjectCategory = UNKNOW;
    }
    else if (PAPER == ValueRect.ClassId)
    {
      ObjAtt.CurrentCategory = PAPER;
      ObjAtt.ObjectCategory = PAPER;
    }
    std::cout << "Detect ObjectCategory:" << ObjAtt.ObjectCategory << std::endl;

    ObjAtt.DetectResult = ValueRect;

    // 获取位置
    if (GetObjectMapPoseByCloud() <= 0)
    {
      ObjAtt.PointCloudPosition << 0.0, 0.0, 0.0, 0.0;
      ObjAtt.Step = 1;
      ObjAtt.ObjectCategory = NOPROCESS;
    }
    else
    {
      ObjAtt.PointCloudPosition = pPoseTransition_->position_map_cloud_;
    }

    // 平面假设的位置
    int ret = GetPossitionByImage(ObjAtt.DetectResult);

    ObjAtt.Position = pPoseTransition_->PositionMapDB_;

    // 通过图像计算目标的长、宽
    if (ComputeDistanceWidthHeightByImage(ObjectDistance, ObjectLength, ObjectWidth) <= 0)
    {
      ObjAtt.ObjectCategory = NOPROCESS;
    }

    ObjAtt.ObjectDistance = ObjectDistance;
    ObjAtt.ObjectLength = ObjectLength;
    ObjAtt.ObjectWidth = ObjectWidth;

    if (WIRE == ObjAtt.ObjectCategory) // 如果是线则长度宽度小于12cm 10cm的线不处理
    {
      if (ObjAtt.ObjectLength < 12 && ObjAtt.ObjectWidth < 10)
      {
        ObjAtt.ObjectCategory = NOPROCESS;
        ObjAtt.Step = 2;
      }
    }
    else if (LIQUID == ObjAtt.ObjectCategory) // 长小于7cm、宽度小于6cm的液体不处理
    {
      if (ObjAtt.ObjectLength <= 7 && ObjAtt.ObjectWidth <= 6)
      {
        ObjAtt.ObjectCategory = NOPROCESS;
        ObjAtt.Step = 2;
      }
    }

    // 获取高度
    if (ObjAtt.ObjectCategory != NOPROCESS && ObjAtt.ObjectCategory != UNKNOW)
    {
      // 通过点云计算目标高度
      if (1 == ObjAtt.Step)
      {
        // 不处理
      }
      else
      {
        ObjAtt.ObjectHeight = GetObjectHeightByCloud(ObjAtt.DetectResult, ObjAtt.ObjectCategory, ObjAtt.ObjectWidth);
        ObjAtt.PointCloud = pPoseTransition_->ObjectPointCloud_;

        // 不可扫的垃圾要又一定高度,高度小于阈值则认定不是不可扫垃圾,不处理
        if (ObjAtt.ObjectCategory == UNCLEANABLE)
        {
          if (ObjAtt.ObjectHeight < ObjectHeightThres_)
          {
            ObjAtt.ObjectCategory = NOPROCESS;
          }
        }

        if (ObjAtt.ObjectHeight > ObjectHeightThres_)
        {
          ObjAtt.Step = 3;
          ObjAtt.ObjectCategory = UNCLEANABLE;
          ObjAtt.Upload = true;
        }

        // 高度大于0.1米的垃圾ai不处理, 线不使用高度限制
        if (ObjAtt.ObjectHeight > 0.1 && ObjAtt.ObjectCategory != WIRE)
        {
          ObjAtt.Step = 4;
          ObjAtt.ObjectCategory = NOPROCESS;
          ObjAtt.Upload = true;
        }
      }
    }

    // 大的当做忽略, 但是需要上传
    if ((ObjAtt.ObjectLength > ObjectLengthThres_ || ObjAtt.ObjectWidth > ObjectWidthThres_) && (ObjAtt.ObjectCategory == CLEANABLE))
    {
      ObjAtt.Step = 5;
      // 大的可扫不处理，垃圾上报。
      ObjAtt.Upload = true;
      ObjAtt.ObjectCategory = NOPROCESS;
    }

    // 处理灯光和纸的误检测逻辑(中心点像素大于230,且高度小于3cm)
    if (ObjAtt.ObjectCategory == PAPER && (1 == JudgePixelIsLight() || ObjAtt.ObjectHeight <= 0.03))
    {
      ObjAtt.ObjectCategory = NOPROCESS;
      ObjAtt.Step = 7;
    }
    ObjAtt.PixelRGB = PixelRGB_;

    if (pObjectInfo_->UseSolidClassifier_ && (ObjAtt.ObjectCategory == PAPER || ObjAtt.ObjectCategory == WIRE) && ObjAtt.DetectResult.score < 0.85)
    {
      int ret = GetClassifyResult(ObjAtt.DetectResult, ClassifyScore, true);
      if (ret < 0)
      {
        std::cout << "=== Error, Get Solid Classify Result failed! " << std::endl;
        // ObjAtt.ObjectCategory = NOPROCESS;
        ObjAtt.Step = 14;
      }
      else
      {
        ObjAtt.Classify = true;
      }

      ObjAtt.ClassifyRect = pObjectInfo_->ClassifyRect;
      // 分类类别、分数
      ObjAtt.ClassifyResult = ret;
      ObjAtt.ClassifyScore = ClassifyScore;

      std::cout << "Classfy Output:" << ObjAtt.ClassifyResult << " Score:" << ObjAtt.ClassifyScore << std::endl;

      if (ObjAtt.ClassifyResult == CLASSIFY_WIRE)
      {
        if (ObjAtt.ObjectCategory == WIRE)
        {
          ObjAtt.ObjectCategory = WIRE;
        }
        else
        {
          ObjAtt.ObjectCategory = NOPROCESS;
          ObjAtt.Step = 15;
        }
      }

      if (ObjAtt.ClassifyResult == CLASSIFY_PAPER)
      {
        if (ObjAtt.ObjectCategory == PAPER)
        {
          ObjAtt.ObjectCategory = PAPER;
        }
        else
        {
          ObjAtt.ObjectCategory = NOPROCESS;
          ObjAtt.Step = 16;
        }
      }

      if (ObjAtt.ClassifyResult == CLASSIFY_OTHERS)
      {
        ObjAtt.ObjectCategory = NOPROCESS;
        ObjAtt.Step = 17;
      }
    }
    // 高度小于2cm的纸团当做可扫垃圾处理
    if (PAPER == ObjAtt.ObjectCategory)
    {
      if (ObjAtt.ObjectHeight <= 0.02)
      {
        ObjAtt.ObjectCategory = CLEANABLE;
        ObjAtt.Step = 18;
      }
    }

    if (CLEANABLE == ObjAtt.ObjectCategory)
    {
      ObjAtt.ObjectCategory = 1;
    }
    else if (UNCLEANABLE == ObjAtt.ObjectCategory || WIRE == ObjAtt.ObjectCategory || PAPER == ObjAtt.ObjectCategory)
    {
      ObjAtt.ObjectCategory = 2;
    }
    else if (LIQUID == ObjAtt.ObjectCategory)
    {
      ObjAtt.ObjectCategory = 3;
    }
    else if (NOPROCESS == ObjAtt.ObjectCategory)
    {
      ObjAtt.ObjectCategory = 0;
    }

    // 清洁模式改变垃圾类型
    ret = GarbageChangeByCleanType(CleanType, ObjAtt.ObjectCategory);
    if (ret)
    {
      ObjAtt.Step = 19;
    }

    if (1 == ObjAtt.ObjectCategory || 3 == ObjAtt.ObjectCategory)
    {
      FrameAttribute_.HaveGarbage = true;
    }
    else if (2 == ObjAtt.ObjectCategory)
    {
      FrameAttribute_.HaveObstacle = true;
    }

    FrameAttribute_.ObjAttQuene.push_back(ObjAtt);

    if (ObjAtt.ObjectCategory == 0 && ObjAtt.CurrentCategory > 0)
    {
      ROS_INFO_STREAM("Ori CurrentCategory:" << ObjAtt.CurrentCategory << " ObjAtt Step:" << ObjAtt.Step);
    }
  }

  // 如果有垃圾则投票
  if (FrameAttribute_.HaveGarbage || FrameAttribute_.HaveObstacle)
  {
    int ret = Vote();
  }

  //  归纳垃圾和障碍物点云，统计
  int GarbageNumTemp = 0;
  int ObstacleNumTemp = 0;
  for (auto val : FrameAttribute_.ObjAttQuene)
  {
    if (1 == val.ObjectCategory || 3 == val.ObjectCategory)
    {
      GarbageNumTemp++;
      FrameAttribute_.HaveGarbage = true;
      FrameAttribute_.FrameMultGarbagePointCloud = FrameAttribute_.FrameMultGarbagePointCloud + val.PointCloud;
    }
    if (2 == val.ObjectCategory)
    {
      ObstacleNumTemp++;
      FrameAttribute_.HaveObstacle = true;
      FrameAttribute_.FrameMultObstaclePointCloud = FrameAttribute_.FrameMultObstaclePointCloud + val.PointCloud;
    }
  }
  FrameAttribute_.GarbageNum = GarbageNumTemp;
  FrameAttribute_.ObstacleNum = ObstacleNumTemp;

  // 防抖函数后的策略为判断逻辑，可扫垃圾需要创建可清扫历史信息热点图
  if (PubFrameMultObject_.size() >= 1)
  {
    for (auto val : PubFrameMultObject_)
    {
      if (HistoryQueue_.size() >= 30)
      {
        HistoryQueue_.erase(HistoryQueue_.begin());
      }
      HistoryQueue_.push_back(val);
    }
  }
  return 1;
}

int ComputeCategory::DBCameraShowoffDebug(bool SaveKeyframe, std::vector<CosmapPoint> PubFrameMultObjectAfter_, int CleanType, bool AiConvert)
{
  cv::Mat image_result = pSubPubCallback_->DBImage_.clone();
  cv::cvtColor(image_result, image_result, cv::COLOR_RGB2BGR);
  // 存储原图
  if (SaveKeyframe)
  {
    cv::imwrite(ImageDirPath_ + "/" + "Camera0" + std::to_string(CameraId_) + "_" + stamp() + "_ori.jpg", image_result);
  }

  char text[256];

  sprintf(text, "FId:%d, CleanType:%d, AiConvert:%d", FrameAttribute_.FrameId, CleanType, AiConvert);
  putText(image_result, text, cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "DN:%d,VN:%d,GN:%d,PN:%d", FrameAttribute_.DetectNum, FrameAttribute_.ValidNum, FrameAttribute_.GarbageNum, FrameAttribute_.ObstacleNum);
  putText(image_result, text, cv::Point(20, 45), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "HG:%d,HO:%d", FrameAttribute_.HaveGarbage, FrameAttribute_.HaveObstacle);
  putText(image_result, text, cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "ClScore:%.2f", FrameAttribute_.CleanlinessScore);
  putText(image_result, text, cv::Point(20, 75), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "RobotMove:%d", FrameAttribute_.RobotMove);
  putText(image_result, text, cv::Point(20, 90), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "RobotPoseX:%.2f,RobotPoseY:%.2f", FrameAttribute_.RobotPoseX, FrameAttribute_.RobotPoseY);
  putText(image_result, text, cv::Point(20, 105), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  sprintf(text, "SpeedXYZ:%.2f, %.2f, %.2f", FrameAttribute_.Speed.linear.x, FrameAttribute_.Speed.linear.y, FrameAttribute_.Speed.linear.z);
  putText(image_result, text, cv::Point(20, 120), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0));

  // 像素均值和方差
  for (int i = 0; i < Mean_.size(); i++)
  {
    sprintf(text, "Mean:%.1f", Mean_[i]);
    putText(image_result, text, cv::Point(20 + i * 50, 135), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(42, 42, 165));
  }
  for (int i = 0; i < Stddev_.size(); i++)
  {
    sprintf(text, "Stddev:%.1f", Stddev_[i]);
    putText(image_result, text, cv::Point(20 + i * 50, 150), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(42, 42, 165));
  }

  sprintf(text, "DM:%d, %d, %d", pObjectInfo_->PtrGetModelPath_->DetectModelVaild_, pObjectInfo_->PtrGetModelPath_->SolidClassifierValid_, pObjectInfo_->PtrGetModelPath_->LiquidClassifierValid_);
  putText(image_result, text, cv::Point(20, 165), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(42, 42, 165));

  int x1 = 0, y1 = 0, x2 = 0, y2 = 0;
  // 所有的检测结果
  for (int i = 0; i < pObjectInfo_->RectResult_.size() && i < 10; i++)
  {
    DetectionRect *DetResult = &(pObjectInfo_->RectResult_[i]);

    x1 = DetResult->xmin;
    y1 = DetResult->ymin;
    x2 = DetResult->xmax;
    y2 = DetResult->ymax;

    sprintf(text, "%d:%.2f", DetResult->ClassId, DetResult->score);
    rectangle(image_result, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(255, 0, 255), 1);
    putText(image_result, text, cv::Point(x1, y1 + 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 0));
  }

  // 重要区域约束框
  rectangle(image_result, cv::Point(ImportantAreaRect_.xmin, ImportantAreaRect_.ymin), cv::Point(ImportantAreaRect_.xmax, ImportantAreaRect_.ymax), cv::Scalar(0, 255, 255), 1);

  for (int j = 0; j < FrameAttribute_.ObjAttQuene.size() && j < 3; j++)
  {
    ObjectAttribute Val = FrameAttribute_.ObjAttQuene[j];
    line(image_result, cv::Point(Val.DetectResult.xmin, Val.DetectResult.ymin), cv::Point(10 + j * 150, 300), cv::Scalar(0, 0, 0), 1);

    sprintf(text, "CC:%d, OC:%d", Val.CurrentCategory, Val.ObjectCategory);
    putText(image_result, text, cv::Point(20 + j * 150, 300), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "H:%.4f, D:%.2f", Val.ObjectHeight, Val.ObjectDistance);
    putText(image_result, text, cv::Point(20 + j * 150, 315), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "L:%.2f, W:%.2f", Val.ObjectLength, Val.ObjectWidth);
    putText(image_result, text, cv::Point(20 + j * 150, 330), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "BGR:%d, %d, %d", Val.PixelRGB[0], Val.PixelRGB[1], Val.PixelRGB[2]);
    putText(image_result, text, cv::Point(20 + j * 150, 345), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "Es:%.2f, %.2f", float(Val.Position.x()), float(Val.Position.y()));
    putText(image_result, text, cv::Point(20 + j * 150, 360), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "Pos:%.2f, %.2f", float(Val.PointCloudPosition.x()), float(Val.PointCloudPosition.y()));
    putText(image_result, text, cv::Point(20 + j * 150, 375), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    sprintf(text, "Step:%d", Val.Step);
    putText(image_result, text, cv::Point(20 + j * 150, 390), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

    if (Val.Classify)
    { // 类别、评分、Id

      char *TempName = ShowName(Val.ClassifyResult);
      sprintf(text, "Cls:%s,Score:%.2f", TempName, Val.ClassifyScore);
      delete[] TempName;
      putText(image_result, text, cv::Point(20 + j * 150, 405), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(42, 42, 165));

      rectangle(image_result, cv::Point(Val.ClassifyRect.xmin, Val.ClassifyRect.ymin), cv::Point(Val.ClassifyRect.xmax, Val.ClassifyRect.ymax), cv::Scalar(255, 0, 0), 1);
    }
  }

  for (int num = 0; num < FrameAttributeQuene_.size(); num++)
  {
    char temp[256];
    memset(&temp, 0, sizeof(temp));
    for (auto Val : FrameAttributeQuene_[num].ObjAttQuene)
    {
      sprintf(text, "FD-%d:%.2f,%.2f,%d; ", num, Val.Position.x(), Val.Position.y(), Val.ObjectCategory);
      strcat(temp, text);
    }
    putText(image_result, temp, cv::Point(20, 420 + num * 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(173, 216, 230));
  }

  if (SaveKeyframe)
  {
    for (int k = 0; k < PubFrameMultObjectAfter_.size(); k++)
    {
      sprintf(text, "PubAndPose:%d,%.2f,%.2f", PubFrameMultObjectAfter_[k].objectCategory, PubFrameMultObjectAfter_[k].x, PubFrameMultObjectAfter_[k].y);
      putText(image_result, text, cv::Point(10 + k * 200, 10), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0));
    }
  }

  if (SaveKeyframe)
  {
    cv::imwrite(ImageDirPath_ + "/" + "Camera0" + std::to_string(CameraId_) + "_" + stamp() + "_pub.jpg", image_result);
  }
  else
  {
    cv::imwrite(ImageDirPath_ + "/" + "Camera0" + std::to_string(CameraId_) + "_" + stamp() + ".jpg", image_result);
  }

  return 1;
}