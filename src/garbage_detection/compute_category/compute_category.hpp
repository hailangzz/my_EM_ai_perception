#ifndef _COMPUTE_CATEGORY_
#define _COMPUTE_CATEGORY_

#include <iostream>
#include <opencv2/highgui.hpp>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/time.h>

#include "classifier.hpp"
#include "detection.hpp"
#include "postprocess.hpp"

#include "common_struct.hpp"
#include "common_util.hpp"
#include "detect_info.hpp"
#include "pose_transition.hpp"
#include "sub_pub_callback.hpp"

class ComputeCategory
{
public:
  ComputeCategory();
  ComputeCategory(int camera_id, ros::NodeHandle &nodeHandle);
  ~ComputeCategory();

  // 初始化函数
  int ComputeCategoryInit();

  // 反初始化函数
  int ComputeCategoryDeInit();

  // 获取检测结果
  int GetDetectResult();

  // 获取分类结果
  int GetClassifyResult(DetectionRect &DetectRect, float &ClassifyScore_, bool mode);

  // 获取分类结果(使用的是大可扫、小不可扫的模型)
  int GetClassifyResult(bool LargeObject);

  // 通过点云计算目标位姿态
  int GetObjectMapPoseByCloud();

  // 通过点云计算目标高度
  float GetObjectHeightByCloud(DetectionRect InRect, int ObjCategory, float ObjWidth);

  // 通过图像计算目标的宽高
  int ComputeDistanceWidthHeightByImage(float &ObjectDistance, float &ObjectLength, float &ObjectWidth);

  // 发给软件或规控前计算是否是重复目标(只计算可清扫垃圾和液体)
  int ComputeRepateObject();

  // 类别防抖函数
  int CategoryAntiShake();

  // 计算IOU函数
  float IOU(DetectionRect &Rect1, DetectionRect &Rect2);

  // 计算垃圾类别work函数
  int ComputeCategoryWork(int &CleanType, bool &AiConvert);

  // 检测结果分类结果保存图像可视化调试函数
  int DBCameraShowoffDebug(bool SaveKeyframe, std::vector<CosmapPoint> PubFrameMultObjectAfter_, int CleanType, bool AiConvert);

  // ai辅助功能转换类别
  int GarbageChangeByCleanType(int CleanType, int &ObjectCategory);

  // 判断机器人是否移动
  int ComputerRobotIsMove();

  // 大白相机根据像素坐标计算map坐标
  int GetPossitionByImage(DetectionRect &DetectResult);

  int Vote();

  int JudgePixelIsLight();

  int EnvironmentalIdentification();

  int CameraInfoKInit();

public:
  // 相机 id
  int CameraId_ = 0;
  // 节点
  ros::NodeHandle NodeHandle_;

public:
  // 彩图、深度图、位姿回调函数
  SubPubCallback *pSubPubCallback_ = NULL;
  // 目标检测
  ObjectInfo *pObjectInfo_ = NULL;
  // tf 转换
  PoseTransition *pPoseTransition_ = NULL;

public:
  // debug 图片路径
  std::string ImageDirPath_;

  // 存储当前处理的垃圾目标
  DetectionRect ValueRect = {0};

  // 存储图像目标中心点像素值
  cv::Vec3b PixelRGB_;

  // 防抖帧数
  int AntiShakeMaintainNum_ = 0;

  // 当前目标类别防抖中出现的帧数
  int AntiShakeRectAppearNum_ = 0;

  // 检测到目标宽或高小于阈值则不进行处理(单位:像素)
  int RectWidthHeightThres_ = 16;

  // 类别队列
  FrameAttribute FrameAttribute_ = {0};

  // 记录机器人位置
  float RobotPoseX = 0.0;
  float RobotPoseY = 0.0;
  CosmapPoint robot_pose = {0.0, 0.0, 0, 0};

  // 重要区域框
  DetectionRect ImportantAreaRect_;

  // 给定计算黑夜场景的四个框
  std::vector<cv::Rect> CheckRects_ = {
        cv::Rect(100, 100, 10, 10), 
        cv::Rect(540, 100, 10, 10),
        cv::Rect(100, 400, 10, 10), 
        cv::Rect(540, 400, 10, 10)  
    };

  // 获取图象均值和方差
  std::vector<float> Mean_;
  std::vector<float> Stddev_;

  // 测试保存图像的频率
  int SaveFrequency_ = 5;

  // 检测队列
  std::vector<DetectionRect> RectResultValidQueue_;

  // 引入历史信息_用于防抖队列
  std::vector<CosmapPoint> AntiShake_Queue_;

  // 引入历史信息_用于忽略已经清扫的垃圾
  std::vector<CosmapPoint> HistoryQueue_;

  // 是否开启历史信息过滤
  bool HistoryGarbage_ = false;

  // 是否开启机器人位姿判断
  bool RobotMove_ = false;

  // 是否使用分类
  bool UseClassfily = false;

  // 当前帧是否有垃圾
  bool HaveGarbage = false;

  // 当前帧是否有障碍物
  bool HaveObstacle = false;

  // 调试tag
  int step = 0;

  // 地面干净程度评分
  float Cleanliness_score = 0.0;

  // 多目标检测当前帧所有目标
  std::vector<CosmapPoint> FrameMultObject_;
  // 多目标当前帧需要发布的
  std::vector<CosmapPoint> PubFrameMultObject_;
  // 引入历史信息_用于防抖队列
  std::vector<std::vector<CosmapPoint>> MultFrameObjectQuene_;
  // 当前帧所有障碍物点云叠加
  pcl::PointCloud<pcl::PointXYZ> FrameMultObstaclePointCloud_;
  // 当前帧所有可清洁垃圾点云叠加
  pcl::PointCloud<pcl::PointXYZ> FrameMultGarbagePointCloud_;

  double ObjectHeightThres_ = 0;
  int ObjectWidthThres_ = 0;
  int ObjectLengthThres_ = 0;

  // 4帧投票
  std::vector<FrameAttribute> FrameAttributeQuene_;

  // 存储当前发布目标
  std::vector<ObjectAttribute> ObjectAttributeQuene_;

  bool DBSaveResult_ = false;

  bool PubToPlatform_ = false;
  bool AiConvert_ = false;

  int DarkCount_ = 0;

  // 黑夜场景多帧投票
  std::vector<bool> DarkRecogQueue_;
  int EnvironmentalQueneTrueCount_ = 0;
  int EnvironmentalQueneFalseCount_ = 0;
};

#endif
