#ifndef _PUB_GARBAGE_STATE_HPP_
#define _PUB_GARBAGE_STATE_HPP_

#include "compute_category.hpp"
#include "ros/publisher.h"
#include "ros/spinner.h"

#include <mutex>

#include "ai_result_msgs/AiPerceptionService.h"
#include "ai_result_msgs/AIObject.h"
#include "ai_result_msgs/AiPerceptionStartAction.h"

class GarbageState
{
  public:
  GarbageState();
  GarbageState(ros::NodeHandle &nodeHandle);
  ~GarbageState();

  // 软件请求开始启动检测，检测是否就位
  int SoftwareRequestStart(ComputeCategory *pComputeCategory, int &CleanType, bool &DetectStart);

  // 1号相机垃圾检测
  int GarbageStateWork(ComputeCategory *pComputeCategory, int &CleanType, bool &AiConvert, bool &DetectStart, DetectResultData &pDetectResultData, std::mutex &mutex_lock);

  // 发给软件或规控前计算是否是重复目标(只计算可清扫垃圾和液体)
  int ComputeRepateObject(ComputeCategory *pComputeCategory);

  // 多目标发送行为树
  int MultPubGarbagePoseToBehaviorTree(ComputeCategory *pComputeCategory, DetectResultData &pDetectResultData, std::mutex &mutex_lock);

  // 使用距离函数更新历史目标队列
  int EliminateRepaetObjectByDistance(ComputeCategory *pComputeCategory);

  int PrintPubGarbage(ComputeCategory *pComputeCategory);

  // 发送到软件
  int MultPubGarbageToPlatform(ComputeCategory *pComputeCategory);

  public:
  // 节点
  ros::NodeHandle NodeHandle_;

  // 帧号
  long FrameCount_ = 0;

  // 存储可清扫垃圾和液体在 map 上的位置的vector 需要上锁
  std::mutex mutex_lock_;

  // 重复目标判定后发布的垃圾
  std::vector<CosmapPoint> PubFrameMultObjectAfter_;
  // 垃圾发布历史值
  std::vector<CosmapPoint> HistoricalPubObject_;

  // 存储当当前帧进行重复目标判断后的数量
  std::vector<CosmapPoint> FrameObjectToPlatformAfterRepeat_;

  // 发布垃圾数量
  int PubNum_ = 0;
  // 发布可扫数量
  int PubC_ = 0;
  // 发布液体数量
  int PubL_ = 0;
  // 发布障碍物数量
  int PubUC_ = 0;

  // ai辅助开启
  bool AiAssistant_ = false;
};

#endif