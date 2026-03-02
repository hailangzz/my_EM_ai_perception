#include <thread>
#include <unistd.h>

#include "ai_result_msgs/AiPerceptionStartAction.h"
#include "pub_garbage_state.hpp"
#include <actionlib/server/simple_action_server.h>
#include <mutex>
#include <pthread.h>
#include <ros/ros.h>

using namespace std;

typedef actionlib::SimpleActionServer<ai_result_msgs::AiPerceptionStartAction> DetectStartServer;

typedef struct
{
  ros::NodeHandle nodeHandle;
  ComputeCategory *pComputeCategory;
  GarbageState *pGarbageState;
} GarbageProcessData;

int CleanType = -1;        // 全局变量, 确认清洁类型
bool DetectStart = false;  // 全局变量, 确认相机是否开启, 检测是否可以开始
bool AiConvert = false;    // 是否开启ai转换

DetectResultData pDetectResultData = {0};  // 检测结果反馈给行为树
std::mutex MutexLock;                      // 需要对变量进行上锁

ros::MultiThreadedSpinner spinner(2);   // 这个2是根据下面的线程个数定的

void ExecuteDetect(const ai_result_msgs::AiPerceptionStartGoalConstPtr &goal, DetectStartServer *server)
{
  ros::Rate rate(20);
  ai_result_msgs::AiPerceptionStartFeedback feedback;
  ai_result_msgs::AiPerceptionStartResult result;

  ai_result_msgs::AIObject temp;

  int FrameId = 0;
  int CountId = 0;
  bool FeedbackFlag = false;

  while (ros::ok())
  {
    CleanType = goal->clean_type;
    AiConvert = goal->ai_convert;
    if (CountId <= 5 && CleanType != -1)
    {
      std::cout << "Current Task Clean Type:" << CleanType << std::endl;
      CountId++;
    }
    FeedbackFlag = false;

    feedback.objects.clear();
    // 请求开始检测, 否则没检测任务
    if (CleanType >= 0)
    {
      // DetectStart 这个字段会在检测线程赋值为 true
      if (DetectStart)
      {
        result.detection_success = true;
        MutexLock.lock();
        if (FrameId != pDetectResultData.frame_id)
        {
          FeedbackFlag = true;
        }
        FrameId = pDetectResultData.frame_id;
        feedback.frame_id = pDetectResultData.frame_id;
        feedback.have_object = pDetectResultData.have_object;
        for (int i = 0; i < pDetectResultData.objects.size(); i++)
        {
          temp.label = pDetectResultData.objects[i].label;
          temp.pose.header.frame_id = pDetectResultData.objects[i].pose.header.frame_id;
          temp.pose.header.stamp = pDetectResultData.objects[i].pose.header.stamp;
          temp.pose.pose.position.x = pDetectResultData.objects[i].pose.pose.position.x;
          temp.pose.pose.position.y = pDetectResultData.objects[i].pose.pose.position.y;
          temp.pose.pose.position.z = pDetectResultData.objects[i].pose.pose.position.z;
          temp.pose.pose.orientation = pDetectResultData.objects[i].pose.pose.orientation;

          temp.length = pDetectResultData.objects[i].length;
          temp.width = pDetectResultData.objects[i].width;
          feedback.objects.push_back(temp);
        }
        MutexLock.unlock();
        if (1 <= feedback.objects.size() && FeedbackFlag)
        {
          std::cout << "=== Info, Feedback object num to BehaviorTree is:" << feedback.objects.size() << std::endl;
        }
      }
      else
      {
        std::cout << "Current Clean Type Is:" << CleanType << ". DetectStart:" << DetectStart << std::endl;
        result.detection_success = false;
      }

      if (FeedbackFlag)
      {
        if (feedback.have_object)
        {
          for (auto val : feedback.objects)
          {
            ROS_INFO_STREAM("Pub Object Cls And Pose:" << val.label << " x:" << val.pose.pose.position.x << " y:" << val.pose.pose.position.y);
          }
        }
        server->publishFeedback(feedback);
      }

      if (server->isPreemptRequested())
      {
        printf("=== Detection task cancelled.\n");
        result.detection_success = false;
        CleanType = -1;
        server->setPreempted(result);
        return;
      }
      rate.sleep();
    }
    else
    {
      printf("=== ExecuteDetect no detection task or task cancal, goal->clean_type = %d.\n", goal->clean_type);
      break;
    }
  }
}

void GetDetectStartSignal()
{
  ros::NodeHandle nh;
  printf("=== GetDetectStartSignal server garbageDetectStart\n");
  DetectStartServer server(nh, "/garbageDetectStart", boost::bind(&ExecuteDetect, _1, &server), false);
  server.start();
  spinner.spin(0);
}

void CameraWork01(GarbageProcessData *pNodeState)
{
  std::cout << "CameraWork01" << std::endl;
  int ret = pNodeState->pGarbageState->GarbageStateWork(pNodeState->pComputeCategory, CleanType, AiConvert, DetectStart, pDetectResultData, MutexLock);
}

int main(int argc, char **argv)
{
  std::cout << "This is Garbage Detection ....." << std::endl;
  ros::init(argc, argv, "garbage_patrol");
  // ros::NodeHandle nodeHandle;
  ros::NodeHandle nodeHandle("~");

  // 状态发布模块
  std::string file_name = yjh_common_module::File::GetPackagePath("garbage_detection") + "/config/ai_status.yaml";
  std::cout << "ai_status config_file path : " << file_name.c_str() << std::endl;
  yjh_common_module::ModuleStatus::Initialize(file_name);

  memset(&pDetectResultData, 0, sizeof(DetectResultData));

  pDetectResultData.frame_id = 0;
  pDetectResultData.have_object = false;

  // 请求启动检测线程
  thread th0_detectStart(GetDetectStartSignal);
  sleep(1);

  // 传递到多个线程中的基础类
  GarbageState *pGarbageState = new GarbageState(nodeHandle);

  // 基于函数多线程传递参数结构体
  GarbageProcessData *pNodeState = new GarbageProcessData;
  pNodeState->nodeHandle = nodeHandle;
  pNodeState->pGarbageState = pGarbageState;

  ComputeCategory *pComputeCategory01 = new ComputeCategory(1, nodeHandle);
  pNodeState->pComputeCategory = pComputeCategory01;
  thread th1_camera_01(CameraWork01, pNodeState);  // 1号相机对应的线程
  sleep(1);

  if (th0_detectStart.joinable())
  {
    th0_detectStart.join();
    ROS_INFO_STREAM("Th0_detectStart.End");
  }

  // 释放资源
  if (NULL != pGarbageState)
  {
    delete pGarbageState;
    pGarbageState = NULL;
  }

  if (NULL != pNodeState)
  {
    delete pNodeState;
    pNodeState = NULL;
  }

  if (NULL != pComputeCategory01)
  {
    delete pComputeCategory01;
    pComputeCategory01 = NULL;
  }

  return 0;
}
