#include "ai_result_msgs/AiObstaclePerceptionService.h"
#include "ai_result_msgs/AiPerceptionStartAction.h"
#include "obstacle_work.hpp"
#include <actionlib/server/simple_action_server.h>
#include <pthread.h>
#include <ros/ros.h>

#include "ai_version.h"

using namespace std;

void camera_work02(ImortantObstacle *PtrImortantObstacle)
{
    int ret = PtrImortantObstacle->ImportantObstaclesWork();
}

int main(int argc, char **argv)
{
    std::cout << "AI version:" << AI_VERSION_MAJOR << AI_VERSION_MINOR << std::endl;
    ros::init(argc, argv, "ObstacleDetect");
    ros::NodeHandle nodeHandle("~");

    std::cout << "Info, Wait a few seconds ... " << std::endl;
    sleep(10);
    std::cout << "Info, Wait Finished!" << std::endl;

    // 2号相机线程
    ImortantObstacle *PtrImortantObstacle02 = new ImortantObstacle(2, nodeHandle);
    thread th1_camera_02(camera_work02, PtrImortantObstacle02); // 2号相机对应的线程

    if (th1_camera_02.joinable())
    {
        th1_camera_02.join();
    }

    // 释放资源
    if (NULL != PtrImortantObstacle02)
    {
        delete PtrImortantObstacle02;
        PtrImortantObstacle02 = NULL;
    }
    return 0;
}
