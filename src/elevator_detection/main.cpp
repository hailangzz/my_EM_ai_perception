#include <thread>
#include <unistd.h>

#include "ai_result_msgs/AiPerceptionStartAction.h"
#include "obstacle_detect.hpp"
#include <actionlib/server/simple_action_server.h>
#include <ros/ros.h>

int main(int argc, char **argv)
{
  std::cout << "This is ElevatorDetetction ....." << std::endl;
  ros::init(argc, argv, "ElevatorDetetction");
  ros::NodeHandle nodeHandle("~");

  std::string file_name = yjh_common_module::File::GetPackagePath("elevator_detection") + "/config/ai_status.yaml";
  std::cout << "ai_status config_file path : " << file_name.c_str() << std::endl;
  yjh_common_module::ModuleStatus::Initialize(file_name);

  CartDetect CartDetetctServer(nodeHandle);
  CartDetetctServer.Start();
  ros::spin();

  return 0;
}