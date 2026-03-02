#include <thread>
#include <unistd.h>

#include "gather_image.hpp"
#include <pthread.h>
#include <ros/ros.h>

using namespace std;


void StartGatherImage()
{
  std::cout << "*******GatherImage Work*******" << std::endl;
  ros::NodeHandle GHandle;
  // Gather *pGather = new Gather(nodeHandle);
  // std::unique_ptr<Gather> pGather(new Gather(nodeHandle));
  // int ret = pGather->GatherStartWork();
  std::cout << "----------------------GatherServer" << std::endl;
  Gather GatherServer(GHandle);
  GatherServer.Start();
  ros::spin();
  // spinner.spin(0);
}

int main(int argc, char **argv)
{
  std::cout << "This is gather_image ....." << std::endl;
  ros::init(argc, argv, "gather_image");
  ros::NodeHandle nodeHandle("~");

  // 采集图像
  thread th2_GatherImage(StartGatherImage); // 1号相机对应的线程
  sleep(1);

  if (th2_GatherImage.joinable())
  {
    th2_GatherImage.join();
    ROS_INFO_STREAM("Th2_GatherImage.End");
  }

  return 0;
}
