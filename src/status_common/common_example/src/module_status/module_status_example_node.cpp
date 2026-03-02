#include <ros/ros.h>
#include <random>
#include <thread>
#include "common/time.h"
#include "common_module_status/module_status.h"
#include "common/file.h"
// 本示例演示module_status模块的使用方法，主要步骤有
// 1 利用配置文件初始化状态模块 common::ModuleStatus::Initialize(file_name);
// 2 更新状态 MODULE_STATUS(rIdx, value);

//用10个线程同时操作状态变量测试多线程操作,仅用于构造测试场景
std::shared_ptr<std::thread> thread[10];

void RandOperTest(int i)
{
    while(ros::ok)
    {
        //随机生成状态索引rIdx,及状态值value, rIdx为状态的bit索引
        //rIdx=0 对应状态数组中moduleStatus[1]的第0bit，moduleStatus[0]已用来存储全局状态，所以从moduleStatus[1]开始存储状态变量
        //rIdx=7 对应moduleStatus[1]的第7bit
        //rIdx=8 对应moduleStatus[2]的第0bit，依次类推
        int rIdx = 15.0*rand()/RAND_MAX;
        bool value = rand()%2==0;
        //***********设置状态**************
        MODULE_STATUS_SET(rIdx, value);
        //********************************
        bool getValue = false;
        ROS_INFO("[%s] thread: %d status index: %d value: %d get test: %d", yjh_common_module::Time::DataTime().c_str(), i, rIdx, value, getValue);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "module_status_example");
    ros::NodeHandle nh("~");

    //获取配置文件路径
    std::string file_name = yjh_common_module::File::GetPackagePath("common_example")+"/config/status2.yaml";
    ROS_INFO("config_file: %s", file_name.c_str());
    //初始化状态发布模块
    yjh_common_module::ModuleStatus::Initialize(file_name);
    MODULE_STATUS_SET(0, true);
    // MODULE_STATUS_SET(17, true);
    // MODULE_STATUS_SET(25, true);
    // MODULE_STATUS_SET(33, true);
    // MODULE_STATUS_SET(32, true);
    // MODULE_STATUS_SET(46, true);
    // MODULE_STATUS_SET(1, false);
    
    // 以下为测试代码
    // for(int i=0; i<10; i++)
    // {
    //     thread[i] = std::make_shared<std::thread>(std::bind(RandOperTest, std::placeholders::_1), i);
    //     thread[i]->detach();
    // }

    ros::spin();
    return 0;
}