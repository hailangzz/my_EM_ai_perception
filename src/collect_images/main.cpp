#include "opencv2/core.hpp"
#include "opencv2/highgui.hpp"

#include "std_msgs/String.h"
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <iostream>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include <sys/stat.h>

using namespace std;
using namespace cv;

bool CallFlag = true;

void ImageCallback(const sensor_msgs::ImageConstPtr &img_msg, cv::Mat &CallImage)
{
    cv_bridge::CvImageConstPtr ImagePtr;
    try
    {
        ImagePtr = cv_bridge::toCvCopy(img_msg, "rgb8");
    }
    catch (cv_bridge::Exception &e)
    {
        printf("=== Error, cv_bridge exception: %s. \n", e.what());
        return;
    }

    if (true == CallFlag)
    {
        CallImage = ImagePtr->image;
        CallFlag = false;
    }
}

void MakeDir(std::string &MainPath, std::string &SavePath, std::string &SavePathPrefix)
{
    time_t curtime;
    time(&curtime);
    tm *nowtime = localtime(&curtime);
    char TimeStr[256] = {0};
    sprintf(TimeStr, "%s/%s_%04d_%02d_%02d_%02d_%02d_%02d", MainPath.c_str(), SavePathPrefix.c_str(), nowtime->tm_year + 1900, nowtime->tm_mon + 1, nowtime->tm_mday, nowtime->tm_hour, nowtime->tm_min, nowtime->tm_sec);

    SavePath += TimeStr;
    mkdir(SavePath.c_str(), 0777);
    SavePath += "/";
    std::cout << "SavePath:" << SavePath << std::endl;
}

int main(int argc, char **argv)
{
    std::cout << "This is main ..." << std::endl;
    ros::init(argc, argv, "CollectImages");
    ros::NodeHandle Node;

    bool OpenBadaiCamera01 = false;
    Node.param("open_badai_camera01", OpenBadaiCamera01, false);
    std::cout << "Info, open_badai_camera01: " << OpenBadaiCamera01 << std::endl;

    bool OpenShunyuCamera01 = false;
    Node.param("open_shunyu_camera01", OpenShunyuCamera01, false);
    std::cout << "Info, open_shunyu_camera01: " << OpenShunyuCamera01 << std::endl;

    std::string MainPath;
    Node.getParam("save_main_path", MainPath);
    std::cout << "Info, save_main_path: " << MainPath << std::endl;

    char TopicName[128];
    memset(TopicName, '\0', sizeof(TopicName));
    std::string TempStr;

    std::string SavePath;
    std::string SavePathPrefix;
    if (true == OpenBadaiCamera01 && false == OpenShunyuCamera01)
    {
        TempStr.clear();
        Node.getParam("badai_camera01_topic", TempStr);
        sprintf(TopicName, "%s", TempStr.c_str());
        SavePathPrefix = "Dabai";
        std::cout << "Info, badai_camera01_topic: " << TopicName << std::endl;
    }
    else if (true == OpenShunyuCamera01 && false == OpenBadaiCamera01)
    {
        TempStr.clear();
        Node.getParam("shunyu_camera01_topic", TempStr);
        sprintf(TopicName, "%s", TempStr.c_str());
        SavePathPrefix = "Shunyu";
        std::cout << "Info, shunyu_camera01_topic: " << TopicName << std::endl;
    }
    else
    {
        std::cout << "Error, config error!" << std::endl;
        return 0;
    }
    MakeDir(MainPath, SavePath, SavePathPrefix);

    cv::Mat CallImage;
    ros::Subscriber RgbSub = Node.subscribe<sensor_msgs::Image>(TopicName, 5, boost::bind(&ImageCallback, _1, std::ref(CallImage)));

    ros::Duration(2).sleep();
    ros::Rate loop_rate(10);

    int FrameIndex = 0;
    int SaveCount = 0;
    cv::Mat RgbImage;

    while (ros::ok())
    {
        ros::spinOnce();
        loop_rate.sleep();

        FrameIndex++;

        if (CallImage.cols < 100 || CallImage.rows < 100)
        {
            continue;
            std::cout << "=== camera input image width or height is error! " << std::endl;
        }

        if (1 == FrameIndex % 3 && false == CallFlag)
        {
            CallFlag = true;
            SaveCount += 1;
            cv::cvtColor(CallImage, RgbImage, cv::COLOR_BGR2RGB);
            cv::imwrite(SavePath + std::to_string(10000000 + SaveCount) + ".jpg", RgbImage);
            std::cout << "=== image width, height:" << RgbImage.cols << ", " << RgbImage.rows << ", num is:" << SaveCount << std::endl;
        }
    }

    return 1;
}
