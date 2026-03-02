#ifndef _COMPUTE_CATEGORY_
#define _COMPUTE_CATEGORY_

#include <iostream>
#include <map>
#include <opencv2/highgui.hpp>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/time.h>

#include <math.h>

#include "classifier.hpp"
#include "detection.hpp"
#include "segment.hpp"

#include "common_struct.hpp"
#include "pose_transition.hpp"
#include "sub_pub_callback.hpp"

class ImortantObstacle
{
public:
    ImortantObstacle();
    ImortantObstacle(int camera_id, ros::NodeHandle &nodeHandle);
    ~ImortantObstacle();

    // 初始化函数
    int ImortantObstacleInit();

    // 反初始化函数
    int ImortantObstacleDeInit();

    // 获取检测结果
    int GetDetectResult();

    // 获取二分类结果
    float GetBinaryClassifyResult(DetectionRect &DetectRect);

    // 是否在约束区域
    bool InConstrainedRegion(DetectionRect &DetectRect);

    // 计算IOU
    float IOU(DetectionRect &Rect1, DetectionRect &Rect2);

    // vector 中对象删除
    int VectorEraseLostObject(std::vector<DetectObjectInfo> &ObjectQueue);

    // 计算目标速度/运行状态/朝向
    int GetObejectSpeedStateOrientation(DetectObjectInfo &ObjectInfo);

    // 判断是否为重复目标
    bool IsRepateObjectByPose(Eigen::Vector4d &CurrentPose, Eigen::Vector4d &HistoryPose, int &DetectClassNum);

    // 对扶梯进处理
    int CallEscalatorSeg(std::vector<DetectionRect> &DetectRectResults);

    // 分割mask后处理
    int MaskPostprocess(cv::Mat &Mask, std::vector<std::vector<cv::Point>> &Contours, std::vector<cv::Vec4i> &Hierarchy);

    // 计算距离函数
    float ComputeDistance(int YMax);

    // 由距离映射成YMax
    int DistanceToYMax(float Distance);

    // 计算障碍物work函数（02号，水平相机）
    int ImportantObstaclesWork();

    // 测试存图建文件夹
    int MakeDirForSaveDebugImage(std::string &path);

    // map坐标转换到图像用于效果显示
    int CoordinateTransformation(float InputX, float InputY, int &OutputX, int &OutputY);

    // 检测结果分类结果保存图像可视化调试函数
    int DetectClassifyShowoffDebug(bool SaveKeyframe);

    // 小地图用于显示调试
    int SmallBEVForShowoffDebug(cv::Mat &MapImage);

    // 获取 Hmi 上 AI 识别某个障碍识别状态
    int GetHmiOpenAiDetectStatus();

public:
    // 相机 id
    int CameraId_ = 0;

    // 节点
    ros::NodeHandle NodeHandle_;

    // 帧号
    int FrameIndex_ = 0;

public:
    // 彩图、深度图、位姿回调函数
    SubPubCallback *PtrSubPubCallback_ = NULL;

    // 目标检测
    Detector *PtrDetector_ = NULL;

    // 语义分割
    Segment *PtrSegment_ = NULL;

    // 是否是行人分类
    Classifier *PtrClassifier_ = NULL;

    // tf 转换
    PoseTransition *PtrPoseTransition_ = NULL;

public:
    // 类别索引和对应的string
    std::map<int, std::string> ClassIndexName_ = {{0, "person"}, {1, "escalator"}, {2, "traffic_cone"}};

    // 需要进行计算目标状态的类别（person）
    int NeedTOGetMoveStateClass_ = 0;

    // 类别队列
    std::vector<DetectObjectInfo> DetectObjectInfoQueue_;

    // 约束区域
    DetectionRect ConstrainedRegionRect_;

    // 扶梯约束区域
    DetectionRect ConstrainedRegionEscalator_;

    // 计算运动状态最多缓存的map位置数
    int PoseQueueMaxNum_ = 20;

    // 检测满足一定的帧数才会发送（计算动静状态）
    int SendNeedFrameNum_ = 5;

    // 是否是测试模式
    bool SaveResultForDebug_;

    // 测试保存图像的主路径
    std::string SaveMainPath_;

    // 测试保存图像的频率
    int SaveFrequency_ = 5;

    std::vector<Eigen::Matrix4d> RobotPoseQueue_; // 机器人在map上的坐标

    // 颜色list
    int ColorList_[12][3] = {
        {128, 000, 000},
        {000, 128, 000},
        {000, 000, 128},

        {255, 128, 000},
        {255, 000, 128},

        {000, 255, 128},
        {000, 255, 000},

        {128, 000, 255},
        {000, 128, 255},

        {255, 128, 128},
        {128, 255, 128},
        {128, 128, 255}};

    // 障碍物距离约束（太远则不进行，从图像像素上进行约束（1.5m-490, 2.0m-455, 2.5m-435, 3.0m-425））
    double ObstacleWorkDistance_ = 2.5;
    int ObstacleWorkBottom_ = 435;

    // 分割调用的频率（每多少帧调用一次）
    int SegClallFrequency_ = 5;

    // 分割相关
    // Contour 的最大点数
    int MaxContourPointNum_ = 512;
    std::vector<std::vector<cv::Point>> EscalatorContours_;
    std::vector<cv::Vec4i> EscalatorHierarchy_;
    // 分割结果mask
    cv::Mat SegMask_;
    // 是否有有效的分割Contour
    bool HaveValidContour_ = false;
    // 扶梯检测框的中心点
    std::vector<int> EscalatorRectXCenter_;

    // 打开扶梯功能
    bool OpenEscalator_ = false;

    // HMI上打开扶梯功能状态
    bool HmiOpenEscalator_ = false;

    // 打开交通锥功能
    bool OpenTrafficcone_ = false;

    // 是否用跟踪补帧
    bool TrackFillingFrame_ = false;

    // 是否利用配置参数启动
    bool ConfigStartObstacleDetect_ = false;

    // 是否使用行人二次过滤分类器（默认不使用，使用CPU占用比较多）
    bool UsePersonClassifier_ = false;
};

#endif
