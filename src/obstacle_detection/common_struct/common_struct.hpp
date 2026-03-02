#ifndef _COMMON_STRUCT_HPP_
#define _COMMON_STRUCT_HPP_

#include "geometry_msgs/PoseStamped.h"
#include "std_msgs/Header.h"
#include <string>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>

#include <pcl/PCLPointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <opencv2/core/eigen.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/traits.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>

#include "common/file.h"
#include "common/time.h"
#include "common_module_status/module_status.h"

typedef unsigned long long uint64_time;

typedef struct
{
    int left;
    int top;
    int right;
    int bottom;
    float score;
    int classNum;
    int trackId;
} YJHRect;

typedef struct
{
    int classNum;
    float score;
    int xmin;
    int ymin;
    int xmax;
    int ymax;
    int trackId;
} DetectionRect;

typedef struct
{
    int CameraId;                           // 检测到的相机ID
    int FrameIndex;                         // 帧号
    int EarliestFrameIndex;                 // 最早出现的帧号
    Eigen::Vector4d PoseOnMap;              // 存储所在map位置(基于LaserScan计算位置)
    std::vector<Eigen::Vector4d> PoseQueue; // 目标map位置队列(需要限制个数)
    bool PoseJump;                          // 当前帧和上一帧位置是否跳变
    int MoveState;                          // 目标运动状态(0:静止, 1运动，默认都是静止)
    float ObjectSpeed;                      // 目标速度
    float ObjectOrientation;                // 目标朝向
    float PoseVaribleX;                     // 位置序列的X方向最大和最小值差的绝对值
    float PoseVaribleY;                     // 位置序列的Y方向最大和最小值差的绝对值

    std::string ClassName;              // 类别名称
    DetectionRect DetectBox;            // 检测框
    float ClassifyScore;                // 是否是行人分类得分
    float BoxDistance;                  // 检测框距离(基于图像计算的距离)
    std::vector<cv::Point> MaskPolygon; // 分割MaskPolygon

    pcl::PointCloud<pcl::PointXYZ> RectAlignLaserPoint; // 目标框对应的Laser点云
    std::vector<cv::Point> RectAlignLaserPointOnImage;  // 目标框对应的Laser点云转换到图像上
    int ValidPointCloudNum;                             // 该目标检测框内有效点云的个数

    pcl::PointCloud<pcl::PointXYZ> NearestAlignLaserPoint; // 目标框对应的最近几个点云
    std::vector<cv::Point> NearestAlignLaserPointOnImage;  // 代表目标的最近几个点云
    int NearestPointCloudNum;                              // 代表目标的最近几个点云个数

    int DetectedNum; // 第几次检测到（至少3次检测到）
    float IouValue;  // 当前帧与上一帧的IOU (iou大于0)

    bool NeedToSend; // 是否需要发出
} DetectObjectInfo;

typedef enum
{
    PERSON = 0,
    ESCALATOR = 1,
    TRAFFICCONE = 2,
} DETECT_CLASS_NAME_E;

typedef enum
{
    FATAL_GARBAGE_PATROL_PERMISSION = 0,
} LOG_FATAL_GARBAGE_PATROL_E;

typedef enum
{
    ERROR_GARBAGE_PATROL_RGB_IMAGE = 32,
    ERROR_GARBAGE_PATROL_DEPTH_POINTS = 33,
    ERROR_GARBAGE_PATROL_ROBOT_POSITION = 34,
    ERROR_GARBAGE_PATROL_MODEL_LOAD = 35,
    ERROR_GARBAGE_PATROL_TF_STATIC = 36,
    ERROR_GARBAGE_PATROL_Compute_Category = 37,
} LOG_ERROR_GARBAGE_PATROL_E;

typedef enum
{
    WARNING_GARBAGE_PATROL_ROBOT_POSITION_JUMP = 64,
    WARNING_GARBAGE_PATROL_FRAME_RATE_ABNORMAL = 65,
} LOG_WARNING_GARBAGE_PATROL_E;

typedef enum
{
    INFO_GARBAGE_PATROL_START = 96,
    INFO_GARBAGE_PATROL_WORKING = 97,
    INFO_GARBAGE_PATROL_CANCEL = 98,
    INFO_GARBAGE_PATROL_FINISHED = 99,
    INFO_GARBAGE_PATROL_NoObject = 100,
    INFO_GARBAGE_PATROL_CLAENABLE = 101,
    INFO_GARBAGE_PATROL_UNCLAENABLE = 102,
    INFO_GARBAGE_PATROL_LIQUID = 103,
} LOG_INFO_GARBAGE_PATROL_E;
#endif
