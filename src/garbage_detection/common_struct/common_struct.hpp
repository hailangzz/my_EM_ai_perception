#ifndef _COMMON_STRUCT_HPP_
#define _COMMON_STRUCT_HPP_

#include "geometry_msgs/PoseStamped.h"
#include <geometry_msgs/Twist.h>
#include "std_msgs/Header.h"
#include <string>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>

#include <pcl/PCLPointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "common/file.h"
#include "common/time.h"
#include "common_module_status/module_status.h"

#include <opencv2/opencv.hpp>
typedef struct
{
  char name[32];
  float score;
  int xmin;
  int ymin;
  int xmax;
  int ymax;
  int ClassId;
  int track_Id;
} DetectionRect;

// 帧目标特性
typedef struct
{
  // 检测结果
  DetectionRect DetectResult;

  // 类别
  int CurrentCategory;
  int ObjectCategory;

  // 目标位姿和点云
  Eigen::Vector4d Position;
  pcl::PointCloud<pcl::PointXYZ> PointCloud;

  // 打包相机估计位姿
  Eigen::Vector4d PointCloudPosition;
  // 目标长、宽、高、像素距离
  float ObjectHeight;
  float ObjectLength;
  float ObjectWidth;
  float ObjectDistance;

  // 分类特性
  bool Classify;
  DetectionRect ClassifyRect;
  float ClassifyScore;
  int ClassifyResult;
  int ClassifyId;
  cv::Vec3b PixelRGB;
  // 校验
  int Step;

  // 是否上报
  bool Upload;
} ObjectAttribute;

// 帧特性
typedef struct
{
  int DetectNum;
  int ValidNum;
  int GarbageNum;
  int ObstacleNum;

  int CameraId;
  int FrameId;

  bool HaveGarbage;
  bool HaveObstacle;
  float CleanlinessScore;
  bool RobotMove;
  float RobotPoseX;
  float RobotPoseY;
  geometry_msgs::Twist Speed;

  pcl::PointCloud<pcl::PointXYZ> FrameMultObstaclePointCloud;
  pcl::PointCloud<pcl::PointXYZ> FrameMultGarbagePointCloud;
  std::vector<ObjectAttribute> ObjAttQuene;
} FrameAttribute;

typedef struct
{
  float x;
  float y;
  int objectCategory;
  int id;
  float l;
  float w;
  DetectionRect DetectRect;
} CosmapPoint;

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
  ERROR_GARBAGE_PATROL_COMPUTE_CATEGORY = 37,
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

typedef struct
{
  std::string label;
  geometry_msgs::PoseStamped pose;
  float length;
  float width;
} AIObject;

typedef struct
{
  int frame_id;
  bool have_object;
  std_msgs::Header header;
  std::vector<AIObject> objects;
} DetectResultData;

typedef enum
{
  RESERVENONE = 0,
  CLEANABLE = 1,
  UNCLEANABLE = 2,
  LIQUID = 3,
  WIRE = 4,
  PAPER = 5,
  NOPROCESS = 6,
  UNKNOW = 7,
} OBJECT_CATEGORY_E;

typedef enum
{
  STANDBY = 0,       // 巡逻清洁
  WASH_FLOOR = 1,    // 洗地
  SCRUB_FLOOR = 2,   // 扫地
  MOP_FLOOR = 3,     // 拖地
  SUCK_DUST = 4,     // 吸尘
  DUST_CRUSH = 5,    // 推尘
  MANUAL_CLEAN = 6,  // 室外清洁
  STOP_CLEAN = 7,    // 取消清洁
} CLEAN_TYPE_E;

typedef enum
{
  CLASSIFY_WIRE = 0,
  CLASSIFY_PAPER = 1,
  CLASSIFY_OTHERS = 2,
} CLASSIFY_CATEGORY;

#endif