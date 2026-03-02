#ifndef _COMMON_STRUCT_HPP_
#define _COMMON_STRUCT_HPP_

#include "geometry_msgs/PoseStamped.h"
#include "std_msgs/Header.h"
#include <geometry_msgs/Twist.h>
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

#endif