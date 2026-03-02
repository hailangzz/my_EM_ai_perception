/************************************************
Copyright(C), 2019, PerceptIn
**************************************************/

#pragma once

#include <opencv2/opencv.hpp>

#define FS_DISPARITY_WIDTH 480
#define FS_DISPARITY_HEIGHT 360
#define FS_GROUND_WIDTH 320
#define FS_GROUND_HEIGHT 240
#define FS_OCCUPANCY_GRID_WIDTH 480
#define FS_OCCUPANCY_GRID_HEIGHT 498
#define FS_MAX_DISPARITY 48
#define FS_RANSAC_CANDIDATES_NUM 400
#define FS_MAX_DEPTH_IN_METER 30.0

typedef std::pair<int, std::vector<cv::Point>> FsTypeConvexhullPair;
