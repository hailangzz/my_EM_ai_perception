#ifndef _DETECT_INFO_HPP_
#define _DETECT_INFO_HPP_

#include <iostream>
#include <opencv2/highgui.hpp>

#include <ros/package.h>
#include <ros/ros.h>
#include <stdlib.h>
#include <string>

#include <dirent.h>

#include "bp_tracker/bp_tracker.h"
#include "classifier.hpp"
#include "common_struct.hpp"
#include "detection.hpp"
#include "kcf_tracker/kcf_tracker.h"
#include "postprocess.hpp"


class GetModelPath
{
public:
  GetModelPath();
  ~GetModelPath();
  std::vector<std::string> SplitString(const std::string &Input, char Delimiter);
  bool FileExists(const std::string &FilePath);
  int GetModelPathWork();

public:
  ros::NodeHandle NodeHandle_;

  std::string DetectModelPath_;
  int DetectNum_ = 0;
  std::vector<int> CleanStatusOrder_;
  bool DetectModelVaild_ = false;

  std::string SolidClassifierModelPath_;
  int SolidClassifierNum_ = 0;
  bool SolidClassifierValid_ = false;

  std::string LiquidClassifierModelPath_;
  int LiquidClassifierNum_ = 0;
  bool LiquidClassifierValid_ = false;
};

class ObjectInfo
{
  public:
  // 传进入的节点
  ros::NodeHandle GNodeHandle_;

  int camera_id = 0;  // 相机的id

  int frame_index = 0;  // 帧号
  int img_width = 0;    // 图像宽度
  int img_height = 0;   // 图像高度

  detection *detector = NULL;                // 检测器
  int ModelType = 2;                         // 0:yolov7, 1:yolov6, 2:yolov8
  PostProcessBase *pPostProcessBase = NULL;  // 检测模型后处理

  std::vector<DetectionRect> RectResult_;  // 保存检测结果队列

  DetectionRect ClassifyRect;  // 分类结果外扩成正方形的框（调试使用）

  bool UseSolidClassifier_ = true;       // 使用固体检测模型
  classifier *SolidPclassifier_ = NULL;  // 垃圾类别分类器(高精度模式)
  int SolidClassnum_ = 0;                // 垃圾类别几分类(高精度模式)

  bool UseLiquidClassifier_ = false;      // 是否使用液体分类器
  classifier *LiquidPclassifier_ = NULL;  // 液体分类器
  int LiquidClassnum_ = 0;                // 液体类别数量

  std::vector<int> CleaningStatusOrder_;  // (1:可扫，2:不可扫，3:液体，4:线，5:不做处理，6:未知)
  
  std::shared_ptr<GetModelPath> PtrGetModelPath_;
  
  public:
  ObjectInfo();
  ObjectInfo(int &cameraId, ros::NodeHandle &nodeHandle);
  ~ObjectInfo();

  int ObjectInfoInit();
  int ObjectInfoDeinit();
  int WorkGetObjectNum(cv::Mat &g_img);  // 巡检垃圾检测work函数
  int detectModelPostprocess();

  int ClassNumAdaptation();  // 后处理类别顺序适配(兼容不同类别数目顺序代码)
  int classifierWork(cv::Mat &srcImg, classifier *ptrClassifier, cv::Rect roi, std::vector<float> &classifyResult);
  // int classifierWork(cv::Mat &srcImg, std::vector<float> &classifyResult);
};
#endif