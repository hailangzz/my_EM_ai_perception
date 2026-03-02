#ifndef _DETECT_INFO_HPP_
#define _DETECT_INFO_HPP_

#include "cnn_model.hpp"
#include "common_struct.hpp"
#include "postprocess.hpp"
#include <dirent.h>
#include <iostream>
#include <opencv2/highgui.hpp>
#include <stdlib.h>
#include <string>
#include <sys/stat.h>
#include <sys/time.h>

#include "tracker.hpp"

class Detector
{
public:
    int FrameIndex_ = 0;  // 帧号
    int ClassNum_ = 0;    // 检测类别
    int ImageWidth_ = 0;  // 图像宽度
    int ImageHeight_ = 0; // 图像高度

    CnnModel *PrtCnnModel_ = NULL;
    PostProcessBase *PtrPostProcessBase_ = NULL;

    std::vector<DetectionRect> DetectRectResults_;
    std::vector<YJHRect> TrackerRectResults_;
    std::vector<DetectionRect> TrackerLosssRect_;  // 跟踪丢失的在多少帧内的检测框（补帧）
    IOUTracker IouTracker_ = IOUTracker();

public:
    Detector();
    Detector(char *ModelPath, int ClassNum);
    ~Detector();

    int DetectorInit(char *ModelPath, int ClassNum);
    int DetectorDeinit();
    int DetectorWork(cv::Mat &SrcImage);
    int DetectorModelPostprocess();

    // 跟踪函数
    int IouTracker();

    // 将跟踪的id赋值给检测框上的id
    int TrackerIdCopyToDetectId();

    float IOU(DetectionRect &Rect1, DetectionRect &Rect2);
};
#endif