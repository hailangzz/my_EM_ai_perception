#ifndef _SEGMENT_HPP_
#define _SEGMENT_HPP_

#include "cnn_model.hpp"
#include <dirent.h>
#include <iostream>
#include <opencv2/highgui.hpp>

#include <stdlib.h>
#include <string>

class Segment
{
public:
    int FrameIndex_ = 0;  // 帧号
    int ClassNum_ = 0;    // 分割类别（背景算一类）
    int ImageWidth_ = 0;  // 图像宽度
    int ImageHeight_ = 0; // 图像高度

    CnnModel *PrtCnnModel_ = NULL;

    int ModelOutputHeight_ = 360;
    int ModelOutputWidth_ = 640;

    cv::Mat SegmentationMaskOne_;
    cv::Mat PostProcessingMaskOne_;

    cv::Mat SegmentationMaskTwo_;
    cv::Mat PostProcessingMaskTwo_;

    cv::Mat SegmentationMaskThree_;
    cv::Mat PostProcessingMaskThree_;

    cv::Mat SegmentationMaskFour_;
    cv::Mat PostProcessingMaskFour_;

    cv::Mat SegmentationMaskFive_;
    cv::Mat PostProcessingMaskFive_;

    cv::Mat SegmentationMaskForVision_;

    cv::Mat ErodeKernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::Mat DilateKernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

    std::vector<cv::Vec3b> ColorLists = {
        cv::Vec3b(000, 000, 000),
        cv::Vec3b(000, 000, 255),
        cv::Vec3b(000, 255, 000),
        cv::Vec3b(255, 000, 000),
        cv::Vec3b(255, 255, 000),
        cv::Vec3b(255, 000, 255),
        cv::Vec3b(000, 255, 255)};

public:
    Segment();
    Segment(char *ModelPath, int ClassNum);
    ~Segment();

    int SegmentInit(char *ModelPath, int ClassNum);
    int SegmentDeinit();
    int SegmentWork(cv::Mat &SrcImage);
    int SegmentWork(cv::Mat &SrcImage, im_rect &Rect);
    int SegmentModelPostProcess();
    int SegmentErodeDilatePostprocess();
};
#endif