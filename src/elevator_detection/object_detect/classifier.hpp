#ifndef _CLASSIFIER_HPP_
#define _CLASSIFIER_HPP_

#include "cnn_model.hpp"
#include <dirent.h>
#include <iostream>
#include <opencv2/highgui.hpp>
#include <stdlib.h>
#include <string>

class Classifier
{
public:
    int ClassNum_ = 0;

    int FrameIndex_ = 0;  // 帧号
    int ImageWidth_ = 0;  // 图像宽度
    int ImageHeight_ = 0; // 图像高度

    int ModelInputWidth_ = 0;  // 分类模型输入宽度
    int ModelInputHeight_ = 0; // 分类模型输入高度

    CnnModel *PrtCnnModel_ = NULL;

    std::vector<float> ClassifyResult_;

    im_rect RoiRect_;

public:
    Classifier();
    Classifier(char *ModelPath, int ClassNum, int ModelInputWidth, int ModelInputHeight);
    ~Classifier();

    int ClassifierInit(char *ModelPath);
    int ClassifierDeinit();

    int ClassifierWork(cv::Mat &SrcImage);
    int ClassifierWork(cv::Mat &SrcImage, im_rect &Rect);
    int ClassifierInputRoiPreprocessRect(cv::Mat &SrcImage, im_rect &Rect);
    int ClassifierInputRoiPreprocess(cv::Mat &SrcImage, im_rect &Rect);
    int ClassifierModelPostprocess();
};
#endif