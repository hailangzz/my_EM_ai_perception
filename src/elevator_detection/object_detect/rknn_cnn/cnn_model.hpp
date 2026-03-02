#ifndef _CNN_MODEL_HPP_
#define _CNN_MODEL_HPP_

#include "create_rknn.hpp"
#include "im2d_type.h"
#include "opencv2/core/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rknn_api.h"
#include <stdio.h>

class CnnModel
{
public:
    rknn_input Inputs_[1];
    rknn_output Outputs_[10];

    rknnCnn *pRknnCNN_ = NULL;

public:
    CnnModel();
    ~CnnModel();
    int CnnModelInit(char *ModelPath);

    int CnnDataPreprocess(cv::Mat &SrcImg);
    int CnnDataPreprocess(cv::Mat &SrcImg, im_rect &Rect);

    int CnnModelInference();
    int CnnModelOutputsRelease();
    int CnnModelUinit();
};

#endif