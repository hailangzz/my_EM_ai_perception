#ifndef _CREATE_RKNN_HPP_
#define _CREATE_RKNN_HPP_

#include "im2d_type.h"
#include "opencv2/core/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rknn_utils.hpp"
#include <stdio.h>

class rknnCnn
{
public:
    rknn_sdk_version rknn_version;
    rknn_input_output_num io_num;
    rknn_context ctx;
    std::vector<float> out_scales;
    std::vector<int32_t> out_zps;
    unsigned char *model_data;
    void *resize_buf = nullptr;
    void *crop_buf = nullptr;

public:
    rknnCnn();
    ~rknnCnn();
    int model_init(const char *model_path);
    int data_preprocess(cv::Mat &srcImg, rknn_input *inputs);
    int data_preprocess(cv::Mat &srcImg, im_rect &rect, rknn_input *inputs);
    int model_inference(rknn_input *inputs, rknn_output *outputs);
    int model_outputs_release(rknn_output *outputs);
    int model_uinit();
};

#endif //_CREATE_RKNN_H_