#ifndef _DETECTION_HPP_
#define _DETECTION_HPP_

#include "create_rknn.hpp"
#include "im2d_type.h"
#include "opencv2/core/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rknn_api.h"
#include <stdio.h>

class detection
{
  public:
  rknn_input inputs[1];
  rknn_output outputs[9];  // yolov7的输出是三个头

  rknnCnn *pRknnCNN = NULL;

  public:
  detection();
  ~detection();
  void yjh_model_init(char *model_path);
  void yjh_data_preprocess(cv::Mat &srcImg);
  void yjh_data_preprocess(cv::Mat &srcImg, im_rect &rect);
  void yjh_model_inference();
  void yjh_model_outputs_release();
  void yjh_model_uinit();
};

#endif  //_DETECTION_HPP_