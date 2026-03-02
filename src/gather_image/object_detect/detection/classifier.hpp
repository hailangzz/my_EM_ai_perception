#ifndef _CLASSIFIER_HPP_
#define _CLASSIFIER_HPP_

#include "create_rknn.hpp"
#include "im2d_type.h"
#include "opencv2/core/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rknn_api.h"
#include <stdio.h>

class classifier
{
  public:
  rknn_input inputs[1];
  rknn_output outputs[1];

  rknnCnn *pRknnCNN = NULL;
  int classnum = 0;  // 多少分类

  public:
  classifier();
  classifier(int classnum);
  ~classifier();
  void model_init(char *model_path);
  void data_preprocess(cv::Mat &srcImg);
  void data_preprocess(cv::Mat &srcImg, im_rect &rect);
  void model_inference();
  void model_postprocess(std::vector<float> &classifyResult);  // classId:score; classId:score;
  void model_uinit();
};

#endif  //_CREATE_RKNN_H_