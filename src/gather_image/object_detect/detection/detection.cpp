#include "detection.hpp"
#include <unistd.h>

detection::detection()
{
  if (NULL == pRknnCNN)
  {
    pRknnCNN = new rknnCnn();
  }

  memset(inputs, 0, sizeof(inputs));
  memset(outputs, 0, sizeof(outputs));
}

detection::~detection()
{
}

// 模型初始化
void detection::yjh_model_init(char *model_path)
{
  int ret = pRknnCNN->model_init(model_path);
  if (ret < 0)
  {
    printf("detection model init error! ret=%d\n", ret);
  }
  // while(ret < 0)
  // {
  //    printf("detection model init error! ret=%d\n", ret);
  //    sleep(1);
  // }
}

void detection::yjh_data_preprocess(cv::Mat &srcImg)
{
  int ret = pRknnCNN->data_preprocess(srcImg, inputs);
  if (ret < 0)
  {
    printf("=== input normal failed! ret = %d\n", ret);
  }
}

void detection::yjh_data_preprocess(cv::Mat &srcImg, im_rect &rect)
{
  int ret = pRknnCNN->data_preprocess(srcImg, rect, inputs);
  if (ret < 0)
  {
    printf("=== input normal failed! ret = %d\n", ret);
  }
}

void detection::yjh_model_inference()
{
  int ret = pRknnCNN->model_inference(inputs, outputs);
  if (ret < 0)
  {
    printf("=== detection model inference error! ret=%d\n", ret);
  }
}

void detection::yjh_model_outputs_release()
{
  int ret = rknn_outputs_release(pRknnCNN->ctx, pRknnCNN->io_num.n_output, outputs);
  if (ret < 0)
  {
    printf("=== yjh_model_outputs_release rknn_outputs_release ference error! ret = %d\n", ret);
  }
}

void detection::yjh_model_uinit()
{
  int ret = pRknnCNN->model_uinit();
  if (ret > 0)
  {
    printf("=== yjh_model_uinit failed. ret = %d \n!", ret);
  }
}