#include "classifier.hpp"
#include <unistd.h>

static float DeQntToF32(int8_t qnt, int zp, float scale)
{
  return ((float)qnt - (float)zp) * scale;
}

classifier::classifier()
{
}

classifier::classifier(int classnum)
{
  if (classnum <= 1)
  {
    printf("=== Error, classnum = %d is error.\n", classnum);
  }
  this->classnum = classnum;

  if (NULL == pRknnCNN)
  {
    pRknnCNN = new rknnCnn();
  }

  memset(inputs, 0, sizeof(inputs));
  memset(outputs, 0, sizeof(outputs));
}

classifier::~classifier()
{
}

// 模型初始化
void classifier::model_init(char *model_path)
{
  int ret = pRknnCNN->model_init(model_path);
  if (ret < 0)
  {
    printf("=== classifier model init error! ret=%d\n", ret);
  }

  // while(ret < 0)
  // {
  //    printf("classifier model init error! ret=%d\n", ret);
  //    sleep(1);
  // }
}

void classifier::data_preprocess(cv::Mat &srcImg)
{
  int ret = pRknnCNN->data_preprocess(srcImg, inputs);
  if (ret < 0)
  {
    printf("=== input normal failed! ret = %d\n", ret);
  }
}

void classifier::data_preprocess(cv::Mat &srcImg, im_rect &rect)
{
  int ret = pRknnCNN->data_preprocess(srcImg, rect, inputs);
  if (ret < 0)
  {
    printf("=== input normal failed! ret = %d\n", ret);
  }
}

void classifier::model_inference()
{
  int ret = pRknnCNN->model_inference(inputs, outputs);
  if (ret < 0)
  {
    printf("=== classifier model inference error! ret=%d\n", ret);
  }
}

void classifier::model_postprocess(std::vector<float> &classifyResult)
{
  int8_t *pblob = (int8_t *)outputs[0].buf;
  if (classnum <= 1)
  {
    printf("=== Error, classnum is error, classnum = %d\n", classnum);
  }

  int quant_zp = pRknnCNN->out_zps[0];
  float quant_scale = pRknnCNN->out_scales[0];
  float score = 0;
  float sotfmax_sum = 0;
  float sotfmax_max = 0;

  for (int i = 0; i < classnum; i++)
  {
    score = DeQntToF32(pblob[i], quant_zp, quant_scale);
    if (0 == i)
    {
      sotfmax_max = score;
    }
    else
    {
      if (score > sotfmax_max)
      {
        sotfmax_max = score;
      }
    }

    classifyResult.push_back(float(i));
    classifyResult.push_back(score);
  }

  for (int i = 1; i < classifyResult.size(); i += 2)
  {
    classifyResult[i] = exp(classifyResult[i] - sotfmax_max);
    sotfmax_sum += classifyResult[i];
  }

  for (int i = 1; i < classifyResult.size(); i += 2)
  {
    classifyResult[i] = classifyResult[i] / sotfmax_sum;
  }

  int ret = rknn_outputs_release(pRknnCNN->ctx, pRknnCNN->io_num.n_output, outputs);
  if (ret < 0)
  {
    printf("=== model_postprocess rknn_outputs_release ference error! ret = %d\n", ret);
  }
}

void classifier::model_uinit()
{
  int ret = pRknnCNN->model_uinit();
  if (ret > 0)
  {
    printf("=== yjh_model_uinit failed. ret = %d \n!", ret);
  }
}