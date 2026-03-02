#include "postprocess.hpp"
#include <math.h>
#include <stdio.h>
#include <vector>

// 2022-09-26 ZQ
#define YJH_MAX(a, b) ((a) > (b) ? (a) : (b))
#define YJH_MIN(a, b) ((a) < (b) ? (a) : (b))

static inline float fast_exp(float x)
{
  union
  {
    uint32_t i;
    float f;
  } v;
  v.i = (12102203.1616540672 * x + 1064807160.56887296);
  return v.f;
}

static inline void Argswap(DetectRect *ps32Src1, DetectRect *ps32Src2)
{
  int i = 0;
  DetectRect u32Tmp = {0};
  for (i = 0; i < 1; i++)
  {
    u32Tmp = ps32Src1[i];
    ps32Src1[i] = ps32Src2[i];
    ps32Src2[i] = u32Tmp;
  }
}

static inline int QuickSort(DetectRect *ps32Array, int s32Low, int s32High, XYSTACK_S *pstStack, int u32MaxNum)
{
  int i = s32Low;
  int j = s32High;
  int s32Top = 0;
  float s32KeyConfidence = ps32Array[s32Low].score;
  pstStack[s32Top].s32Min = s32Low;
  pstStack[s32Top].s32Max = s32High;

  while (s32Top > -1)
  {
    s32Low = pstStack[s32Top].s32Min;
    s32High = pstStack[s32Top].s32Max;
    i = s32Low;
    j = s32High;
    s32Top--;

    s32KeyConfidence = ps32Array[s32Low].score;

    while (i < j)
    {
      while ((i < j) && (s32KeyConfidence > ps32Array[j].score))
      {
        j--;
      }
      if (i < j)
      {
        Argswap(&ps32Array[i], &ps32Array[j]);
        i++;
      }

      while ((i < j) && (s32KeyConfidence < ps32Array[i].score))
      {
        i++;
      }
      if (i < j)
      {
        Argswap(&ps32Array[i], &ps32Array[j]);
        j--;
      }
    }

    if (s32Low <= u32MaxNum)
    {
      if (s32Low < i - 1)
      {
        s32Top++;
        pstStack[s32Top].s32Min = s32Low;
        pstStack[s32Top].s32Max = i - 1;
      }

      if (s32High > i + 1)
      {
        s32Top++;
        pstStack[s32Top].s32Min = i + 1;
        pstStack[s32Top].s32Max = s32High;
      }
    }
  }
  return 0;
}

static inline float IOU(float xmin0, float ymin0, float xmax0, float ymax0, float xmin1, float ymin1, float xmax1, float ymax1)
{
  float w = std::max(0.f, std::min(xmax0, xmax1) - std::max(xmin0, xmin1));
  float h = std::max(0.f, std::min(ymax0, ymax1) - std::max(ymin0, ymin1));
  float i = w * h;
  float u = (xmax0 - xmin0) * (ymax0 - ymin0) + (xmax1 - xmin1) * (ymax1 - ymin1) - i;
  return (i / u) <= 0 ? 0 : (i / u);
}

static float DeQnt2F32(int8_t qnt, int zp, float scale)
{
  return ((float)qnt - (float)zp) * scale;
}

/*** Yolov7后处理 ***/
GetDetectRectYolov7::GetDetectRectYolov7()
{
}

GetDetectRectYolov7::GetDetectRectYolov7(int classNum)
{
  this->class_num = classNum;
}

GetDetectRectYolov7::~GetDetectRectYolov7()
{
}

/*****************************************************************************
* Prototype :   gridCellInit
* Description : this function is used to init gridcell of YOLOv7
* Input :
* out   : gridCell

* 1. Date : 2022-09-15
* Author :  ZQ
* Modification : Create
*****************************************************************************/
int GetDetectRectYolov7::GridCellInit()
{
  if (grid_cell_init)
  {
    for (int i = 0; i < output_head; ++i)
    {
      for (int w = 0; w < cell_size[i][1]; ++w)
      {
        for (int h = 0; h < cell_size[i][0]; ++h)
        {
          grid_cell[i][h][w][0] = w;
          grid_cell[i][h][w][1] = h;
        }
      }
    }
    grid_cell_init = false;
  }
  return 0;
}

float GetDetectRectYolov7::Sigmoid_conf(float x)
{
  return 1 / (1 + fast_exp(-x));
}

float GetDetectRectYolov7::Sigmoid_reg(float x)
{
  return 1 / (1 + exp(-x));
}

/*****************************************************************************
 * Prototype :   GetConvDetectionResult
 * Description : this function is used to Get detection result of YOLOv7
 * Input :       int**    pBlob                  [IN]   output of model
 *			    vector   DetectiontRects        [OUT]  boxes of prediction
 *
 * 1. Date : 2022-09-15
 * Author :  ZQ
 * Modification : Create
 *****************************************************************************/
int GetDetectRectYolov7::GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects)
{
  if (grid_cell_init)
  {
    int ret = GridCellInit();
  }

  DetectRect tmp_rect;

  const int maxinum_nms = 500;
  DetectRect result[maxinum_nms] = {0};
  unsigned int res_index = 0;

  float conf_scale = 0, conf = 0;
  float cx = 0, cy = 0, cw = 0, ch = 0, xmin = 0, ymin = 0, xmax = 0, ymax = 0;
  // float tx = 0, ty = 0, tw = 0, th = 0;

  int quant_zp = 0;
  float quant_scale = 0;
  float conf_temp = 0.0;

  int gs = 4 + 1 + class_num;

  for (int head = 0; head < output_head; ++head)
  {
    int8_t *output = (int8_t *)pBlob[head];
    quant_zp = qnt_zp[head];
    quant_scale = qnt_scale[head];

    for (int h = 0; h < cell_size[head][0]; ++h)
    {
      for (int w = 0; w < cell_size[head][1]; ++w)
      {
        for (int a = 0; a < anchor_num; ++a)
        {
          conf_scale = Sigmoid_conf(DeQnt2F32(output[((gs * a + 4) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale));

          for (int cl = 0; cl < class_num; ++cl)
          {
            if (class_num > 1)
            {
              conf = Sigmoid_conf(DeQnt2F32(output[((gs * a + 5 + cl) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale)) * conf_scale;
            }
            else
            {
              conf = conf_scale;
            }

            conf_temp = object_thresh[cl];

            if (1 == head)
            {
              conf_temp += 0.1;
            }
            if (2 == head)
            {
              conf_temp += 0.15;
            }

            if (conf > conf_temp)
            {
              cx = (Sigmoid_reg(DeQnt2F32(output[((gs * a + 0) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale)) * 2.0 - 0.5 + grid_cell[head][h][w][0]) * stride[head];
              cy = (Sigmoid_reg(DeQnt2F32(output[((gs * a + 1) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale)) * 2.0 - 0.5 + grid_cell[head][h][w][1]) * stride[head];
              cw = pow(Sigmoid_reg(DeQnt2F32(output[((gs * a + 2) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale)) * 2.0, 2) * anchor_grid[head][a][0];
              ch = pow(Sigmoid_reg(DeQnt2F32(output[((gs * a + 3) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale)) * 2.0, 2) * anchor_grid[head][a][1];

              xmin = (cx - cw / 2);
              ymin = (cy - ch / 2);
              xmax = (cx + cw / 2);
              ymax = (cy + ch / 2);

              // tmp_rect.left = xmin / input_w;
              // tmp_rect.top = ymin / input_h;
              // tmp_rect.right = xmax / input_w;
              // tmp_rect.bottom = ymax / input_h;

              tmp_rect.left = xmin;
              tmp_rect.top = ymin;
              tmp_rect.right = xmax;
              tmp_rect.bottom = ymax;
              tmp_rect.score = conf;
              tmp_rect.classId = cl;

              if (tmp_rect.left == tmp_rect.right || tmp_rect.top == tmp_rect.bottom)
              {
                continue;
              }

              tmp_rect.left = tmp_rect.left < 0 ? 0 : tmp_rect.left;
              tmp_rect.top = tmp_rect.top < 0 ? 0 : tmp_rect.top;
              tmp_rect.right = tmp_rect.right > 1 ? 1 : tmp_rect.right;
              tmp_rect.bottom = tmp_rect.bottom > 1 ? 1 : tmp_rect.bottom;

              if (res_index >= maxinum_nms)
              {
                break;
              }
              result[res_index++] = tmp_rect;
            }
          }
        }
      }
    }
  }

  int topK = 100;
  int topKmin = (res_index < topK ? res_index : topK);
  if (res_index > 0)
  {
    QuickSort(result, 0, res_index, pstStack, topKmin);

    for (int i = 0; i < topKmin; ++i)
    {
      float xmin1 = result[i].left;
      float ymin1 = result[i].top;
      float xmax1 = result[i].right;
      float ymax1 = result[i].bottom;
      int classId = result[i].classId;

      if (result[i].classId != -1)
      {
        // 将检测结果按照classId、score、xmin1、ymin1、xmax1、ymax1 的格式存放在vector<float>中
        DetectiontRects.push_back(float(classId));
        DetectiontRects.push_back(result[i].score);
        DetectiontRects.push_back(float(xmin1));
        DetectiontRects.push_back(float(ymin1));
        DetectiontRects.push_back(float(xmax1));
        DetectiontRects.push_back(float(ymax1));

        for (int j = i + 1; j < topKmin; ++j)
        {
          // if(result[j].classId == classId)
          {
            float xmin2 = result[j].left;
            float ymin2 = result[j].top;
            float xmax2 = result[j].right;
            float ymax2 = result[j].bottom;
            float iou = IOU(xmin1, ymin1, xmax1, ymax1, xmin2, ymin2, xmax2, ymax2);
            if (iou > nmsThresh)
            {
              result[j].classId = -1;
            }
          }
        }
      }
    }
  }

  // printf("=== postprocess object num = %d\n", int(DetectiontRects.size() / 6));
  return 0;
}

/****** yolov6v2 ****/
GetResultRectYolov6v2::GetResultRectYolov6v2()
{
}

GetResultRectYolov6v2::GetResultRectYolov6v2(int classNum)
{
  this->class_num = classNum;
}

GetResultRectYolov6v2::~GetResultRectYolov6v2()
{
}

float GetResultRectYolov6v2::sigmoid(float x)
{
  return 1 / (1 + fast_exp(-x));
}

int GetResultRectYolov6v2::GenerateMeshgrid()
{
  int ret = 0;
  if (headNum == 0)
  {
    printf("=== Yolov6v2 Meshgrid  Generate failed! \n");
  }

  for (int index = 0; index < headNum; index++)
  {
    for (int i = 0; i < mapSize[index][0]; i++)
    {
      for (int j = 0; j < mapSize[index][1]; j++)
      {
        meshgrid.push_back(float(j + 0.5));
        meshgrid.push_back(float(i + 0.5));
      }
    }
  }

  printf("=== Yolov6v2 Meshgrid  Generate success! \n");

  return ret;
}

int GetResultRectYolov6v2::GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects)
{
  int ret = 0;
  if (meshgrid.empty())
  {
    ret = GenerateMeshgrid();
  }

  const int maxinum_nms = 500;
  DetectRect res[maxinum_nms] = {0};
  int res_index = 0;

  int gridIndex = -2;

  float xmin = 0, ymin = 0, xmax = 0, ymax = 0;
  float cls_val = 0;

  int quant_zp_cls = 0, quant_zp_reg = 0;
  float quant_scale_cls = 0, quant_scale_reg = 0;

  for (int index = 0; index < headNum; index++)
  {
    int8_t *cls = (int8_t *)pBlob[index * 2 + 0];
    int8_t *reg = (int8_t *)pBlob[index * 2 + 1];

    quant_zp_cls = qnt_zp[index * 2 + 0];
    quant_zp_reg = qnt_zp[index * 2 + 1];

    quant_scale_cls = qnt_scale[index * 2 + 0];
    quant_scale_reg = qnt_scale[index * 2 + 1];

    for (int h = 0; h < mapSize[index][0]; h++)
    {
      for (int w = 0; w < mapSize[index][1]; w++)
      {
        gridIndex += 2;

        for (int cl = 0; cl < class_num; cl++)
        {
          cls_val = sigmoid(DeQnt2F32(cls[cl * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_cls, quant_scale_cls));

          if (cls_val > objectThresh[cl])
          {
            xmin = (meshgrid[gridIndex + 0] - DeQnt2F32(reg[0 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg)) * strides[index];
            ymin = (meshgrid[gridIndex + 1] - DeQnt2F32(reg[1 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg)) * strides[index];
            xmax = (meshgrid[gridIndex + 0] + DeQnt2F32(reg[2 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg)) * strides[index];
            ymax = (meshgrid[gridIndex + 1] + DeQnt2F32(reg[3 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg)) * strides[index];

            xmin = xmin > 0 ? xmin : 0;
            ymin = ymin > 0 ? ymin : 0;
            xmax = xmax < input_w ? xmax : input_w;
            ymax = ymax < input_h ? ymax : input_h;

            if (xmin >= 0 && ymin >= 0 && xmax <= input_w && ymax <= input_h)
            {
              DetectRect temp;
              temp.left = xmin;
              temp.top = ymin;
              temp.right = xmax;
              temp.bottom = ymax;
              temp.classId = cl;
              temp.score = cls_val;

              if (res_index >= maxinum_nms)
              {
                break;
              }
              res[res_index++] = temp;
            }
          }
        }
      }
    }
  }

  int topK = 100;
  int topKmin = (res_index < topK ? res_index : topK);
  if (res_index > 0)
  {
    QuickSort(res, 0, res_index, pstStack, topKmin);

    for (int i = 0; i < topKmin; ++i)
    {
      float xmin1 = res[i].left;
      float ymin1 = res[i].top;
      float xmax1 = res[i].right;
      float ymax1 = res[i].bottom;
      int classId = res[i].classId;

      if (res[i].classId != -1)
      {
        // 将检测结果按照classId、score、xmin1、ymin1、xmax1、ymax1 的格式存放在vector<float>中
        DetectiontRects.push_back(float(classId));
        DetectiontRects.push_back(res[i].score);
        DetectiontRects.push_back(float(xmin1));
        DetectiontRects.push_back(float(ymin1));
        DetectiontRects.push_back(float(xmax1));
        DetectiontRects.push_back(float(ymax1));

        for (int j = i + 1; j < topKmin; ++j)
        {
          float xmin2 = res[j].left;
          float ymin2 = res[j].top;
          float xmax2 = res[j].right;
          float ymax2 = res[j].bottom;
          float iou = IOU(xmin1, ymin1, xmax1, ymax1, xmin2, ymin2, xmax2, ymax2);
          if (iou > nmsThresh)
          {
            res[j].classId = -1;
          }
        }
      }
    }
  }
  return ret;
}

/****** yolov8 ****/

GetResultRectYolov8::GetResultRectYolov8()
{
}

GetResultRectYolov8::GetResultRectYolov8(int classNum)
{
  this->class_num = classNum;
}

GetResultRectYolov8::~GetResultRectYolov8()
{
}

float GetResultRectYolov8::sigmoid(float x)
{
  return 1 / (1 + fast_exp(-x));
}

int GetResultRectYolov8::GenerateMeshgrid()
{
  int ret = 0;
  if (headNum == 0)
  {
    printf("=== Yolov8 Meshgrid  Generate failed! \n");
  }

  for (int index = 0; index < headNum; index++)
  {
    for (int i = 0; i < mapSize[index][0]; i++)
    {
      for (int j = 0; j < mapSize[index][1]; j++)
      {
        meshgrid.push_back(float(j + 0.5));
        meshgrid.push_back(float(i + 0.5));
      }
    }
  }

  printf("=== Yolov8 Meshgrid  Generate success! \n");

  return ret;
}

int GetResultRectYolov8::GetDflResult(float *Reg64, float *ltrb)
{
  for (int row = 0; row < 4; row++)
  {
    float Exp16[16];
    float ExpSum = 0;
    float AccSum = 0;
    for (int col = 0; col < 16; col++)
    {
      Exp16[col] = exp(Reg64[row * 16 + col]);
      ExpSum += Exp16[col];
    }
    for (int col = 0; col < 16; col++)
    {
      AccSum += Exp16[col] / ExpSum * col;
    }
    ltrb[row] = AccSum;
  }
  return 1;
}

int GetResultRectYolov8::GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects)
{
  int ret = 0;
  if (meshgrid.empty())
  {
    ret = GenerateMeshgrid();
  }

  const int maxinum_nms = 500;

  std::vector<DetectRect> res;
  int gridIndex = -2, ClsIndex = -1;

  float ClsProb = 0.0, ClsProbTemp = 0.0, ClsProbMax = 0.0;

  float ltrb[4] = {0};
  float Reg64[64] = {0};

  int quant_zp_cls = 0, quant_zp_reg = 0;
  float quant_scale_cls = 0, quant_scale_reg = 0;

  float xmin = 0, ymin = 0, xmax = 0, ymax = 0;

  for (int index = 0; index < headNum; index++)
  {
    int8_t *reg = (int8_t *)pBlob[index * 2 + 0];
    int8_t *cls = (int8_t *)pBlob[index * 2 + 1];

    quant_zp_reg = qnt_zp[index * 2 + 0];
    quant_zp_cls = qnt_zp[index * 2 + 1];

    quant_scale_reg = qnt_scale[index * 2 + 0];
    quant_scale_cls = qnt_scale[index * 2 + 1];

    int grid_len = mapSize[index][0] * mapSize[index][1];

    for (int h = 0; h < mapSize[index][0]; h++)
    {
      for (int w = 0; w < mapSize[index][1]; w++)
      {
        gridIndex += 2;
        ClsProb = 0.0;
        ClsIndex = -1;

        if (1 == class_num)
        {
          ClsProb = sigmoid(DeQnt2F32(cls[0 * grid_len + h * mapSize[index][1] + w], quant_zp_cls, quant_scale_cls));
          ClsIndex = 0;
        }
        else
        {
          ClsProbTemp = 0.0;
          for (int i = 0; i < class_num; i++)
          {
            ClsProbTemp = cls[i * grid_len + h * mapSize[index][1] + w];
            if (0 == i)
            {
              ClsProbMax = ClsProbTemp;
              ClsIndex = i;
            }
            else
            {
              if (ClsProbMax < ClsProbTemp)
              {
                ClsProbMax = ClsProbTemp;
                ClsIndex = i;
              }
            }
          }
          ClsProb = sigmoid(DeQnt2F32(ClsProbMax, quant_zp_cls, quant_scale_cls));
        }

        // decode reg
        if (ClsProb > objectThresh[index][ClsIndex])
        {
          for (int i = 0; i < 64; i++)
          {
            Reg64[i] = DeQnt2F32(reg[i * grid_len + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg);
          }
          int Ret = GetDflResult(Reg64, ltrb);
          xmin = (meshgrid[gridIndex + 0] - ltrb[0]) * strides[index];
          ymin = (meshgrid[gridIndex + 1] - ltrb[1]) * strides[index];
          xmax = (meshgrid[gridIndex + 0] + ltrb[2]) * strides[index];
          ymax = (meshgrid[gridIndex + 1] + ltrb[3]) * strides[index];

          xmin = xmin > 0 ? xmin : 0;
          ymin = ymin > 0 ? ymin : 0;
          xmax = xmax < input_w ? xmax : input_w;
          ymax = ymax < input_h ? ymax : input_h;

          if (xmin >= 0 && ymin >= 0 && xmax <= input_w && ymax <= input_h)
          {
            DetectRect temp = {0};
            temp.left = xmin;
            temp.top = ymin;
            temp.right = xmax;
            temp.bottom = ymax;
            temp.classId = ClsIndex;
            temp.score = ClsProb;

            if (res.size() >= maxinum_nms)
            {
              break;
            }
            res.push_back(temp);
          }
        }
      }
    }
  }

  int topK = 100;
  int topKmin = res.size() < topK ? res.size() : topK;
  if (res.size() >= 2)
  {
    std::sort(res.begin(), res.end(), [](DetectRect &Rect1, DetectRect &Rect2) -> bool
              { return (Rect1.score > Rect2.score); });
    for (int i = 0; i < topKmin; i++)
    {
      float xmin1 = res[i].left;
      float ymin1 = res[i].top;
      float xmax1 = res[i].right;
      float ymax1 = res[i].bottom;
      int classId = res[i].classId;

      if (res[i].classId != -1)
      {
        DetectiontRects.push_back(float(classId));
        DetectiontRects.push_back(float(res[i].score));
        DetectiontRects.push_back(float(xmin1));
        DetectiontRects.push_back(float(ymin1));
        DetectiontRects.push_back(float(xmax1));
        DetectiontRects.push_back(float(ymax1));

        for (int j = i + 1; j < topKmin; ++j)
        {
          float xmin2 = res[j].left;
          float ymin2 = res[j].top;
          float xmax2 = res[j].right;
          float ymax2 = res[j].bottom;
          float iou = IOU(xmin1, ymin1, xmax1, ymax1, xmin2, ymin2, xmax2, ymax2);
          if (iou > nmsThresh)
          {
            res[j].classId = -1;
          }
        }
      }
    }
  }
  res.clear();
  return 0;
}