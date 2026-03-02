#include "postprocess.hpp"
#include <math.h>
#include <stdio.h>
#include <vector>

// 2022-09-26 ZQ
#define YJH_MAX(a, b) ((a) > (b) ? (a) : (b))
#define YJH_MIN(a, b) ((a) < (b) ? (a) : (b))

static inline float fast_exp(float x)
{
    // return exp(x);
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

static inline float IOU(float XMin1, float YMin1, float XMax1, float YMax1, float XMin2, float YMin2, float XMax2, float YMax2)
{
    float Inter = 0;
    float Total = 0;
    float XMin = 0;
    float YMin = 0;
    float XMax = 0;
    float YMax = 0;
    float Area1 = 0;
    float Area2 = 0;
    float InterWidth = 0;
    float InterHeight = 0;

    XMin = YJH_MAX(XMin1, XMin2);
    YMin = YJH_MAX(YMin1, YMin2);
    XMax = YJH_MIN(XMax1, XMax2);
    YMax = YJH_MIN(YMax1, YMax2);

    InterWidth = XMax - XMin;
    InterHeight = YMax - YMin;

    InterWidth = (InterWidth >= 0) ? InterWidth : 0;
    InterHeight = (InterHeight >= 0) ? InterHeight : 0;

    Inter = InterWidth * InterHeight;

    Area1 = (XMax1 - XMin1) * (YMax1 - YMin1);
    Area2 = (XMax2 - XMin2) * (YMax2 - YMin2);

    Total = Area1 + Area2 - Inter;

    return float(Inter) / float(Total);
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

#if 0
							tx = DeQnt2F32(output[((gs*a + 0) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale);
							ty = DeQnt2F32(output[((gs*a + 1) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale);
							tw = DeQnt2F32(output[((gs*a + 2) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale);
							th = DeQnt2F32(output[((gs*a + 3) * cell_size[head][0] * cell_size[head][1]) + h * cell_size[head][1] + w], quant_zp, quant_scale);

							cx = (Sigmoid_reg(tx) * 2.0 - 0.5 + grid_cell[head][h][w][0]) * stride[head];
							cy = (Sigmoid_reg(ty) * 2.0 - 0.5 + grid_cell[head][h][w][1]) * stride[head];
							cw = pow(Sigmoid_reg(tw) * 2.0, 2) * anchor_grid[head][a][0];
							ch = pow(Sigmoid_reg(th) * 2.0, 2) * anchor_grid[head][a][1];
#endif

                            xmin = (cx - cw / 2);
                            ymin = (cy - ch / 2);
                            xmax = (cx + cw / 2);
                            ymax = (cy + ch / 2);

                            tmp_rect.left = xmin / input_w;
                            tmp_rect.top = ymin / input_h;
                            tmp_rect.right = xmax / input_w;
                            tmp_rect.bottom = ymax / input_h;
                            tmp_rect.score = conf;
                            tmp_rect.classId = cl;

                            if (tmp_rect.left < 0 || tmp_rect.top < 0 || tmp_rect.right > 1 || tmp_rect.bottom > 1 || tmp_rect.left == tmp_rect.right || tmp_rect.top == tmp_rect.bottom)
                            {
                                continue;
                            }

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
    float cls_max = 0;
    int cls_index = 0;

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
                    if (1 == class_num)
                    {
                        cls_max = sigmoid(DeQnt2F32(cls[0 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_cls, quant_scale_cls));
                        cls_index = 0;
                    }
                    else
                    {
                        for (int cl = 0; cl < class_num; cl++)
                        {
                            cls_val = cls[cl * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w];

                            if (0 == cl)
                            {
                                cls_max = cls_val;
                                cls_index = cl;
                            }
                            else
                            {
                                if (cls_val > cls_max)
                                {
                                    cls_max = cls_val;
                                    cls_index = cl;
                                }
                            }
                        }
                        cls_max = sigmoid(DeQnt2F32(cls_max, quant_zp_cls, quant_scale_cls));
                    }

                    if (cls_max > objectThresh[index][cl])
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
                            temp.left = xmin / input_w;
                            temp.top = ymin / input_h;
                            temp.right = xmax / input_w;
                            temp.bottom = ymax / input_h;
                            temp.classId = cls_index;
                            temp.score = cls_max;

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
        printf("=== yolov8 Meshgrid  Generate failed! \n");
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

    printf("=== yolov8 Meshgrid  Generate success! \n");

    return ret;
}

int GetResultRectYolov8::GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects)
{
    int ret = 0;
    if (meshgrid.empty())
    {
        ret = GenerateMeshgrid();
    }

    int gridIndex = -2;
    float xmin = 0, ymin = 0, xmax = 0, ymax = 0;
    float cls_val = 0;
    float cls_max = 0;
    int cls_index = 0;

    int quant_zp_cls = 0, quant_zp_reg = 0;
    float quant_scale_cls = 0, quant_scale_reg = 0;

    float sfsum = 0;
    float locval = 0;
    float locvaltemp = 0;

    DetectRect recttemp;
    std::vector<DetectRect> detectRects;

    for (int index = 0; index < headNum; index++)
    {
        int8_t *reg = (int8_t *)pBlob[index * 2 + 0];
        int8_t *cls = (int8_t *)pBlob[index * 2 + 1];

        quant_zp_reg = qnt_zp[index * 2 + 0];
        quant_zp_cls = qnt_zp[index * 2 + 1];

        quant_scale_reg = qnt_scale[index * 2 + 0];
        quant_scale_cls = qnt_scale[index * 2 + 1];

        for (int h = 0; h < mapSize[index][0]; h++)
        {
            for (int w = 0; w < mapSize[index][1]; w++)
            {
                gridIndex += 2;

                if (1 == class_num)
                {
                    cls_max = sigmoid(DeQnt2F32(cls[0 * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_cls, quant_scale_cls));
                    cls_index = 0;
                }
                else
                {
                    for (int cl = 0; cl < class_num; cl++)
                    {
                        cls_val = cls[cl * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w];

                        if (0 == cl)
                        {
                            cls_max = cls_val;
                            cls_index = cl;
                        }
                        else
                        {
                            if (cls_val > cls_max)
                            {
                                cls_max = cls_val;
                                cls_index = cl;
                            }
                        }
                    }
                    cls_max = sigmoid(DeQnt2F32(cls_max, quant_zp_cls, quant_scale_cls));
                }

                if (cls_max > objectThresh[index][cls_index])
                {
                    regdfl.clear();
                    for (int lc = 0; lc < 4; lc++)
                    {
                        sfsum = 0;
                        locval = 0;
                        for (int df = 0; df < 16; df++)
                        {
                            locvaltemp = exp(DeQnt2F32(reg[((lc * 16) + df) * mapSize[index][0] * mapSize[index][1] + h * mapSize[index][1] + w], quant_zp_reg, quant_scale_reg));
                            regdeq[df] = locvaltemp;
                            sfsum += locvaltemp;
                        }
                        for (int df = 0; df < 16; df++)
                        {
                            locvaltemp = regdeq[df] / sfsum;
                            locval += locvaltemp * df;
                        }

                        regdfl.push_back(locval);
                    }

                    xmin = (meshgrid[gridIndex + 0] - regdfl[0]) * strides[index];
                    ymin = (meshgrid[gridIndex + 1] - regdfl[1]) * strides[index];
                    xmax = (meshgrid[gridIndex + 0] + regdfl[2]) * strides[index];
                    ymax = (meshgrid[gridIndex + 1] + regdfl[3]) * strides[index];

                    xmin = xmin > 0 ? xmin : 0;
                    ymin = ymin > 0 ? ymin : 0;
                    xmax = xmax < input_w ? xmax : input_w;
                    ymax = ymax < input_h ? ymax : input_h;

                    if (xmin >= 0 && ymin >= 0 && xmax <= input_w && ymax <= input_h)
                    {
                        recttemp.left = xmin / input_w;
                        recttemp.top = ymin / input_h;
                        recttemp.right = xmax / input_w;
                        recttemp.bottom = ymax / input_h;

                        recttemp.classId = cls_index;
                        recttemp.score = cls_max;
                        detectRects.push_back(recttemp);
                    }
                }
            }
        }
    }

    if (detectRects.empty())
    {
        return 0;
    }

    std::sort(detectRects.begin(), detectRects.end(), [](DetectRect &Rect1, DetectRect &Rect2) -> bool
              { return (Rect1.score > Rect2.score); });

    float xmin1 = 0, ymin1 = 0, xmax1 = 0, ymax1 = 0, score = 0, xmin2 = 0, ymin2 = 0, xmax2 = 0, ymax2 = 0;
    int classId = 0;
    float iou = 0;

    for (int i = 0; i < detectRects.size(); ++i)
    {
        xmin1 = detectRects[i].left;
        ymin1 = detectRects[i].top;
        xmax1 = detectRects[i].right;
        ymax1 = detectRects[i].bottom;
        classId = detectRects[i].classId;
        score = detectRects[i].score;

        if (classId != -1)
        {
            // 将检测结果按照classId、score、xmin1、ymin1、xmax1、ymax1 的格式存放在vector<float>中
            DetectiontRects.push_back(float(classId));
            DetectiontRects.push_back(float(score));
            DetectiontRects.push_back(float(xmin1));
            DetectiontRects.push_back(float(ymin1));
            DetectiontRects.push_back(float(xmax1));
            DetectiontRects.push_back(float(ymax1));

            for (int j = i + 1; j < detectRects.size(); ++j)
            {
                xmin2 = detectRects[j].left;
                ymin2 = detectRects[j].top;
                xmax2 = detectRects[j].right;
                ymax2 = detectRects[j].bottom;
                iou = IOU(xmin1, ymin1, xmax1, ymax1, xmin2, ymin2, xmax2, ymax2);
                if (iou > nmsThresh)
                {
                    detectRects[j].classId = -1;
                }
            }
        }
    }

    return ret;
}
