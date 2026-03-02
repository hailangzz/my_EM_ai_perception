#ifndef _POSTPROCESS_HPP_
#define _POSTPROCESS_HPP_

#include <algorithm>
#include <stdint.h>
#include <stdio.h>
#include <vector>

// 2022-09-26 ZQ
typedef struct XYSTACK
{
    int s32Min;
    int s32Max;
} XYSTACK_S;

typedef struct
{
    float top;
    float left;
    float right;
    float bottom;
    float score;
    int classId;
} DetectRect;

/*** 处理的父类 **/
class PostProcessBase
{
public:
    PostProcessBase()
    {
        printf("--- Info, PostProcessBase constructor! \n");
    }
    virtual ~PostProcessBase()
    {
        printf("---  PostProcessBase Destructor! \n");
    }
    virtual int GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects) = 0;
    PostProcessBase(const PostProcessBase &) = delete;
    PostProcessBase &operator=(const PostProcessBase &) = delete;
};

/*** Yolov7后处理 ***/
class GetDetectRectYolov7 : public PostProcessBase
{
public:
    GetDetectRectYolov7();
    GetDetectRectYolov7(int classNum);
    ~GetDetectRectYolov7();
    int GridCellInit();
    float Sigmoid_conf(float x);
    float Sigmoid_reg(float x);
    int GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects);

private:
    int class_num = 4;
    float input_w = 640;
    float input_h = 480;

    int output_head = 3;
    int anchor_num = 3;

    int cell_size[3][2] = {{60, 80}, {30, 40}, {15, 20}};

    int anchor_grid[3][3][2] = {{{10, 13}, {16, 30}, {33, 23}},
                                {{30, 61}, {62, 45}, {59, 119}},
                                {{116, 90}, {156, 198}, {373, 326}}};

    int stride[3] = {8, 16, 32};
    int grid_cell[3][80][80][2] = {0};

    float nmsThresh = 0.4;
    float object_thresh[10] = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5};

    XYSTACK_S pstStack[18900];

    bool grid_cell_init = true;
};

// yolov6 2.0
class GetResultRectYolov6v2 : public PostProcessBase
{
public:
    GetResultRectYolov6v2();

    GetResultRectYolov6v2(int classNum);

    ~GetResultRectYolov6v2();

    int GenerateMeshgrid();

    int GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects);

    float sigmoid(float x);

private:
    std::vector<float> meshgrid;

    int class_num = 2;
    int headNum = 3;

    int input_w = 640;
    int input_h = 352;
    int strides[3] = {8, 16, 32};
    int mapSize[3][2] = {{44, 80}, {22, 40}, {11, 20}};

    float nmsThresh = 0.45;
    float objectThresh[3][5] = {{0.65, 0.84, 0.65, 0.65, 0.65}, {0.69, 0.88, 0.69, 0.69, 0.69}, {0.71, 0.92, 0.71, 0.71, 0.71}};

    XYSTACK_S pstStack[2000];
};

// yolov8
class GetResultRectYolov8 : public PostProcessBase
{
public:
    GetResultRectYolov8();

    GetResultRectYolov8(int classNum);

    ~GetResultRectYolov8();

    int GenerateMeshgrid();

    int GetConvDetectionResult(int8_t **pBlob, std::vector<int> &qnt_zp, std::vector<float> &qnt_scale, std::vector<float> &DetectiontRects);

    float sigmoid(float x);

private:
    std::vector<float> meshgrid;

    int class_num = 2;
    int headNum = 3;

    int input_w = 640;
    int input_h = 352;
    int strides[3] = {8, 16, 32};
    int mapSize[3][2] = {{44, 80}, {22, 40}, {11, 20}};

    std::vector<float> regdfl;
    float regdeq[16] = {0};

    float nmsThresh = 0.45;
    float objectThresh[3][5] = {{0.65, 0.79, 0.65, 0.65, 0.65}, {0.69, 0.85, 0.69, 0.69, 0.69}, {0.71, 0.89, 0.71, 0.71, 0.71}};
};

#endif
