#include "cnn_model.hpp"
#include <unistd.h>

CnnModel::CnnModel()
{
    if (NULL == pRknnCNN_)
    {
        pRknnCNN_ = new rknnCnn();
    }

    memset(Inputs_, 0, sizeof(Inputs_));
    memset(Outputs_, 0, sizeof(Outputs_));
}

CnnModel::~CnnModel()
{
}

int CnnModel::CnnModelInit(char *ModelPath)
{
    int ret = pRknnCNN_->model_init(ModelPath);
    if (ret <= 0)
    {
        printf("CnnModelInit model init error! ret=%d\n", ret);
        return 0;
    }

    return 1;
}

int CnnModel::CnnDataPreprocess(cv::Mat &SrcImg)
{
    int ret = pRknnCNN_->data_preprocess(SrcImg, Inputs_);
    if (ret <= 0)
    {
        printf("=== CnnDataPreprocess input srcImg failed! ret = %d\n", ret);
        return 0;
    }

    return 1;
}

int CnnModel::CnnDataPreprocess(cv::Mat &SrcImg, im_rect &Rect)
{
    int ret = pRknnCNN_->data_preprocess(SrcImg, Rect, Inputs_);
    if (ret <= 0)
    {
        printf("=== CnnDataPreprocess input srcImg or rect failed! ret = %d\n", ret);
        return 0;
    }

    return 1;
}

int CnnModel::CnnModelInference()
{
    int ret = pRknnCNN_->model_inference(Inputs_, Outputs_);
    if (ret <= 0)
    {
        printf("=== CnnModelInference error! ret=%d\n", ret);
        return 0;
    }

    return 1;
}

int CnnModel::CnnModelOutputsRelease()
{
    int ret = pRknnCNN_->model_outputs_release(Outputs_);
    if (ret <= 0)
    {
        printf("=== CnnModelOutputsRelease error! ret = %d\n", ret);
        return 0;
    }

    return 1;
}

int CnnModel::CnnModelUinit()
{
    int ret = pRknnCNN_->model_uinit();
    if (ret <= 0)
    {
        printf("=== CnnModelUinit failed. ret = %d \n!", ret);
        return 0;
    }

    return 1;
}