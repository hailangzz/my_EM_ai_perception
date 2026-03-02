#include "segment.hpp"
#include <stdio.h>
#include <unistd.h>

Segment::Segment()
{
}

Segment::Segment(char *ModelPath, int ClassNum)
{
    int ret = SegmentInit(ModelPath, ClassNum);
}

Segment::~Segment()
{
    int ret = SegmentDeinit();
}

int Segment::SegmentInit(char *ModelPath, int ClassNum)
{
    int ret = 0;

    ClassNum_ = ClassNum;
    if (ClassNum_ < 2)
    {
        std::cout << "--- Error, SegmentInit Input ClassNum_ small than 2!" << std::endl;
        return 0;
    }

    SegmentationMaskForVision_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC3);

    for (int i = 1; i < ClassNum_; i++)
    {
        if (1 == i)
        {
            SegmentationMaskOne_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskOne_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (2 == i)
        {
            SegmentationMaskTwo_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskTwo_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (3 == i)
        {
            SegmentationMaskThree_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskThree_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (4 == i)
        {
            SegmentationMaskFour_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskFour_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (5 == i)
        {
            SegmentationMaskFive_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskFive_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else
        {
            while (ClassNum_ > 6)
            {
                std::cout << "--- Error, SegmentInit Input ClassNum Max is 6!" << std::endl;
                sleep(1);
            }
        }
    }

    if (NULL == PrtCnnModel_)
    {
        PrtCnnModel_ = new CnnModel();
    }

    if (NULL != PrtCnnModel_)
    {
        ret = PrtCnnModel_->CnnModelInit(ModelPath);
        while (ret < 0)
        {
            std::cout << "--- Error, SegmentInit model init error!" << std::endl;
            sleep(1);
        }
        std::cout << "--- Success, SegmentInit model init success!" << std::endl;
    }

    std::cout << "--- Success, SegmentInit init finished and success!" << std::endl;
    return 1;
}

int Segment::SegmentDeinit()
{
    int ret = 0;
    if (NULL != PrtCnnModel_)
    {
        ret = PrtCnnModel_->CnnModelUinit();
        if (ret <= 0)
        {
            std::cout << "--- Error, SegmentDeinit error!" << std::endl;
        }
        delete PrtCnnModel_;
        PrtCnnModel_ = NULL;
    }

    return 1;
}

int Segment::SegmentWork(cv::Mat &SrcImage)
{
    FrameIndex_ += 1;

    if (NULL == PrtCnnModel_)
    {
        std::cout << "--- Error, SegmentWork PrtCnnModel_ not init!" << std::endl;
        return 0;
    }

    int ret = 0;
    if ((0 == ImageWidth_ && 0 == ImageHeight_) || (ImageWidth_ != SrcImage.cols && ImageHeight_ != SrcImage.rows))
    {
        ImageWidth_ = SrcImage.cols;
        ImageHeight_ = SrcImage.rows;
    }

    if (FrameIndex_ < 5)
    {
        std::cout << "--- Notice, SegmentWork input ImageWidth_ = " << ImageWidth_ << ", ImageHeight_ = " << ImageHeight_ << std::endl;
    }

    if (ImageWidth_ < 100 || ImageHeight_ < 100)
    {
        std::cout << "--- Error, SegmentWork input image width or height is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnDataPreprocess(SrcImage);
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork DataPreprocess input SrcImage is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelInference();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork ModelInference is error!" << std::endl;
        return 0;
    }

    ret = SegmentModelPostProcess();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork ModelPostprocess is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelOutputsRelease();
    if (ret <= 0)
    {
        std::cout << "--- Segmentation CnnModelOutputsRelease error!" << std::endl;
        return 0;
    }

    ret = SegmentErodeDilatePostprocess();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork SegmentErodeDilatePostprocess is error!" << std::endl;
        return 0;
    }

    return 1;
}

int Segment::SegmentWork(cv::Mat &SrcImage, im_rect &Rect)
{
    FrameIndex_ += 1;

    if (NULL == PrtCnnModel_)
    {
        std::cout << "--- Error, SegmentWork PrtCnnModel_ not init!" << std::endl;
        return 0;
    }

    int ret = 0;
    if ((0 == ImageWidth_ && 0 == ImageHeight_) || (ImageWidth_ != SrcImage.cols && ImageHeight_ != SrcImage.rows))
    {
        ImageWidth_ = SrcImage.cols;
        ImageHeight_ = SrcImage.rows;
    }

    if (FrameIndex_ < 5)
    {
        std::cout << "--- Notice, SegmentWork input ImageWidth_ = " << ImageWidth_ << ", ImageHeight_ = " << ImageHeight_ << std::endl;
    }

    if (ImageWidth_ < 100 || ImageHeight_ < 100)
    {
        std::cout << "--- Error, SegmentWork input image width or height is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnDataPreprocess(SrcImage, Rect);
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork DataPreprocess input SrcImage is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelInference();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork ModelInference is error!" << std::endl;
        return 0;
    }

    ret = SegmentModelPostProcess();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork ModelPostprocess is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelOutputsRelease();
    if (ret <= 0)
    {
        printf("--- SegmentWork CnnModelOutputsRelease error! ret = %d\n", ret);
        return 0;
    }

    ret = SegmentErodeDilatePostprocess();
    if (ret <= 0)
    {
        std::cout << "--- Error, SegmentWork SegmentErodeDilatePostprocess is error!" << std::endl;
        return 0;
    }

    return 1;
}

int Segment::SegmentModelPostProcess()
{
    int8_t *pblob = (int8_t *)PrtCnnModel_->Outputs_[0].buf;

    int quant_zp = PrtCnnModel_->pRknnCNN_->out_zps[0];
    float quant_scale = PrtCnnModel_->pRknnCNN_->out_scales[0];

    int8_t MaxValue = 0;
    int8_t Output = 0;
    int MaxValueIndex = 0;

    for (int i = 1; i < ClassNum_; i++)
    {
        if (1 == i)
        {
            SegmentationMaskOne_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskOne_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (2 == i)
        {
            SegmentationMaskTwo_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskTwo_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (3 == i)
        {
            SegmentationMaskThree_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskThree_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (4 == i)
        {
            SegmentationMaskFour_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskFour_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
        else if (5 == i)
        {
            SegmentationMaskFive_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
            PostProcessingMaskFive_ = cv::Mat::zeros(ModelOutputHeight_, ModelOutputWidth_, CV_8UC1);
        }
    }

    for (int h = 0; h < ModelOutputHeight_; h++)
    {
        for (int w = 0; w < ModelOutputWidth_; w++)
        {
            for (int c = 0; c < ClassNum_; c++)
            {
                Output = pblob[ModelOutputHeight_ * ModelOutputWidth_ * c + h * ModelOutputWidth_ + w];
                if (0 == c)
                {
                    MaxValue = Output;
                    MaxValueIndex = c;
                }
                else
                {
                    if (Output > MaxValue)
                    {
                        MaxValue = Output;
                        MaxValueIndex = c;
                    }
                }
            }

            SegmentationMaskForVision_.at<cv::Vec3b>(h, w) = ColorLists[MaxValueIndex];

            if (1 == MaxValueIndex)
            {
                SegmentationMaskOne_.data[h * ModelOutputWidth_ + w] = 255;
            }

            if (2 == MaxValueIndex)
            {
                SegmentationMaskTwo_.data[h * ModelOutputWidth_ + w] = 255;
            }

            if (3 == MaxValueIndex)
            {
                SegmentationMaskThree_.data[h * ModelOutputWidth_ + w] = 255;
            }

            if (4 == MaxValueIndex)
            {
                SegmentationMaskFour_.data[h * ModelOutputWidth_ + w] = 255;
            }

            if (5 == MaxValueIndex)
            {
                SegmentationMaskFive_.data[h * ModelOutputWidth_ + w] = 255;
            }
        }
    }

    return 1;
}

int Segment::SegmentErodeDilatePostprocess()
{
    for (int i = 1; i < ClassNum_; i++)
    {
        if (1 == i)
        {
            cv::erode(SegmentationMaskOne_, PostProcessingMaskOne_, ErodeKernel_);
            cv::dilate(PostProcessingMaskOne_, PostProcessingMaskOne_, DilateKernel_);
        }
        else if (2 == i)
        {
            cv::erode(SegmentationMaskTwo_, PostProcessingMaskTwo_, ErodeKernel_);
            cv::dilate(PostProcessingMaskTwo_, PostProcessingMaskTwo_, DilateKernel_);
        }
        else if (3 == i)
        {
            cv::erode(SegmentationMaskThree_, PostProcessingMaskThree_, ErodeKernel_);
            cv::dilate(PostProcessingMaskThree_, PostProcessingMaskThree_, DilateKernel_);
        }
        else if (4 == i)
        {
            cv::erode(SegmentationMaskFour_, PostProcessingMaskFour_, ErodeKernel_);
            cv::dilate(PostProcessingMaskFour_, PostProcessingMaskFour_, DilateKernel_);
        }
        else if (5 == i)
        {
            cv::erode(SegmentationMaskFive_, PostProcessingMaskFive_, ErodeKernel_);
            cv::dilate(PostProcessingMaskFive_, PostProcessingMaskFive_, DilateKernel_);
        }
    }

    return 1;
}
