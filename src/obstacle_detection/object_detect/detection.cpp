#include "detection.hpp"
#include <stdio.h>
#include <unistd.h>

Detector::Detector()
{
}

Detector::Detector(char *ModelPath, int ClassNum)
{
    int ret = DetectorInit(ModelPath, ClassNum);
}

Detector::~Detector()
{
    int ret = DetectorDeinit();
}

int Detector::DetectorInit(char *ModelPath, int ClassNum)
{
    int ret = 0;

    ClassNum_ = ClassNum;
    if (ClassNum_ < 1)
    {
        std::cout << "--- Error, DetectorInit Input ClassNum_ small than 2!" << std::endl;
        return 0;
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
            std::cout << "--- Error, DetectorInit error!" << std::endl;
            sleep(1);
        }
        std::cout << "--- Success, DetectorInit success!" << std::endl;
    }

    if (NULL == PtrPostProcessBase_)
    {
        PtrPostProcessBase_ = new GetResultRectYolov6v2(ClassNum_);
    }

    std::cout << "--- Success, Detector init finished and success!" << std::endl;
    return 1;
}

int Detector::DetectorDeinit()
{
    int ret = 0;
    if (NULL != PrtCnnModel_)
    {
        ret = PrtCnnModel_->CnnModelUinit();
        if (ret <= 0)
        {
            std::cout << "--- Error, DetectorDeinit error!" << std::endl;
        }
        delete PrtCnnModel_;
        PrtCnnModel_ = NULL;
    }

    if (NULL != PtrPostProcessBase_)
    {
        delete PtrPostProcessBase_;
        PtrPostProcessBase_ = NULL;
    }

    return 1;
}

int Detector::DetectorWork(cv::Mat &SrcImage)
{
    FrameIndex_ += 1;

    if (NULL == PrtCnnModel_)
    {
        std::cout << "--- Error, DetectorWork PrtCnnModel_ not init!" << std::endl;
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
        std::cout << "--- Notice, input ImageWidth_ = " << ImageWidth_ << ", ImageHeight_ = " << ImageHeight_ << std::endl;
    }

    if (ImageWidth_ < 100 || ImageHeight_ < 100)
    {
        std::cout << "--- Error, input image width or height is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnDataPreprocess(SrcImage);
    if (ret <= 0)
    {
        std::cout << "--- Error, CnnDataPreprocess input SrcImage is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelInference();
    if (ret <= 0)
    {
        std::cout << "--- Error, CnnModelInference is error!" << std::endl;
        return 0;
    }

    ret = DetectorModelPostprocess();
    if (ret <= 0)
    {
        std::cout << "--- Error, DetectorModelPostprocess is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelOutputsRelease();
    if (ret <= 0)
    {
        std::cout << "--- Error, CnnModelOutputsRelease is error!" << std::endl;
        return 0;
    }

    ret = IouTracker();
    if (ret <= 0)
    {
        std::cout << "--- Error, IouTracker is error!" << std::endl;
        return 0;
    }
    else
    {
        ret = TrackerIdCopyToDetectId();
    }

    return 1;
}

int Detector::DetectorModelPostprocess()
{
    DetectRectResults_.clear();

    if (NULL == PtrPostProcessBase_)
    {
        std::cout << "--- Error, DetectorModelPostprocess is not init." << std::endl;
        return 0;
    }

    int8_t *pblob[9];
    for (int i = 0; i < PrtCnnModel_->pRknnCNN_->io_num.n_output; ++i)
    {
        pblob[i] = (int8_t *)PrtCnnModel_->Outputs_[i].buf;
    }

    std::vector<float> DetectiontRects;
    int ret = PtrPostProcessBase_->GetConvDetectionResult(pblob, PrtCnnModel_->pRknnCNN_->out_zps, PrtCnnModel_->pRknnCNN_->out_scales, DetectiontRects);

    int tj = 0;
    DetectionRect TempRect;
    for (int i = 0; i < DetectiontRects.size(); i += 6)
    {
        tj = int(i / 6);
        TempRect.classNum = DetectiontRects[i];
        TempRect.score = DetectiontRects[i + 1];
        TempRect.xmin = int(DetectiontRects[i + 2] * float(ImageWidth_));
        TempRect.ymin = int(DetectiontRects[i + 3] * float(ImageHeight_));
        TempRect.xmax = int(DetectiontRects[i + 4] * float(ImageWidth_));
        TempRect.ymax = int(DetectiontRects[i + 5] * float(ImageHeight_));

        TempRect.xmin = TempRect.xmin > 0 ? TempRect.xmin : 0;
        TempRect.ymin = TempRect.ymin > 0 ? TempRect.ymin : 0;
        TempRect.xmax = TempRect.xmax < ImageWidth_ ? TempRect.xmax : ImageWidth_ - 1;
        TempRect.ymax = TempRect.ymax < ImageHeight_ ? TempRect.ymax : ImageHeight_ - 1;
        DetectRectResults_.push_back(TempRect);
    }

    if (DetectRectResults_.size() >= 2)
    {
        std::sort(DetectRectResults_.begin(), DetectRectResults_.end(), [](DetectionRect &Rect1, DetectionRect &Rect2) -> bool
                  { return (Rect1.ymax > Rect2.ymax); });
    }

    return 1;
}

int Detector::IouTracker()
{
    TrackerRectResults_.clear();

    int ret = IouTracker_.getMaxWidthHeight(ImageWidth_, ImageHeight_);
    if (ret <= 0)
    {
        std::cout << "--- Error, Detector IouTracker is error!" << std::endl;
        return 0;
    }

    std::map<std::string, std::vector<YJHRect>> DetectRectForTracker;
    YJHRect tmp_rect = {0};
    for (auto val : DetectRectResults_)
    {
        tmp_rect.classNum = val.classNum;
        tmp_rect.left = val.xmin;
        tmp_rect.top = val.ymin;
        tmp_rect.right = val.xmax;
        tmp_rect.bottom = val.ymax;
        tmp_rect.score = val.score;
        if (PERSON == tmp_rect.classNum)
        {
            DetectRectForTracker["person"].push_back(tmp_rect);
        }
        else if (ESCALATOR == tmp_rect.classNum)
        {
            DetectRectForTracker["escalator"].push_back(tmp_rect);
        }
        else if (TRAFFICCONE == tmp_rect.classNum)
        {
            DetectRectForTracker["trafficcone"].push_back(tmp_rect);
        }
    }

    std::map<std::string, std::vector<YJHRect>> out_dict;
    IouTracker_.update(DetectRectForTracker, static_cast<int>(FrameIndex_));
    out_dict = IouTracker_.predict(FrameIndex_);
    for (int i = 0; i < out_dict["person"].size(); i++)
    {
        TrackerRectResults_.push_back(out_dict["person"][i]);
    }

    for (int i = 0; i < out_dict["escalator"].size(); i++)
    {
        TrackerRectResults_.push_back(out_dict["escalator"][i]);
    }

    for (int i = 0; i < out_dict["trafficcone"].size(); i++)
    {
        TrackerRectResults_.push_back(out_dict["trafficcone"][i]);
    }
    return 1;
}

float Detector::IOU(DetectionRect &Rect1, DetectionRect &Rect2)
{
    int maxX = (Rect1.xmin > Rect2.xmin) ? Rect1.xmin : Rect2.xmin;
    int maxY = (Rect1.ymin > Rect2.ymin) ? Rect1.ymin : Rect2.ymin;
    int minX = (Rect1.xmax > Rect2.xmax) ? Rect2.xmax : Rect1.xmax;
    int minY = (Rect1.ymax > Rect2.ymax) ? Rect2.ymax : Rect1.ymax;

    maxX = ((minX - maxX) > 0) ? (minX - maxX) : 0;
    maxY = ((minY - maxY) > 0) ? (minY - maxY) : 0;

    float iou = maxX * maxY;
    float area1 = (Rect1.xmax - Rect1.xmin) * (Rect1.ymax - Rect1.ymin);
    float area2 = (Rect2.xmax - Rect2.xmin) * (Rect2.ymax - Rect2.ymin);
    float minarea = (area1 < area2) ? area1 : area2;
    iou = iou / minarea;

    return iou;
}

int Detector::TrackerIdCopyToDetectId()
{
    DetectionRect Rect;
    TrackerLosssRect_.clear();

    for (auto &DetectRect : DetectRectResults_)
    {
        for (auto &TrackerRect : TrackerRectResults_)
        {
            if (TrackerRect.score != -1)
            {
                Rect.xmin = TrackerRect.left;
                Rect.ymin = TrackerRect.top;
                Rect.xmax = TrackerRect.right;
                Rect.ymax = TrackerRect.bottom;

                if (IOU(DetectRect, Rect) > 0.6 && DetectRect.classNum == TrackerRect.classNum)
                {
                    DetectRect.trackId = TrackerRect.trackId;
                }
            }
            else
            {
                Rect.score = TrackerRect.score;
                Rect.classNum = TrackerRect.classNum;
                if (TrackerRect.left > -10 && TrackerRect.right < 1279)
                {
                    Rect.xmin = TrackerRect.left > 0 ? TrackerRect.left : 0;
                    Rect.ymin = TrackerRect.top > 0 ? TrackerRect.top : 0;
                    Rect.xmax = TrackerRect.right < ImageWidth_ ? TrackerRect.right : ImageWidth_ - 1;
                    Rect.ymax = TrackerRect.bottom < ImageHeight_ ? TrackerRect.bottom : ImageHeight_ - 1;
                    Rect.trackId = TrackerRect.trackId;
                    if (PERSON == Rect.classNum && (Rect.ymax - Rect.ymin) < (Rect.xmax - Rect.xmin) * 5 && (Rect.ymax - Rect.ymin) > (Rect.xmax - Rect.xmin) * 1.1)
                    {
                        TrackerLosssRect_.push_back(Rect);
                    }
                }
            }
        }
    }

    int RemainFlag = 0;
    for (auto Val : TrackerLosssRect_)
    {
        RemainFlag = 0;
        for (auto &DetectRect : DetectRectResults_)
        {
            if (IOU(Val, DetectRect) > 0.7)
            {
                RemainFlag += 1;
            }
        }

        if (RemainFlag <= 0)
        {
            DetectRectResults_.push_back(Val);
        }
    }

    return 1;
}