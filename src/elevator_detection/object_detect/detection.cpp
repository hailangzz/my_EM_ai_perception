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
    PtrPostProcessBase_ = new GetResultRectYolov8(ClassNum_);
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