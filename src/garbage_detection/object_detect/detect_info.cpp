#include "detect_info.hpp"
#include <stdio.h>
#include <unistd.h>

#include <fstream>
#include <sys/stat.h>

GetModelPath::GetModelPath()
{
}
GetModelPath::~GetModelPath()
{
}

std::vector<std::string> GetModelPath::SplitString(const std::string &Input, char Delimiter)
{
  std::vector<std::string> TokensResult;
  std::istringstream Stream(Input);
  std::string Token;
  while (std::getline(Stream, Token, Delimiter))
  {
    TokensResult.push_back(Token);
  }
  return TokensResult;
}

bool GetModelPath::FileExists(const std::string &FilePath)
{
  struct stat Buffer;
  return (stat(FilePath.c_str(), &Buffer) == 0);
}

int GetModelPath::GetModelPathWork()
{
  std::string RootPath = ros::package::getPath("garbage_detection");
  std::string ModelVersionPath = RootPath + "/model/RK3588//model_version.txt";
  std::cout << "Info, model_version.txt path:" << ModelVersionPath << std::endl;

  std::ifstream InFile(ModelVersionPath);
  if (!InFile.is_open())
  {
    std::cout << "Error, open model_version.txt failed!" << std::endl;
    return 0;
  }
  std::string FilePath;
  std::string StrTemp;
  std::vector<std::string> DetectModelPath;
  std::vector<std::string> SolidClassifyModelPath;
  std::vector<std::string> LiquidClassifyModelPath;

  while (std::getline(InFile, StrTemp))
  {
    if (StrTemp.find(".rknn") == std::string::npos)
    {
      std::cout << "Warning, ModelPath is invalid, value:" << StrTemp << std::endl;
      continue;
    }

    FilePath = RootPath + "/model/RK3588/" + StrTemp;
    if (!FileExists(FilePath))
    {
      std::cout << "Warning, Model file is not exists, value:" << FilePath << std::endl;
      continue;
    }

    if (StrTemp.find("DetectModel") != std::string::npos)
    {
      DetectModelPath.push_back(StrTemp);
    }
    else if (StrTemp.find("SolidClassifier") != std::string::npos)
    {
      SolidClassifyModelPath.push_back(StrTemp);
    }
    else if (StrTemp.find("LiquidClassifier") != std::string::npos)
    {
      LiquidClassifyModelPath.push_back(StrTemp);
    }
    else
    {
      std::cout << "Error, model_version.txt context is invalid." << std::endl;
    }
  }
  InFile.close();

  if (!DetectModelPath.empty())
  {
    StrTemp.clear();
    StrTemp = DetectModelPath.back();
    std::cout << "Info, DetectModelPath: " << StrTemp << std::endl;
    DetectModelPath_ = RootPath + "/model/RK3588/" + StrTemp;

    if (StrTemp.size() <= 5)
    {
      std::cout << "Error, DetectModelPath back line value is invalid." << std::endl;
    }
    else
    {
      StrTemp.erase(StrTemp.size() - 5);

      std::vector<std::string> Tokens = SplitString(StrTemp, '_');
      DetectNum_ = std::stoi(Tokens[1]);

      // 1:CLEANABLE, 2:UNCLEANABLE, 3:LIQUID, 4:WIRE, 5:PAPER, 6:NOPROCESS, 7:UNKNOW
      for (int i = 2; i < Tokens.size(); i++)
      {
        if ("C" == Tokens[i])
        {
          CleanStatusOrder_.push_back(1);
        }
        else if ("U" == Tokens[i])
        {
          CleanStatusOrder_.push_back(2);
        }
        else if ("L" == Tokens[i])
        {
          CleanStatusOrder_.push_back(3);
        }
        else if ("W" == Tokens[i])
        {
          CleanStatusOrder_.push_back(4);
        }
        else if ("P" == Tokens[i])
        {
          CleanStatusOrder_.push_back(5);
        }
        else if ("N" == Tokens[i])
        {
          CleanStatusOrder_.push_back(6);
        }
        else if ("UN" == Tokens[i])
        {
          CleanStatusOrder_.push_back(7);
        }
      }
    }
  }

  if (!SolidClassifyModelPath.empty())
  {
    StrTemp.clear();
    StrTemp = SolidClassifyModelPath.back();
    std::cout << "Info, SolidClassifyModelPath: " << StrTemp << std::endl;
    SolidClassifierModelPath_ = RootPath + "/model/RK3588/" + StrTemp;

    if (StrTemp.size() <= 5)
    {
      std::cout << "Error, SolidClassifyModelPath back line value is invalid." << std::endl;
    }
    else
    {
      StrTemp.erase(StrTemp.size() - 5);
      std::vector<std::string> Tokens = SplitString(StrTemp, '_');
      SolidClassifierNum_ = std::stoi(Tokens[1]);
    }
  }

  if (!LiquidClassifyModelPath.empty())
  {
    StrTemp.clear();
    StrTemp = LiquidClassifyModelPath.back();
    std::cout << "Info, LiquidClassifyModelPath: " << StrTemp << std::endl;
    LiquidClassifierModelPath_ = RootPath + "/model/RK3588/" + StrTemp;

    if (StrTemp.size() <= 5)
    {
      std::cout << "Error, LiquidClassifyModelPath back line value is invalid." << std::endl;
    }
    else
    {
      StrTemp.erase(StrTemp.size() - 5);
      std::vector<std::string> Tokens = SplitString(StrTemp, '_');
      LiquidClassifierNum_ = std::stoi(Tokens[1]);
    }
  }

  if (!CleanStatusOrder_.empty() && DetectNum_ >= 1 && DetectNum_ == CleanStatusOrder_.size())
  {
    DetectModelVaild_ = true;
  }

  if (SolidClassifierNum_ >= 2)
  {
    SolidClassifierValid_ = true;
  }

  if (LiquidClassifierNum_ >= 2)
  {
    LiquidClassifierValid_ = true;
  }

  return 1;
}

ObjectInfo::ObjectInfo()
{
}

ObjectInfo::ObjectInfo(int &cameraId, ros::NodeHandle &nodeHandle) : GNodeHandle_("~")
{
  this->camera_id = cameraId;
  this->GNodeHandle_ = nodeHandle;
  int ret = ObjectInfoInit();
}

ObjectInfo::~ObjectInfo()
{
  int ret = ObjectInfoDeinit();
}

int ObjectInfo::ObjectInfoInit()
{
  std::cout << "*** ObjectInfoInit::init camera0" << camera_id << " start *** " << std::endl;
  PtrGetModelPath_ = std::make_shared<GetModelPath>();
  int ret = PtrGetModelPath_->GetModelPathWork();
  if (ret <= 0)
  {
    std::cout << "Warning, GetModelPathWork failed, use default config model path." << std::endl;
  }

  std::string root_path = ros::package::getPath("garbage_detection");
  std::cout << "*** root_path: " << root_path << std::endl;
  char temp[256];
  std::string temp_string;
  double temp_double = 0;

  std::vector<int> CleanableOrder;
  if (PtrGetModelPath_->DetectModelVaild_)
  {
    for (auto Val : PtrGetModelPath_->CleanStatusOrder_)
    {
      CleaningStatusOrder_.push_back(Val);
    }
  }
  else
  {
    GNodeHandle_.getParam("CleaningStatusOrder", CleanableOrder);
    for (auto Val : CleanableOrder)
    {
      CleaningStatusOrder_.push_back(Val);
    }
  }
  ROS_INFO_STREAM("CleaningStatusOrder_.size():" << CleaningStatusOrder_.size());

  // 后处理初始化, modelType 使用的模型类型
  if (NULL == pPostProcessBase)
  {
    if (0 == ModelType)
    {
      pPostProcessBase = new GetDetectRectYolov7(CleaningStatusOrder_.size());
    }

    if (1 == ModelType)
    {
      pPostProcessBase = new GetResultRectYolov6v2(CleaningStatusOrder_.size());
    }

    if (2 == ModelType)
    {
      pPostProcessBase = new GetResultRectYolov8(CleaningStatusOrder_.size());
    }
  }

  // 检测器初始化
  if (NULL == detector)
  {
    detector = new detection();
  }

  if (NULL != detector)
  {

    // 01和03号相机是垃圾检测需要
    if (PtrGetModelPath_->DetectModelVaild_)
    {
      std::strcpy(temp, PtrGetModelPath_->DetectModelPath_.c_str());
    }
    else
    {
      temp_string.clear();
      GNodeHandle_.getParam("model_path", temp_string);
      sprintf(temp, "%s/%s", root_path.c_str(), temp_string.c_str());
      ROS_INFO_STREAM(" * model_path = " << temp);
    }
    detector->yjh_model_init(temp);
    ROS_INFO_STREAM(" * Success, detect model init success!");

    GNodeHandle_.getParam("UseSolidClassifier", UseSolidClassifier_);
    if (UseSolidClassifier_)
    {
      if (PtrGetModelPath_->SolidClassifierValid_)
      {
        SolidClassnum_ = PtrGetModelPath_->SolidClassifierNum_;
        std::strcpy(temp, PtrGetModelPath_->SolidClassifierModelPath_.c_str());
      }
      else
      {
        GNodeHandle_.getParam("SolidClassnum", SolidClassnum_);
        temp_string.clear();
        GNodeHandle_.getParam("SolidClassifierPath", temp_string);
        sprintf(temp, "%s/%s", root_path.c_str(), temp_string.c_str());
      }

      if (NULL == SolidPclassifier_)
      {
        SolidPclassifier_ = new classifier(SolidClassnum_);
      }

      ROS_INFO_STREAM(" * SolidClassifierPath = " << temp);
      SolidPclassifier_->model_init(temp);
      ROS_INFO_STREAM("* Success, classifier_Precision init success");
    }

    // 是否使用液体分类器
    GNodeHandle_.getParam("UseLiquidClassifier", UseLiquidClassifier_);
    if (UseLiquidClassifier_)
    {
      if (PtrGetModelPath_->LiquidClassifierValid_)
      {
        LiquidClassnum_ = PtrGetModelPath_->LiquidClassifierNum_;
        std::strcpy(temp, PtrGetModelPath_->LiquidClassifierModelPath_.c_str());
      }
      else
      {
        GNodeHandle_.getParam("LiquidClassnum", LiquidClassnum_);
        temp_string.clear();
        GNodeHandle_.getParam("LiquidClassifierPath", temp_string);
        sprintf(temp, "%s/%s", root_path.c_str(), temp_string.c_str());
        std::cout << " * LiquidClassifierPath = " << temp << std::endl;
      }

      if (NULL == LiquidPclassifier_)
      {
        LiquidPclassifier_ = new classifier(LiquidClassnum_);
      }

      LiquidPclassifier_->model_init(temp);
      std::cout << " * Success, LiquidClassifier Init Success." << std::endl;
    }
  }
  std::cout << " *** Success, objectInfo init camera0" << camera_id << " finished and success! ***" << std::endl;
  return 1;
}

int ObjectInfo::ObjectInfoDeinit()
{
  if (NULL != detector)
  {
    detector->yjh_model_uinit();
    delete detector;
    detector = NULL;
  }

  if (NULL != LiquidPclassifier_)
  {
    LiquidPclassifier_->model_uinit();
    delete LiquidPclassifier_;
    LiquidPclassifier_ = NULL;
  }

  if (NULL != SolidPclassifier_)
  {
    SolidPclassifier_->model_uinit();
    delete SolidPclassifier_;
    SolidPclassifier_ = NULL;
  }

  if (NULL != pPostProcessBase)
  {
    delete pPostProcessBase;
    pPostProcessBase = NULL;
  }

  return 1;
}

int ObjectInfo::WorkGetObjectNum(cv::Mat &g_img)
{
  frame_index++;
  if ((0 == img_width && 0 == img_height) || (img_width != g_img.cols && img_height != g_img.rows))
  {
    img_width = g_img.cols;
    img_height = g_img.rows;
  }

  if (frame_index < 5)
  {
    std::cout << "*** camera0" << camera_id << ", input img_w = " << img_width << ", img_h = " << img_height << std::endl;
  }

  if (img_width < 100 || img_height < 100)
  {
    std::cout << "*** Error, camera0" << camera_id << " input image width or height is error!" << std::endl;
    return 0;
  }

  detector->yjh_data_preprocess(g_img);
  detector->yjh_model_inference();

  int ret = detectModelPostprocess();
  detector->yjh_model_outputs_release();

  std::cout << "Camera0" << camera_id << " Detect Result Size: " << RectResult_.size() << std::endl;
  return RectResult_.size();
}

int ObjectInfo::detectModelPostprocess()
{
  RectResult_.clear();

  if (NULL == pPostProcessBase)
  {
    printf("== PostProcess is not init.\n");
    return 0;
  }

  int8_t *pblob[9];
  for (int i = 0; i < detector->pRknnCNN->io_num.n_output; ++i)
  {
    pblob[i] = (int8_t *)detector->outputs[i].buf;
  }

  std::vector<float> DetectiontRects;
  int ret = pPostProcessBase->GetConvDetectionResult(pblob, detector->pRknnCNN->out_zps, detector->pRknnCNN->out_scales, DetectiontRects);

  int tj = 0;
  DetectionRect Temp;
  for (int i = 0; i < DetectiontRects.size(); i += 6)
  {
    tj = int(i / 6);

    Temp.ClassId = int(DetectiontRects[i]);
    Temp.score = DetectiontRects[i + 1];
    // Temp.xmin  = int(DetectiontRects[i + 2] * img_width);
    // Temp.ymin  = int(DetectiontRects[i + 3] * img_height);
    // Temp.xmax  = int(DetectiontRects[i + 4] * img_width);
    // Temp.ymax  = int(DetectiontRects[i + 5] * img_height);

    Temp.xmin = int(DetectiontRects[i + 2]);
    Temp.ymin = int(DetectiontRects[i + 3]);
    Temp.xmax = int(DetectiontRects[i + 4]);
    Temp.ymax = int(DetectiontRects[i + 5]);
    RectResult_.push_back(Temp);
  }

  if (RectResult_.size() >= 2)
  {
    std::sort(RectResult_.begin(), RectResult_.end(), [](DetectionRect &Rect1, DetectionRect &Rect2) -> bool
              { return (Rect1.ymax > Rect2.ymax); });
  }

  ret = ClassNumAdaptation();
  if (ret <= 0)
  {
    std::cout << " ClassNumAdaptation work failed! " << std::endl;
    return 0;
  }

  return 1;
}

int ObjectInfo::ClassNumAdaptation()
{
  if (1 == camera_id)
  {
    for (auto &Val : RectResult_)
    {
      Val.ClassId = CleaningStatusOrder_[Val.ClassId];
    }
  }

  return 1;
}

int ObjectInfo::classifierWork(cv::Mat &srcImg, classifier *ptrClassifier, cv::Rect roi, std::vector<float> &classifyResult)
{
  if (NULL == ptrClassifier)
  {
    std::cout << "*** Error, ptrClassifier is not init." << std::endl;
    return 0;
  }

  if (roi.x < 0 || roi.y < 0 || roi.width > srcImg.cols || roi.height > srcImg.rows || (roi.x + roi.width) > srcImg.cols || (roi.y + roi.height) > srcImg.rows)
  {
    ROS_INFO_STREAM("Error, input roi error, roi x= " << roi.x << "y=" << roi.y << "w=" << roi.width << "h=" << roi.height);
    return 0;
  }

  // 将 roi 区域处理成正方形
  int xmin = roi.x;
  int ymin = roi.y;
  int xmax = roi.x + roi.width;
  int ymax = roi.y + roi.height;

  int temp_wpad = 16 - (roi.width % 16);
  temp_wpad = (16 == temp_wpad ? 0 : temp_wpad);
  int temp_width = roi.width + temp_wpad < srcImg.cols ? roi.width + temp_wpad : roi.width - (16 - temp_wpad);

  int temp_hpad = 16 - (roi.height % 16);
  temp_hpad = (16 == temp_hpad ? 0 : temp_hpad);
  int temp_height = roi.height + temp_hpad < srcImg.rows ? roi.height + temp_hpad : roi.height - (16 - temp_hpad);

  int centry_x = int(roi.x + roi.width / 2);
  int centry_y = int(roi.y + roi.height / 2);

  if (temp_width > temp_height)
  {
    if (((centry_y - temp_width / 2) <= 0) && ((centry_y + temp_width / 2) >= srcImg.rows))
    {
      ymin = 0;
      ymax = srcImg.rows - 1;
    }
    if (((centry_y - temp_width / 2) <= 0) && ((centry_y + temp_width / 2) < srcImg.rows))
    {
      ymin = 0;
      ymax = temp_width;
    }
    if (((centry_y - temp_width / 2) > 0) && ((centry_y + temp_width / 2) < srcImg.rows))
    {
      ymin = centry_y - temp_width / 2;
      ymax = centry_y + temp_width / 2;
    }
    if (((centry_y - temp_width / 2) > 0) && ((centry_y + temp_width / 2) >= srcImg.rows))
    {
      ymax = srcImg.rows - 1;
      ymin = ymax - temp_width;
    }
    if ((centry_x + temp_width / 2) >= srcImg.cols || (centry_x - temp_width / 2) <= 0)
    {
      if ((centry_x + temp_width / 2) >= srcImg.cols)
      {
        xmax = srcImg.cols - 1;
        xmin = xmax - temp_width;
      }
      if ((centry_x - temp_width / 2) <= 0)
      {
        xmin = 0;
        xmax = xmin + temp_width;
      }
    }
    else
    {
      xmin = centry_x - temp_width / 2;
      xmax = centry_x + temp_width / 2;
    }
  }

  if (temp_height >= temp_width)
  {
    if (((centry_x - temp_height / 2) <= 0) && ((centry_x + temp_height / 2) >= srcImg.cols))
    {
      xmin = 0;
      xmax = srcImg.cols - 1;
    }
    if (((centry_x - temp_height / 2) <= 0) && ((centry_x + temp_height / 2) < srcImg.cols))
    {
      xmin = 0;
      xmax = temp_height;
    }
    if (((centry_x - temp_height / 2) > 0) && ((centry_x + temp_height / 2) < srcImg.cols))
    {
      xmin = centry_x - temp_height / 2;
      xmax = centry_x + temp_height / 2;
    }
    if (((centry_x - temp_height / 2) > 0) && ((centry_x + temp_height / 2) >= srcImg.cols))
    {
      xmax = srcImg.cols - 1;
      xmin = xmax - temp_height;
    }
    if ((centry_y + temp_height / 2) >= srcImg.rows || (centry_y - temp_height / 2) <= 0)
    {
      if ((centry_y + temp_height / 2) >= srcImg.rows)
      {
        ymax = srcImg.rows - 1;
        ymin = ymax - temp_height;
      }
      if ((centry_y - temp_height / 2) <= 0)
      {
        ymin = 0;
        ymax = ymin + temp_height;
      }
    }
    else
    {
      ymin = centry_y - temp_height / 2;
      ymax = centry_y + temp_height / 2;
    }
  }

  im_rect rect;
  rect.x = xmin > 0 ? xmin - 1 : xmin;
  rect.y = ymin > 0 ? ymin - 1 : ymin;
  rect.width = xmax - xmin;
  rect.height = ymax - ymin;

  ClassifyRect.xmin = rect.x;
  ClassifyRect.ymin = rect.y;
  ClassifyRect.xmax = rect.x + rect.width;
  ClassifyRect.ymax = rect.y + rect.height;

  // 由于 rga crop 最小区域是原图的 1/8, 太小的 roi 直接用 opencv 取
  if (rect.width < 80 || rect.height < 64)
  {
    printf("*** crop with opnecv roi = [%d, %d, %d, %d].\n", rect.x, rect.y, rect.width, rect.height);
    cv::Mat roi_img = srcImg(cv::Rect(rect.x, rect.y, rect.width, rect.height)).clone();
    if (rect.width <= 64 || rect.height <= 64)
    {
      cv::Mat temp;
      cv::resize(roi_img, temp, cv::Size(112, 112), 0, 0, CV_INTER_LINEAR);
      ptrClassifier->data_preprocess(temp);
    }
    else
    {
      ptrClassifier->data_preprocess(roi_img);
    }
  }
  else
  {
    printf("*** crop with rga roi = [%d, %d, %d, %d].\n", rect.x, rect.y, rect.width, rect.height);
    ptrClassifier->data_preprocess(srcImg, rect);
  }

  ptrClassifier->model_inference();
  ptrClassifier->model_postprocess(classifyResult);

  return 1;
}

// int ObjectInfo::classifierWork(cv::Mat &srcImg, std::vector<float> &classifyResult)
// {
//   if (NULL == floor_pclassifier)
//   {
//     printf("*** Error, pclassifier is not init.\n");
//     return 0;
//   }

//   floor_pclassifier->data_preprocess(srcImg);
//   floor_pclassifier->model_inference();
//   floor_pclassifier->model_postprocess(classifyResult);

//   return 1;
// }