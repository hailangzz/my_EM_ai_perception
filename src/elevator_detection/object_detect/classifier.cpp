#include "classifier.hpp"
#include <stdio.h>
#include <unistd.h>

static float DeQntToF32(int8_t qnt, int zp, float scale)
{
    return ((float)qnt - (float)zp) * scale;
}

Classifier::Classifier()
{
}

Classifier::Classifier(char *ModelPath, int ClassNum, int ModelInputWidth, int ModelInputHeight)
{
    this->ClassNum_ = ClassNum;
    this->ModelInputWidth_ = ModelInputWidth;
    this->ModelInputHeight_ = ModelInputHeight;
    int ret = ClassifierInit(ModelPath);
}

Classifier::~Classifier()
{
    int ret = ClassifierDeinit();
}

int Classifier::ClassifierInit(char *ModelPath)
{
    if (ClassNum_ <= 1)
    {
        std::cout << "--- Error, ClassifierInit ClassNum_ = " << ClassNum_ << " is error " << std::endl;
        return 0;
    }

    if (ModelInputWidth_ < 32 || ModelInputHeight_ < 32)
    {
        std::cout << "--- Error, ClassifierInit ModelInputWidth_ or ModelInputHeight_ = " << ModelInputWidth_ << ", " << ModelInputHeight_ << " is error " << std::endl;
        return 0;
    }

    int ret = 0;
    if (NULL == PrtCnnModel_)
    {
        PrtCnnModel_ = new CnnModel();
    }

    if (NULL != PrtCnnModel_)
    {
        ret = PrtCnnModel_->CnnModelInit(ModelPath);
        while (ret < 0)
        {
            std::cout << "--- Error, ClassifierInit init error!" << std::endl;
            sleep(1);
        }
        std::cout << "--- Success, ClassifierInit init success!" << std::endl;
    }

    std::cout << "--- Success, ClassifierInit finished and success!" << std::endl;
    return 1;
}

int Classifier::ClassifierDeinit()
{
    int ret = 0;
    if (NULL != PrtCnnModel_)
    {
        ret = PrtCnnModel_->CnnModelUinit();
        if (ret <= 0)
        {
            std::cout << "--- Error, ClassifierDeinit error!" << std::endl;
        }
        delete PrtCnnModel_;
        PrtCnnModel_ = NULL;
    }

    return 1;
}

int Classifier::ClassifierWork(cv::Mat &SrcImage)
{
    FrameIndex_ += 1;

    if (NULL == PrtCnnModel_)
    {
        std::cout << "--- Error, ClassifierWork PrtCnnModel_ not init!" << std::endl;
        return 0;
    }

    int ret = 0;
    if (ImageWidth_ != SrcImage.cols && ImageHeight_ != SrcImage.rows)
    {
        ImageWidth_ = SrcImage.cols;
        ImageHeight_ = SrcImage.rows;
    }

    if (FrameIndex_ < 5)
    {
        std::cout << "--- Notice, ClassifierWork input ImageWidth_ = " << ImageWidth_ << ", ImageHeight_ = " << ImageHeight_ << std::endl;
    }

    if (ImageWidth_ < 32 || ImageHeight_ < 32)
    {
        std::cout << "--- Error, ClassifierWork input image width or height is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnDataPreprocess(SrcImage);
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork DataPreprocess input SrcImage is error!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelInference();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork ModelInference is error!" << std::endl;
        return 0;
    }

    ret = ClassifierModelPostprocess();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork ClassifierModelPostprocess is failed!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelOutputsRelease();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork CnnModelOutputsRelease is error!" << std::endl;
        return 0;
    }

    return 1;
}

int Classifier::ClassifierWork(cv::Mat &SrcImage, im_rect &Rect)
{
    FrameIndex_ += 1;

    if (NULL == PrtCnnModel_)
    {
        std::cout << "--- Error, ClassifierWork PrtCnnModel_ not init!" << std::endl;
        return 0;
    }

    int ret = 0;
    if (ImageWidth_ != SrcImage.cols && ImageHeight_ != SrcImage.rows)
    {
        ImageWidth_ = SrcImage.cols;
        ImageHeight_ = SrcImage.rows;
    }

    if (FrameIndex_ < 5)
    {
        std::cout << "--- Notice, ClassifierWork input ImageWidth_ = " << ImageWidth_ << ", ImageHeight_ = " << ImageHeight_ << std::endl;
    }

    if (ImageWidth_ < 32 || ImageHeight_ < 32)
    {
        std::cout << "--- Error, ClassifierWork input image width or height is error!" << std::endl;
        return 0;
    }

    ret = ClassifierInputRoiPreprocess(SrcImage, Rect);
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierInputRoiPreprocess input roi is error!" << std::endl;
        return 0;
    }

    // 若 Roi 小于图像的 1/8, 则需要用 opencv 扣取 roi
    if (RoiRect_.width <= ImageWidth_ / 8 || RoiRect_.height <= ImageHeight_ / 8)
    {
        cv::Mat roi_img = SrcImage(cv::Rect(RoiRect_.x, RoiRect_.y, RoiRect_.width, RoiRect_.height)).clone();
        std::cout << "--- Info, ClassifierWork crop with opencv of roi is small !" << std::endl;
        // 若 Roi 小于模型的输入大小, 则用 opencv 进行 resize
        if (RoiRect_.width <= ModelInputWidth_ || RoiRect_.height <= ModelInputHeight_)
        {
            cv::Mat temp;
            cv::resize(roi_img, temp, cv::Size(ModelInputWidth_, ModelInputHeight_), 0, 0, cv::INTER_LINEAR);
            std::cout << "--- Info, ClassifierWork resize with opencv of roi is small !" << std::endl;
            ret = PrtCnnModel_->CnnDataPreprocess(temp);
            if (ret <= 0)
            {
                std::cout << "--- Error, ClassifierWork DataPreprocess input SrcImage is error!" << std::endl;
                return 0;
            }
        }
        else
        {
            ret = PrtCnnModel_->CnnDataPreprocess(roi_img);
            if (ret <= 0)
            {
                std::cout << "--- Error, ClassifierWork DataPreprocess input SrcImage is error!" << std::endl;
                return 0;
            }
        }
    }
    else if (RoiRect_.width >= ModelInputWidth_ * 8 || RoiRect_.height >= ModelInputHeight_ * 8)
    {
        // 若 Roi 大于模型的输入的 8 倍，则 opencv 进行扣取 roi 和 resize
        cv::Mat roi_img = SrcImage(cv::Rect(RoiRect_.x, RoiRect_.y, RoiRect_.width, RoiRect_.height)).clone();
        cv::Mat temp;
        cv::resize(roi_img, temp, cv::Size(ModelInputWidth_, ModelInputHeight_), 0, 0, cv::INTER_LINEAR);
        std::cout << "--- Info, ClassifierWork crop and resize with opencv of roi is Large !" << std::endl;
        ret = PrtCnnModel_->CnnDataPreprocess(temp);
        if (ret <= 0)
        {
            std::cout << "--- Error, ClassifierWork1 DataPreprocess input SrcImage is error!" << std::endl;
            return 0;
        }
    }
    else
    {
        ret = PrtCnnModel_->CnnDataPreprocess(SrcImage, RoiRect_);
        if (ret <= 0)
        {
            std::cout << "--- Error, ClassifierWork DataPreprocess input SrcImage is error!" << std::endl;
            return 0;
        }
    }

    ret = PrtCnnModel_->CnnModelInference();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork ModelInference is error!" << std::endl;
        return 0;
    }

    ret = ClassifierModelPostprocess();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork ClassifierModelPostprocess is failed!" << std::endl;
        return 0;
    }

    ret = PrtCnnModel_->CnnModelOutputsRelease();
    if (ret <= 0)
    {
        std::cout << "--- Error, ClassifierWork CnnModelOutputsRelease is error!" << std::endl;
        return 0;
    }

    return 1;
}

int Classifier::ClassifierInputRoiPreprocessRect(cv::Mat &SrcImage, im_rect &Roi)
{
    if (Roi.x < 0 || Roi.y < 0 || Roi.width < 0 || Roi.height < 0 || Roi.width > SrcImage.cols || Roi.height > SrcImage.rows || (Roi.x + Roi.width) > SrcImage.cols || (Roi.y + Roi.height) > SrcImage.rows)
    {
        printf("--- Error, ClassifierInputRoiPreprocessRect roi error, Roi = [%d, %d, %d, %d].\n", Roi.x, Roi.y, Roi.width, Roi.height);
        return 0;
    }

    int xmin = Roi.x;
    int ymin = Roi.y;
    int xmax = Roi.x + Roi.width;
    int ymax = Roi.y + Roi.height;

    int temp_wpad = 16 - (Roi.width % 16);
    temp_wpad = (16 == temp_wpad ? 0 : temp_wpad);
    int temp_width = Roi.width + temp_wpad < SrcImage.cols ? Roi.width + temp_wpad : Roi.width - (16 - temp_wpad);

    int temp_hpad = 16 - (Roi.height % 16);
    temp_hpad = (16 == temp_hpad ? 0 : temp_hpad);
    int temp_height = Roi.height + temp_hpad < SrcImage.rows ? Roi.height + temp_hpad : Roi.height - (16 - temp_hpad);

    int centry_x = int(Roi.x + Roi.width / 2);
    int centry_y = int(Roi.y + Roi.height / 2);

    if (temp_width > temp_height)
    {
        if (((centry_y - temp_width / 2) < 0) && ((centry_y + temp_width / 2) >= SrcImage.rows))
        {
            ymin = 0;
            ymax = SrcImage.rows;
        }
        if (((centry_y - temp_width / 2) < 0) && ((centry_y + temp_width / 2) <= SrcImage.rows))
        {
            ymin = 0;
            ymax = temp_width;
        }
        if (((centry_y - temp_width / 2) > 0) && ((centry_y + temp_width / 2) <= SrcImage.rows))
        {
            ymin = centry_y - temp_width / 2;
            ymax = centry_y + temp_width / 2;
        }
        if (((centry_y - temp_width / 2) > 0) && ((centry_y + temp_width / 2) >= SrcImage.rows))
        {
            ymin = ymax - temp_width;
            ymax = SrcImage.rows;
        }
        if ((centry_x + temp_width / 2) > SrcImage.cols || (centry_x - temp_width / 2) < 0)
        {
            if ((centry_x + temp_width / 2) > SrcImage.cols)
            {
                xmax = SrcImage.cols;
                xmin = xmax - temp_width;
            }
            if ((centry_x - temp_width / 2) < 0)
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
        if (((centry_x - temp_height / 2) < 0) && ((centry_x + temp_height / 2) >= SrcImage.cols))
        {
            xmin = 0;
            xmax = SrcImage.cols;
        }
        if (((centry_x - temp_height / 2) < 0) && ((centry_x + temp_height / 2) <= SrcImage.cols))
        {
            xmin = 0;
            xmax = temp_height;
        }
        if (((centry_x - temp_height / 2) > 0) && ((centry_x + temp_height / 2) <= SrcImage.cols))
        {
            xmin = centry_x - temp_height / 2;
            xmax = centry_x + temp_height / 2;
        }
        if (((centry_x - temp_height / 2) > 0) && ((centry_x + temp_height / 2) >= SrcImage.cols))
        {
            xmin = xmax - temp_height;
            xmax = SrcImage.cols;
        }
        if ((centry_y + temp_height / 2) > SrcImage.rows || (centry_y - temp_height / 2) < 0)
        {
            if ((centry_y + temp_height / 2) > SrcImage.rows)
            {
                ymax = SrcImage.rows;
                ymin = ymax - temp_height;
            }
            if ((centry_y - temp_height / 2) < 0)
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

    RoiRect_.x = (xmin > 0 ? xmin - 1 : xmin);
    RoiRect_.y = (ymin > 0 ? ymin - 1 : ymin);
    RoiRect_.width = xmax - xmin;
    RoiRect_.height = ymax - ymin;

    return 1;
}

int Classifier::ClassifierInputRoiPreprocess(cv::Mat &SrcImage, im_rect &Roi)
{
    if (Roi.x < 0 || Roi.y < 0 || Roi.width < 0 || Roi.height < 0 || Roi.width > SrcImage.cols || Roi.height > SrcImage.rows || (Roi.x + Roi.width) > SrcImage.cols || (Roi.y + Roi.height) > SrcImage.rows)
    {
        printf("--- Error, ClassifierInputRoiPreprocess roi error, Roi = [%d, %d, %d, %d].\n", Roi.x, Roi.y, Roi.width, Roi.height);
        return 0;
    }

    int xmin = Roi.x;
    int ymin = Roi.y;
    int xmax = Roi.x + Roi.width;
    int ymax = Roi.y + Roi.height;

    int temp_wpad = 16 - (Roi.width % 16);
    temp_wpad = (16 == temp_wpad ? 0 : temp_wpad);
    int temp_width = Roi.width + temp_wpad < SrcImage.cols ? Roi.width + temp_wpad : Roi.width - (16 - temp_wpad);

    int temp_hpad = 16 - (Roi.height % 16);
    temp_hpad = (16 == temp_hpad ? 0 : temp_hpad);
    int temp_height = Roi.height + temp_hpad < SrcImage.rows ? Roi.height + temp_hpad : Roi.height - (16 - temp_hpad);

    int centry_x = int(Roi.x + Roi.width / 2);
    int centry_y = int(Roi.y + Roi.height / 2);

    if (((centry_x - temp_width / 2) <= 0) && ((centry_x + temp_width / 2) >= SrcImage.cols))
    {
        xmin = 0;
        xmax = SrcImage.cols;
    }
    else if (((centry_x - temp_width / 2) <= 0) && ((centry_x + temp_width / 2) <= SrcImage.cols))
    {
        xmin = 0;
        xmax = xmin + temp_width;
    }
    else if (((centry_x - temp_width / 2) >= 0) && ((centry_x + temp_width / 2) <= SrcImage.cols))
    {
        xmin = centry_x - temp_width / 2;
        xmax = centry_x + temp_width / 2;
    }
    else if (((centry_x - temp_width / 2) >= 0) && ((centry_x + temp_width / 2) >= SrcImage.cols))
    {
        if (xmin - temp_wpad > 0)
        {
            xmin = xmin - temp_wpad;
            xmax = xmin + temp_width;
        }
        else
        {
            xmin = xmin;
            xmax = xmax - temp_wpad;
        }
    }

    if (((centry_y - temp_height / 2) <= 0) && ((centry_y + temp_height / 2) >= SrcImage.rows))
    {
        ymin = 0;
        ymax = SrcImage.rows;
    }
    else if (((centry_y - temp_height / 2) <= 0) && ((centry_y + temp_height / 2) <= SrcImage.rows))
    {
        ymin = 0;
        ymax = ymin + temp_height;
    }
    else if (((centry_y - temp_height / 2) >= 0) && ((centry_y + temp_height / 2) <= SrcImage.rows))
    {
        ymin = centry_y - temp_height / 2;
        ymax = centry_y + temp_height / 2;
    }
    else if (((centry_y - temp_height / 2) >= 0) && ((centry_y + temp_height / 2) >= SrcImage.rows))
    {
        if (ymin - temp_hpad > 0)
        {
            ymin = ymin - temp_hpad;
            ymax = ymin + temp_height;
        }
        else
        {
            ymin = ymin;
            ymax = ymax - temp_hpad;
        }
    }

    RoiRect_.x = (xmin > 0 ? xmin - 1 : xmin);
    RoiRect_.y = (ymin > 0 ? ymin - 1 : ymin);
    RoiRect_.width = xmax - xmin;
    RoiRect_.height = ymax - ymin;

    return 1;
}

int Classifier::ClassifierModelPostprocess()
{
    ClassifyResult_.clear();
    int8_t *pblob = (int8_t *)PrtCnnModel_->Outputs_[0].buf;
    if (ClassNum_ <= 1)
    {
        std::cout << "--- Error, ClassifierModelPostprocess is error, ClassNum_ = " << ClassNum_ << std::endl;
        return 0;
    }

    int QuantZp = PrtCnnModel_->pRknnCNN_->out_zps[0];
    float QuantScale = PrtCnnModel_->pRknnCNN_->out_scales[0];
    float Score = 0;
    float SotfmaxSum = 0;
    float SotfmaxMax = 0;

    for (int i = 0; i < ClassNum_; i++)
    {
        Score = DeQntToF32(pblob[i], QuantZp, QuantScale);
        if (0 == i)
        {
            SotfmaxMax = Score;
        }
        else
        {
            if (Score > SotfmaxMax)
            {
                SotfmaxMax = Score;
            }
        }

        ClassifyResult_.push_back(float(i));
        ClassifyResult_.push_back(Score);
    }

    for (int i = 1; i < ClassifyResult_.size(); i += 2)
    {
        ClassifyResult_[i] = exp(ClassifyResult_[i] - SotfmaxMax);
        SotfmaxSum += ClassifyResult_[i];
    }

    for (int i = 1; i < ClassifyResult_.size(); i += 2)
    {
        ClassifyResult_[i] = ClassifyResult_[i] / SotfmaxSum;
    }

    return 1;
}