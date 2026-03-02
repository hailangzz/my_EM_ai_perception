/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef KCF_COMPONENTS_H_
#define KCF_COMPONENTS_H_

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

#include "frame.h"
#include "kcf_tracker/kcf_track_roi.h"

class KCFComponents {
 public:
  KCFComponents();

  bool Init();

  // Get x_f or z_f
  bool GetFeatures(const cv::Mat &img, const cv::Rect &box,
                   std::vector<cv::Mat> *feature);

  bool UpdateFeatures(std::vector<cv::Mat> &pre_feature, const std::vector<cv::Mat> &cur_feature);

  // Get response score
  bool Detect(const TrackRoi &tracked_obj, const std::vector<cv::Mat> &z_f,
              float *score, cv::Point* loc = nullptr);

  // Get alpha_f
  bool Train(const cv::Mat &img, TrackRoi *tracked_obj);

 private:
  cv::Mat GaussianCorrelation(const std::vector<cv::Mat> &xf,
                              const std::vector<cv::Mat> &yf);

  cv::Mat ComplexMultiplication(const cv::Mat &x1, const cv::Mat &x2);

  cv::Mat ComplexDivision(const cv::Mat &x1, const cv::Mat &x2);

  // init only: Create Gaussian Peak as regression target
  cv::Mat CreateGaussianPeak(const int sizey, const int sizex);

  // init only: Discrete Fast Fourier Transform
  cv::Mat FFTD(cv::Mat img);

  // init only: get hann window
  cv::Mat CalculateHann(const cv::Size &sz);

  cv::Mat GetPaddingBoxData(const cv::Mat &img, const cv::Rect &box);

  cv::Mat y_f_;
  cv::Mat cos_window_;

  const int kWindowSize_;
  const int cell_size_;
  const float kKernelSigma_;
  const float kLambda_;
  const float learningRate;
};

#endif
