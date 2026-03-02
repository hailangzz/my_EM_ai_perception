/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef BP_KCF_COMPONENTS_H_
#define BP_KCF_COMPONENTS_H_

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
#include "bp_track_roi.h"


namespace beyondtrack {
class KCFComponents {
public:
  KCFComponents() {}

  bool Init();

  // Get x_f or z_f
  bool GetFeatures(const cv::Mat &img, const cv::Rect &box,
                   std::vector<cv::Mat> *feature);

  // Get response score
  double CalculateScore(const BPTrackObject &tracked_obj, const std::vector<cv::Mat> &z_f);

  // Get alpha_f
  bool Train(const cv::Mat &img, BPTrackObject *tracked_obj);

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

  cv::Mat y_f_;
  cv::Mat cos_window_;

  const int kWindowSize_ = 50;
  const float kKernelSigma_ = 0.5f;
  const float kLambda_ = 0.0001f;
};

cv::Rect EnlargeBox(const cv::Size &img_size, const float scale,
           const cv::Rect &box);
}

#endif
