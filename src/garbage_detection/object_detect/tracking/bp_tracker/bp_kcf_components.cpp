#include "bp_tracker/bp_kcf_components.h"
using namespace cv;
namespace beyondtrack {

bool KCFComponents::Init() {
  y_f_ = CreateGaussianPeak(kWindowSize_, kWindowSize_);
  cos_window_ = CalculateHann(y_f_.size());

  return true;
}

bool KCFComponents::GetFeatures(const cv::Mat &img, const cv::Rect &box,
                                std::vector<cv::Mat> *feature) {
  // Fixed image patch size
  cv::Mat box_img = img(box);
  // TODO: how about some rois are quite large or small?
  cv::resize(box_img, box_img, cv::Size(kWindowSize_, kWindowSize_));

  // Gray scale features
  if (box_img.channels() == 3) {
    cv::cvtColor(box_img, box_img, cv::COLOR_BGR2GRAY);
  }
  box_img.convertTo(box_img, CV_32FC1, 1.0 / 255);
  box_img = box_img - cv::mean(box_img).val[0];
  std::vector<cv::Mat> feat;
  feat.emplace_back(box_img);

  // Cosine Window Smoothness
  // TODO: feat size is always 1
  for (size_t i = 0; i < feat.size(); ++i) {
    feat[i] = feat[i].mul(cos_window_);
  }

  // Discrete Fourier Transform
  feature->clear();
  feature->resize(feat.size());
  for (size_t i = 0; i < feat.size(); ++i) {
    cv::dft(feat[i], (*feature)[i], cv::DFT_COMPLEX_OUTPUT);
  }

  return true;
}

double KCFComponents::CalculateScore(const BPTrackObject &tracked_obj,
                           const std::vector<cv::Mat> &z_f) {
  cv::Mat k_f = GaussianCorrelation(z_f, tracked_obj.feature_);

  cv::Mat response;
  cv::idft(ComplexMultiplication(tracked_obj.alpha_f_, k_f), response,
           cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);

  cv::Point max_loc;
  double max_val = 0.0;
  cv::minMaxLoc(response, NULL, &max_val, NULL, &max_loc);
  return max_val;
}

// TODO: img is not used
bool KCFComponents::Train(const cv::Mat &img, BPTrackObject *tracked_obj) {
  cv::Mat k_f = GaussianCorrelation(tracked_obj->feature_, tracked_obj->feature_);

  cv::Mat alpha_f = ComplexDivision(y_f_, k_f + cv::Scalar(kLambda_, 0));
  alpha_f.copyTo(tracked_obj->alpha_f_);

  return true;
}

cv::Mat KCFComponents::GaussianCorrelation(const std::vector<cv::Mat> &xf,
                                           const std::vector<cv::Mat> &yf) {
  int nn = xf[0].size().area();
  double xx = 0;
  double yy = 0;
  std::vector<cv::Mat> xyf_vector(xf.size());
  cv::Mat xy(xf[0].size(), CV_32FC1, cv::Scalar(0.0));
  cv::Mat xyf;
  cv::Mat xy_temp;
  for (unsigned int i = 0; i < xf.size(); ++i) {
    xx += cv::norm(xf[i]) * cv::norm(xf[i]) / nn;
    yy += cv::norm(yf[i]) * cv::norm(yf[i]) / nn;
    cv::mulSpectrums(xf[i], yf[i], xyf, 0, true);
    cv::idft(xyf, xy_temp, cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);
    xy += xy_temp;
  }

  cv::Mat k;
  float numel_xf = nn * xf.size();
  cv::exp((-1 / (kKernelSigma_ * kKernelSigma_)) *
              max(0.0, (xx + yy - 2 * xy) / numel_xf),
          k);
  k.convertTo(k, CV_32FC1);

  cv::Mat kf;
  dft(k, kf, cv::DFT_COMPLEX_OUTPUT);
  return kf;
}

cv::Mat KCFComponents::ComplexMultiplication(const cv::Mat &x1,
                                             const cv::Mat &x2) {
  std::vector<cv::Mat> planes1;
  cv::split(x1, planes1);

  std::vector<cv::Mat> planes2;
  cv::split(x2, planes2);

  std::vector<cv::Mat> complex(2);
  complex[0] = planes1[0].mul(planes2[0]) - planes1[1].mul(planes2[1]);
  complex[1] = planes1[0].mul(planes2[1]) + planes1[1].mul(planes2[0]);

  cv::Mat result;
  cv::merge(complex, result);
  return result;
}

cv::Mat KCFComponents::ComplexDivision(const cv::Mat &x1, const cv::Mat &x2) {
  std::vector<cv::Mat> planes1;
  cv::split(x1, planes1);

  std::vector<cv::Mat> planes2;
  cv::split(x2, planes2);

  std::vector<cv::Mat> complex(2);
  cv::Mat cc = planes2[0].mul(planes2[0]);
  cv::Mat dd = planes2[1].mul(planes2[1]);
  complex[0] =
      (planes1[0].mul(planes2[0]) + planes1[1].mul(planes2[1])) / (cc + dd);
  complex[1] =
      (-planes1[0].mul(planes2[1]) + planes1[1].mul(planes2[0])) / (cc + dd);

  cv::Mat result;
  cv::merge(complex, result);

  return result;
}

cv::Mat KCFComponents::CreateGaussianPeak(const int sizey, const int sizex) {
  cv::Mat_<float> res(sizey, sizex);

  int syh = (sizey) / 2;
  int sxh = (sizex) / 2;

  // Assume the tracking padding is still 2.5, which means the center of box is
  // the focus
  float output_sigma =
      std::sqrt(static_cast<float>(sizex) * static_cast<float>(sizey)) / 2.5f *
      0.125f;
  float mult = -0.5 / (output_sigma * output_sigma);

  for (int i = 0; i < sizey; i++) {
    for (int j = 0; j < sizex; j++) {
      int ih = i - syh;
      int jh = j - sxh;
      res(i, j) = std::exp(mult * static_cast<float>(ih * ih + jh * jh));
    }
  }
  return FFTD(res);
}

cv::Mat KCFComponents::FFTD(cv::Mat img) {
  if (img.channels() == 1) {
    cv::Mat planes[] = {cv::Mat_<float>(img),
                        cv::Mat_<float>::zeros(img.size())};
    cv::merge(planes, 2, img);
  }

  cv::dft(img, img, 0);

  return img;
}

cv::Mat KCFComponents::CalculateHann(const cv::Size &sz) {
  cv::Mat temp1(cv::Size(sz.width, 1), CV_32FC1);
  cv::Mat temp2(cv::Size(sz.height, 1), CV_32FC1);

  for (int i = 0; i < sz.width; ++i) {
    temp1.at<float>(0, i) = 0.5 * (1 - std::cos(2 * M_PI * i / (sz.width - 1)));
  }

  for (int i = 0; i < sz.height; ++i) {
    temp2.at<float>(0, i) =
        0.5 * (1 - std::cos(2 * M_PI * i / (sz.height - 1)));
  }

  return temp2.t() * temp1;
}

cv::Rect EnlargeBox(const cv::Size &img_size, const float scale,
                    const cv::Rect &box) {
  // Scale the detected search window
  float w = static_cast<float>(box.width);
  float h = static_cast<float>(box.height);
  float c_x = static_cast<float>(box.x) + w / 2.0f;
  float c_y = static_cast<float>(box.y) + h / 2.0f;

  cv::Rect res;
  res.width = static_cast<int>(w * scale);
  res.height = static_cast<int>(h * scale);
  res.x = static_cast<int>(c_x) - res.width / 2;
  res.y = static_cast<int>(c_y) - res.height / 2;

  // Sanity check
  res.x = std::max(0, res.x);
  res.y = std::max(0, res.y);
  res.width = std::max(0, res.width);
  res.height = std::max(0, res.height);
  res.width = std::min(img_size.width - res.x, res.width);
  res.height = std::min(img_size.height - res.y, res.height);
  return res;
}
}
