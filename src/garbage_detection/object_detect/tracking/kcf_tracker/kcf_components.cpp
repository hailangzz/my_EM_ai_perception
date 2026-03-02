
//#include "fhog.hpp"
#include "kcf_tracker/kcf_components.h"

KCFComponents::KCFComponents()
    : kWindowSize_(50), cell_size_(1), kKernelSigma_(0.5f), kLambda_(0.0001f), learningRate(0.00f) {}

bool KCFComponents::Init() {
  y_f_ = CreateGaussianPeak(kWindowSize_ / cell_size_, kWindowSize_ / cell_size_);
  cos_window_ = CalculateHann(y_f_.size());

  return true;
}

bool KCFComponents::GetFeatures(const cv::Mat &img, const cv::Rect &box, std::vector<cv::Mat> *feature) {
  // Fixed image patch size

  //  cv::Mat box_img = img(box);
  cv::Mat box_img = GetPaddingBoxData(img, box);
  // TODO: how about some rois are quite large or small?
  cv::resize(box_img, box_img, cv::Size(kWindowSize_, kWindowSize_));

  // Gray scale features
  if (box_img.channels() == 3) {
    cv::cvtColor(box_img, box_img, cv::COLOR_BGR2GRAY);
  }
  box_img.convertTo(box_img, CV_32FC1, 1.0 / 255);
  std::vector<cv::Mat> feat;

  //  feat = FHoG::extract(box_img,2,cell_size_);
  //
  //  box_img = box_img - cv::mean(box_img).val[0];
  cv::Mat mean, std_dev;
  cv::meanStdDev(box_img, mean, std_dev);
  box_img = box_img - mean.at<double>(0, 0);
  box_img = box_img / (std_dev.at<double>(0, 0) + std::numeric_limits<double>::epsilon());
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

bool KCFComponents::UpdateFeatures(std::vector<cv::Mat> &pre_feature, const std::vector<cv::Mat> &cur_feature) {
  if (pre_feature.size() != cur_feature.size()) return false;
  for (int i = 0; i < pre_feature.size(); ++i) {
    pre_feature[i] = (1 - learningRate) * pre_feature[i] + cur_feature[i] * learningRate;
  }
  return true;
}

bool KCFComponents::Detect(const TrackRoi &tracked_obj, const std::vector<cv::Mat> &z_f, float *score, cv::Point *loc) {
  cv::Mat k_f = GaussianCorrelation(z_f, tracked_obj.x_f);

  cv::Mat response;
  cv::idft(ComplexMultiplication(tracked_obj.alpha_f, k_f), response, cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);

  cv::Point max_loc;
  double max_val = 0.0;
  cv::minMaxLoc(response, NULL, &max_val, NULL, &max_loc);
  *score = static_cast<float>(max_val);
  if (loc) *loc = max_loc;
  //  if (loc) {
  //    cv::resize(response, response, cv::Size(100, 100));
  //    cv::imshow(to_string(tracked_obj.track_id), response);
  //  }
  return true;
}

// TODO: img is not used
bool KCFComponents::Train(const cv::Mat &img, TrackRoi *tracked_obj) {
  cv::Mat k_f = GaussianCorrelation(tracked_obj->x_f, tracked_obj->x_f);

  cv::Mat alpha_f = ComplexDivision(y_f_, k_f + cv::Scalar(kLambda_, 0));
  if (tracked_obj->alpha_f.empty()) {
    //    std::cout << "new: " << tracked_obj->track_id << std::endl;
    alpha_f.copyTo(tracked_obj->alpha_f);
  } else {
    //    std::cout << "old: " << tracked_obj->track_id << std::endl;
    tracked_obj->alpha_f = (1 - learningRate) * tracked_obj->alpha_f + alpha_f * learningRate;
  }

  return true;
}

cv::Mat KCFComponents::GaussianCorrelation(const std::vector<cv::Mat> &xf, const std::vector<cv::Mat> &yf) {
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
  cv::exp((-1 / (kKernelSigma_ * kKernelSigma_)) * max(0.0, (xx + yy - 2 * xy) / numel_xf), k);
  k.convertTo(k, CV_32FC1);

  cv::Mat kf;
  dft(k, kf, cv::DFT_COMPLEX_OUTPUT);
  return kf;
}

cv::Mat KCFComponents::ComplexMultiplication(const cv::Mat &x1, const cv::Mat &x2) {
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
  complex[0] = (planes1[0].mul(planes2[0]) + planes1[1].mul(planes2[1])) / (cc + dd);
  complex[1] = (-planes1[0].mul(planes2[1]) + planes1[1].mul(planes2[0])) / (cc + dd);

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
  float output_sigma = std::sqrt(static_cast<float>(sizex) * static_cast<float>(sizey)) / 2.5f * 0.125f;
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
    cv::Mat planes[] = {cv::Mat_<float>(img), cv::Mat_<float>::zeros(img.size())};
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
    temp2.at<float>(0, i) = 0.5 * (1 - std::cos(2 * M_PI * i / (sz.height - 1)));
  }

  return temp2.t() * temp1;
}

cv::Mat KCFComponents::GetPaddingBoxData(const cv::Mat &img, const cv::Rect &box) {
  auto tl = box.tl();
  auto br = box.br();
  tl.x = std::max(0, tl.x);
  tl.y = std::max(0, tl.y);
  br.x = std::min(img.size().width - 1, br.x);
  br.y = std::min(img.size().height - 1, br.y);

  int add_top, add_bottom, add_left, add_right;
  add_left = tl.x - box.tl().x;
  add_top = tl.y - box.tl().y;
  add_right = box.br().x - br.x;
  add_bottom = box.br().y - br.y;

  cv::Rect res(tl, br);
  //  std::cout << box_in_ret << std::endl;
  //  std::cout << ret_image.size() << std::endl;
  cv::Mat img_box = img(res);
  cv::copyMakeBorder(img_box, img_box, add_top, add_bottom, add_left, add_right, cv::BORDER_REPLICATE);
  //  if (add_bottom || add_left || add_top || add_right) cv::imshow("margin", img_box);
  return std::move(img_box);
}