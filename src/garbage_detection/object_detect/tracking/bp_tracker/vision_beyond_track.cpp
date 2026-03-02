/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#include "bp_tracker/vision_beyond_track.h"
#include "bp_tracker/base_size.h"

#if (CV_MAJOR_VERSION <= 2)
#include <opencv2/contrib/contrib.hpp>
#else

#include "gencolors.cpp"

#endif
#include "bp_tracker/base_size.h"

const static double MAX_VALUE = 1000;
const static double THRES_SCORE = 70;
const static int PRESERVED_FRAMES = 3;
int beyondtrack::BeyondTracker::global_id_ = 1;

namespace beyondtrack {
BeyondTracker::BeyondTracker(std::string class_label, cv::Mat &k_)
    : class_label_(std::move(class_label)) {
  camera_k_ = k_;
  camera_inv_k_ = camera_k_.inv();
  obj_cuboid_ = BaseSize::GetBaseCuboid(class_label_);
  canonical_cuboid_ = create_cuboid();
  kcf_component_.Init();
}

void BeyondTracker::initialize(cv::Mat in_angle, double in_height) {
  for (auto &&cd : cur_detections_) {
    cd.object_id_ = global_id_;
    global_id_++;
    cd.propagate_cur_det(canonical_cuboid_, obj_cuboid_, in_height, camera_k_,
                         camera_inv_k_, in_angle);
  }
  prev_detections_ = cur_detections_;
  prev_pose_ = cur_pose_;
  initialized_ = true;
}

cv::Mat BeyondTracker::create_cuboid() {
  double l = obj_cuboid_.avg_l / 2;
  double h = obj_cuboid_.avg_h / 2;
  double w = obj_cuboid_.avg_w / 2;
  cv::Mat cuboid = (cv::Mat_<double>(8, 3) << -l, h, -w, l, h, -w, -l, h, w, l,
                    h, w, -l, -h, -w, l, -h, -w, -l, -h, w, l, -h, w);
  return cuboid;
}

void BeyondTracker::propagate_detections(cv::Mat &img, cv::Mat n, double h) {
  for (auto &&cd : cur_detections_) {
    cd.propagate_cur_det(canonical_cuboid_, obj_cuboid_, h, camera_k_,
                         camera_inv_k_, n);
    //    cv::Rect box = EnlargeBox(img.size(), 2.5f,
    //                              cv::Rect(cv::Point(cd.bbox_[0],
    //                              cd.bbox_[1]),
    //                                       cv::Point(cd.bbox_[2],
    //                                       cd.bbox_[3])));
    //
    //    kcf_component_.GetFeatures(img, box, &cd.feature_);
    //    kcf_component_.Train(img, &cd);
  }
  for (auto &&pd : prev_detections_) {
    pd.propagate_prev_det(camera_k_, motion_);
  }
}

void BeyondTracker::cost_visualize() {
  cv::Mat _3d_3d_show(1000, 500, CV_8UC3, Scalar(255, 255, 255));
  cv::Mat _2d_2d_show(800, 1500, CV_8UC3, Scalar(255, 255, 255));
  for (auto &&cd : cur_detections_) {
    std::cout << class_label_ << std::endl;
    std::cout << cd.cd_3d_convhull_[0].x << "," << cd.cd_3d_convhull_[0].y
              << std::endl;
    std::cout << cd.cd_3d_convhull_[2].x << "," << cd.cd_3d_convhull_[2].y
              << std::endl;
    std::cout << cd.bbox_[0] << "," << cd.bbox_[2] << std::endl;
    std::cout << cd.B1Q.at<double>(0, 0) << "," << cd.B1Q.at<double>(0, 2)
              << std::endl;
    cv::rectangle(_3d_3d_show, cd.cd_3d_convhull_[0] / 10 + Point(250, 0),
                  cd.cd_3d_convhull_[2] / 10 + Point(250, 0), Scalar(0, 0, 255),
                  FILLED, LINE_8);
    cv::rectangle(_2d_2d_show, Point(cd.bbox_[0], cd.bbox_[1]),
                  Point(cd.bbox_[2], cd.bbox_[3]), Scalar(0, 0, 255), 1,
                  LINE_8);
  }
  for (auto &&pd : prev_detections_) {
    cv::rectangle(_3d_3d_show, pd.pd_3d_convhull_[0] / 10 + Point(250, 0),
                  pd.pd_3d_convhull_[2] / 10 + Point(250, 0), Scalar(0, 255, 0),
                  1, LINE_8);
    for (int i = 0; i < pd.pd_2d_convhull_.size(); ++i) {
      cv::line(_2d_2d_show, pd.pd_2d_convhull_[i],
               pd.pd_2d_convhull_[(i + 1) % pd.pd_2d_convhull_.size()],
               Scalar(0, 255, 0), 1, LINE_8);
    }
  }
  cv::line(_3d_3d_show, Point(250, 0), Point(250, 1000), Scalar(100, 100, 100),
           1, LINE_8);
  for (int i = 100; i < 1000; i += 100) {
    cv::line(_3d_3d_show, Point(0, i), Point(500, i), Scalar(100, 100, 100), 1,
             LINE_8);
  }
  cv::imshow(class_label_ + "_3d", _3d_3d_show);
  cv::imshow(class_label_ + "_2d", _2d_2d_show);
  cv::waitKey(1);
}

std::vector<std::vector<double>> BeyondTracker::generate_score_matrices() {
  std::vector<std::vector<double>> array;
  for (auto &&pd : prev_detections_) {
    std::vector<double> tmp_array;
    for (auto &&cd : cur_detections_) {
      double score_2d = get_3d2d_score(cd, pd);
      double score_3d = get_3d3d_score(cd, pd);
      double kcf_score = 0;
      //      kcf_score = kcf_component_.CalculateScore(pd, cd.feature_);
      //      kcf_score = (5 - kcf_score) * 100;
      //      if (score_2d > 60)
      //        kcf_score = MAX_VALUE;
      double score = all_wts_[0] * score_3d + all_wts_[1] * score_2d +
                     all_wts_[2] * kcf_score;
      if (score > MAX_VALUE) {
        score = MAX_VALUE;
      }
      tmp_array.push_back(score);
      //      std::cout << "pre: " << pd.object_id_ << ", cur: " <<
      //      cd.object_id_ << '\n'; std::cout << "Score 2d: " << score_2d <<
      //      '\n'; std::cout << "Score 3d: " << score_3d << '\n';
      //      std::cout << "Score: " << score << '\n';
    }
    array.push_back(tmp_array);
  }
  return array;
}

void BeyondTracker::process(cv::Mat &cur_img, cv::Mat &prev_img,
                            std::vector<BPTrackObject> &in_detections,
                            cv::Mat in_pose, cv::Mat in_angle,
                            double in_height) {
  cur_detections_ = in_detections;
  cur_pose_ = in_pose;

  //  if (in_detections.empty()) {
  //    initialized_ = false;
  //    return;
  //  }

  //  if (!initialized_) {
  //    std::cout<<"initialized"<<std::endl;
  //    initialize(in_angle, in_height);
  //    return;
  //  }

  motion_ = -(cur_pose_ - prev_pose_);
  motion_.at<double>(0, 3) =
      deg2rad(0); // TODO: subscribe from lidar localizer or camera localizer
  // motion *= (1.72 / 44);

  // auto start = std::chrono::system_clock::now();
  propagate_detections(cur_img, in_angle, in_height);
  // auto end = std::chrono::system_clock::now();
  // auto dur = end - start;
  // auto msec =
  // std::chrono::duration_cast<std::chrono::milliseconds>(dur).count();
  // std::cout << "propagate_detections: " << msec << " milli sec \in_angle";

  // Cost estimation
  // start = std::chrono::system_clock::now();
  std::vector<std::vector<double>> cost_matrix = generate_score_matrices();
  // end = std::chrono::system_clock::now();
  // dur = end - start;
  // msec = std::chrono::duration_cast<std::chrono::milliseconds>(dur).count();
  // std::cout << "generate_score_matrices: " << msec << " milli sec \in_angle";

  // start = std::chrono::system_clock::now();
  HungarianAlgorithm HungAlgo;
  std::vector<int> assignment;

  // double cost =
  if (!cur_detections_.empty() && !cost_matrix.empty()) {
    HungAlgo.Solve(cost_matrix, assignment);
  } else {
    assignment.assign(cost_matrix.size(), -1);
  }

  // end = std::chrono::system_clock::now();
  // dur = end - start;
  // msec = std::chrono::duration_cast<std::chrono::milliseconds>(dur).count();
  // std::cout << "HungarianAlgorithm: " << msec << " milli sec \in_angle";

  for (unsigned int x = 0; x < cost_matrix.size(); x++) {
    if ((assignment[x] != -1) &&
        (cost_matrix[x][assignment[x]] < THRES_SCORE)) {
      /// process matched objects
      // std::cout << x << "," << assignment[x] << "\t";
      cur_detections_[assignment[x]].object_id_ =
          prev_detections_[x].object_id_;
      cur_detections_[assignment[x]].track_type = 1;
      cur_detections_[assignment[x]].match_times = PRESERVED_FRAMES;
    } else if ((prev_detections_[x].match_times--) > 0) {
      cv::Rect2d update_roi;
      if (inner_trackers_.find(prev_detections_[x].object_id_) ==
              inner_trackers_.end() ||
          prev_detections_[x].match_times + 1 == PRESERVED_FRAMES) {
        inner_trackers_[prev_detections_[x].object_id_] =
            cv::TrackerKCF::create();
        cv::Rect2d pre_roi(
            prev_detections_[x].bbox_[0], prev_detections_[x].bbox_[1],
            prev_detections_[x].bbox_[2] - prev_detections_[x].bbox_[0],
            prev_detections_[x].bbox_[3] - prev_detections_[x].bbox_[1]);
        inner_trackers_[prev_detections_[x].object_id_]->init(prev_img,
                                                              pre_roi);
        inner_trackers_[prev_detections_[x].object_id_]->update(prev_img,
                                                                update_roi);
      }
      bool tracking_done =
          inner_trackers_[prev_detections_[x].object_id_]->update(cur_img,
                                                                  update_roi);
      /// process unmatched objects
      if (tracking_done) {
        prev_detections_[x].track_type = 2;
        prev_detections_[x].bbox_[0] = update_roi.tl().x;
        prev_detections_[x].bbox_[1] = update_roi.tl().y;
        prev_detections_[x].bbox_[2] = update_roi.br().x;
        prev_detections_[x].bbox_[3] = update_roi.br().y;
        cur_detections_.push_back(prev_detections_[x]);
      }
    } else {
      inner_trackers_.erase(prev_detections_[x].object_id_);
    }
  }

  for (auto &&cd : cur_detections_) {
    if (cd.object_id_ == -1) {
      cd.track_type = 0;
      cd.object_id_ = global_id_++;
    }
  }

  //  cost_visualize();

  prev_detections_ = cur_detections_;
  prev_pose_ = cur_pose_;
}

std::vector<BPTrackObject> &BeyondTracker::get_results() {
  return cur_detections_;
}

double BeyondTracker::get_3d2d_score(BPTrackObject &cd, BPTrackObject &pd) {
  Paths solution;
  Clipper c;
  c.AddPaths(pd.pd_2d_convhull_clip_, ptSubject, true);
  c.AddPaths(cd.cd_2d_convhull_clip_, ptClip, true);
  c.Execute(ctIntersection, solution, pftNonZero, pftNonZero);
  if (solution.size() > 0) {
    //    c.Execute(ctUnion, solution, pftNonZero, pftNonZero);
    auto area_in = Area(solution[0]);
    double area_target = cd.cd_area_;
    return (1 - area_in / area_target) * 100;
  } else {
    return MAX_VALUE;
  }
}

double BeyondTracker::get_3d3d_score(BPTrackObject &cd, BPTrackObject &pd) {
  Paths solution;
  Clipper c;
  c.AddPaths(cd.cd_3d_convhull_clip_, ptSubject, true);
  c.AddPaths(pd.pd_3d_convhull_clip_, ptClip, true);
  c.Execute(ctIntersection, solution, pftNonZero, pftNonZero);
  if (solution.size() > 0) {
    //    c.Execute(ctUnion, solution, pftNonZero, pftNonZero);
    auto area_in = Area(solution[0]);
    double area_target = cv::contourArea(cd.cd_3d_convhull_);
    return (1 - area_in / area_target) * 100;
  } else {
    return MAX_VALUE;
  }
}
} // namespace beyondtrack
