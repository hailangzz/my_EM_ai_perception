/************************************************
Copyright(C), 2018, PerceptIn
**************************************************/

#ifndef BEYOND_DETECTION_H
#define BEYOND_DETECTION_H

#include <iostream>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <stdio.h>
#include <stdlib.h>

#include "clipper.hpp"
#include "cuboid.h"

using namespace ClipperLib;

#define deg2rad(a) ((a) / 180.0 * M_PI)

namespace beyondtrack {
class BPTrackObject {

public:
  int object_id_ = -1;
  double bbox_[4];
  double yaw_;
  int match_times = 0;
  int input_index = -1; // inputs index;
  int track_type = 0; //0 for new, 1 for det keep, 2 for track keep
  cv::Mat sigma_3D;
  cv::Mat B1Q;
  cv::Mat origin_;
  cv::Mat bvolume_;
  cv::Mat bvolume_proj_;
  std::vector<cv::Mat> feature_;
  cv::Mat alpha_f_;

  double cd_area_;
  cv::Mat cd_2d_;
  std::vector<cv::Point> pd_2d_convhull_;
  Paths pd_2d_convhull_clip_;
  Paths cd_2d_convhull_clip_;

  std::vector<cv::Point> pd_3d_convhull_;
  std::vector<cv::Point> cd_3d_convhull_;
  Paths pd_3d_convhull_clip_;
  Paths cd_3d_convhull_clip_;

  BPTrackObject(int x, int y, int width, int height, int index)
      : input_index(index) {
    bbox_[0] = (double)x;
    bbox_[1] = (double)y;
    bbox_[2] = (double)(x + width);
    bbox_[3] = (double)(y + height);
    // std::cout << "bbox_: " << bbox_[0] << '\t' << bbox_[1] << '\t' <<
    // bbox_[2] << '\t' << bbox_[3] << '\n';
    yaw_ = deg2rad(-90);
    sigma_3D = (cv::Mat_<double>(4, 4) << 1.1, 0, 0, 0, 0, 1.1, 0, 0, 0, 0, 1.1,
                0, 0, 0, 0, deg2rad(0));
  }

  BPTrackObject(std::vector<double> det, int index) : input_index(index) {
    bbox_[0] = det[0];
    bbox_[1] = det[1];
    bbox_[2] = det[2];
    bbox_[3] = det[3];
    yaw_ = deg2rad(-90);
    sigma_3D = (cv::Mat_<double>(4, 4) << 1.1, 0, 0, 0, 0, 1.1, 0, 0, 0, 0, 1.1,
                0, 0, 0, 0, deg2rad(0));
  }

  void propagate_prev_det(cv::Mat k, cv::Mat motion) {
    // std::cout << "### Propagate previous detection　###\n";
    B1Q = origin_;
    cv::Mat bvolume = bvolume_;
    B1Q = B1Q + motion.colRange(0, 3).t();
    bvolume += repeat(motion.colRange(0, 3), bvolume.size().height, 1);
    bvolume -= repeat(B1Q.t(), bvolume.size().height, 1);
    bvolume = get_boundingbox_volume(
        bvolume, motion.at<double>(0, 3)); // translated_cuboid);
    origin_ = B1Q;
    bvolume_ = bvolume;
    bvolume_proj_ = bvolume_ * k.t();
    bvolume_proj_.colRange(0, 3) /= repeat(bvolume_proj_.col(2), 1, 3);

    // Pre-calculate the convexhull -- 3d --
    cv::Mat pd_3d_xz = cv::Mat(bvolume_.size().height, 2, CV_64FC1);
    bvolume_.col(0).copyTo(pd_3d_xz.col(0));
    bvolume_.col(2).copyTo(pd_3d_xz.col(1));
    pd_3d_xz.convertTo(pd_3d_xz, CV_32FC1);

    pd_3d_convhull_ = get_convhull(pd_3d_xz * 100); // due to cast

    Paths pd_3d_convhull_clip(1);
    for (const auto &e : pd_3d_convhull_) {
      pd_3d_convhull_clip[0] << IntPoint(e.x, e.y);
    }
    pd_3d_convhull_clip_ = pd_3d_convhull_clip;

    // Pre-calculate the convexhull -- 2d --
    cv::Mat pd_2d = bvolume_proj_.colRange(0, 2);
    pd_2d.convertTo(pd_2d, CV_32FC1);

    pd_2d_convhull_ = get_convhull(pd_2d);

    Paths pd_2d_convhull_clip(1);
    for (const auto &e : pd_2d_convhull_) {
      pd_2d_convhull_clip[0] << IntPoint(e.x, e.y);
    }
    pd_2d_convhull_clip_ = pd_2d_convhull_clip;
  }

  void propagate_cur_det(cv::Mat cuboid, const ObjectCuboid &obj_cuboid,
                         double h, cv::Mat k, cv::Mat inv_k, cv::Mat n) {
    // std::cout << "Propagate current detection\n";
    cv::Mat b1Q =
        (cv::Mat_<double>(3, 1) << bbox_[0] + (bbox_[2] - bbox_[0]) / 2,
         bbox_[3], 1.0);
    // B1Q is the 3d position in world
    B1Q = (h * inv_k * b1Q) / (n * inv_k * b1Q);
    // apply offset which is a function of yaw and get car's origin.
    double offset_z = calc_offset_base_yaw(obj_cuboid);
    B1Q.at<double>(0, 2) += offset_z;
    cv::Mat bvolume =
        get_boundingbox_volume(cuboid, yaw_); // translated_cuboid);
    origin_ = B1Q;
    //      std::cout<<origin_.at<double>(0,0)<<","
    //               <<origin_.at<double>(0,1)<<","
    //               <<origin_.at<double>(0,2)<<std::endl;
    cv::Mat offset = (cv::Mat_<double>(1, 3) << 0, obj_cuboid.avg_w / 2., 0);
    bvolume_ = bvolume - repeat(offset, bvolume.size().height, 1);
    //      for(int i=0;i<8;++i){
    //        std::cout<<bvolume.at<double>(i,0)<<","
    //                 <<bvolume.at<double>(i,1)<<","
    //                 <<bvolume.at<double>(i,2)<<std::endl;
    //      }
    bvolume_proj_ = bvolume_ * k.t();
    bvolume_proj_.colRange(0, 3) /= repeat(bvolume_proj_.col(2), 1, 3);

    // Pre-calculate the convexhull -- 3d --
    cv::Mat bvolume_xy = cv::Mat(bvolume_.size().height, 2, CV_64FC1);
    bvolume_.col(0).copyTo(bvolume_xy.col(0));
    bvolume_.col(2).copyTo(bvolume_xy.col(1));
    //      bvolume_xy.convertTo(bvolume_xy, CV_32FC1);
    //      for(int i=0;i<8;++i){
    //        std::cout<<bvolume_xy.at<double>(i,0)<<","
    //                 <<bvolume_xy.at<double>(i,1)<<std::endl;
    //      }

    cd_3d_convhull_ = get_convhull(bvolume_xy * 100); // due to cast

    Paths cd_3d_convhull_clip(1);
    for (const auto &e : cd_3d_convhull_) {
      cd_3d_convhull_clip[0] << IntPoint(e.x, e.y);
    }
    cd_3d_convhull_clip_ = cd_3d_convhull_clip;

    // Pre-calculate the convexhull -- 2d --
    cd_2d_ = (cv::Mat_<double>(4, 2) << bbox_[0], bbox_[1], bbox_[2], bbox_[1],
              bbox_[2], bbox_[3], bbox_[0], bbox_[3]);

    Paths cd_2d_convhull_clip(1);
    for (int i = 0; i < 4; ++i) {
      cd_2d_convhull_clip[0] << IntPoint((int)cd_2d_.at<double>(i, 0),
                                         (int)cd_2d_.at<double>(i, 1));
    }
    cd_2d_convhull_clip_ = cd_2d_convhull_clip;

    cd_area_ = (bbox_[3] - bbox_[1]) * (bbox_[2] - bbox_[0]);
  }

private:
  double calc_offset_base_yaw(const ObjectCuboid &obj_cuboid) {
    double offset;
    double l = obj_cuboid.avg_l / 2.;
    double w = obj_cuboid.avg_w / 2.;
    cv::Mat car_bottom_plane =
        (cv::Mat_<double>(4, 2) << -l, -w, l, -w, l, w, -l, w);
    car_bottom_plane = car_bottom_plane.t();

    cv::Mat rot =
        (cv::Mat_<double>(2, 2) << cos(yaw_), -sin(yaw_), sin(yaw_), cos(yaw_));
    cv::Mat car_bottom_plane_rot = (rot * car_bottom_plane).t();
    cv::Mat sum_mat;
    cv::reduce(car_bottom_plane_rot, sum_mat, 1, cv::REDUCE_SUM);
    double min_val, max_val;
    cv::Point min_loc = cv::Point(0, 0);
    cv::Point max_loc = cv::Point(0, 0);
    cv::Mat cvmat = sum_mat;
    cv::minMaxLoc(cvmat, &min_val, &max_val, &min_loc, &max_loc);
    offset = abs(car_bottom_plane_rot.at<double>(max_loc.y, 1) -
                 car_bottom_plane_rot.at<double>(min_loc.y, 1)) /
             2.;
    return offset;
  }

  cv::Mat get_boundingbox_volume(cv::Mat cuboid, double ry) {
    double ry_n = sigma_3D.at<double>(3, 3);
    cv::Mat centered_pts = cuboid; // cuboid - repeat(B1Q.t(), 8, 1);
    // ry_n = 0.5;
    cv::Mat rot_pts_plus_yaw = centered_pts * rot_mat_y(ry_n).t();
    cv::Mat rot_pts_minus_yaw = centered_pts * rot_mat_y(-ry_n).t();
    cv::Mat pts;
    vconcat(centered_pts, rot_pts_plus_yaw, pts);
    vconcat(pts, rot_pts_minus_yaw, pts);

    cv::Mat scale_mat = sigma_3D(cv::Range(0, 3), cv::Range(0, 3));
    cv::Mat bvolume = pts * scale_mat;
    // cv::Mat m_bvolume = -bvolume;
    // cv::cvThreshold(bvolume, bvolume);

    bvolume = bvolume * rot_mat_y(ry).t();
    bvolume = bvolume + repeat(B1Q.t(), bvolume.size().height, 1);
    return bvolume;
  }

  std::vector<cv::Point> get_convhull(cv::Mat mat_2d) {
    int size_pd = mat_2d.size().height;
    std::vector<cv::Point> mat_2d_convhull(1);
    std::vector<cv::Point> mat_2d_vec;
    for (int i = 0; i < size_pd; ++i) {
      cv::Mat a = mat_2d.row(i);
      cv::Point b = (cv::Point)a;
      mat_2d_vec.push_back(b);
    }

    cv::convexHull(mat_2d_vec, mat_2d_convhull, false);
    return mat_2d_convhull;
  }

  cv::Mat rot_mat_x(double r) {
    return (cv::Mat_<double>(3, 3) << 1.0, 0.0, 0.0, 0.0, cos(r), -sin(r), 0.0,
            sin(r), cos(r));
  }

  cv::Mat rot_mat_y(double r) {
    return (cv::Mat_<double>(3, 3) << cos(r), 0.0, sin(r), 0.0, 1.0, 0.0,
            -sin(r), 0.0, cos(r));
  }

  cv::Mat rot_mat_z(double r) {
    return (cv::Mat_<double>(3, 3) << cos(r), -sin(r), 0.0, sin(r), cos(r), 0.0,
            0.0, 0.0, 1.0);
  }
};
} // namespace beyondtrack

#endif
