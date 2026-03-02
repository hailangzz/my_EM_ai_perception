#include "pose_transition.hpp"

PoseTransition::PoseTransition(int &cameraId, ros::NodeHandle &nodeHandle) : GNodeHandle_("~")
{
  this->CameraId_ = cameraId;
  this->GNodeHandle_ = nodeHandle;
  int ret = ReadParameters();
  ret = PoseTransitionInit();
  std::cout << "=== PoseTransition init camera0" << CameraId_ << " finished and success!" << std::endl;
}

PoseTransition::~PoseTransition()
{
}

// 参数读取，已经改为从launch中启动参数服务器，这里读
int PoseTransition::ReadParameters()
{
  GNodeHandle_.param("x_pixel_shift", x_pixel_shift_, 10);
  GNodeHandle_.param("y_pixel_shift", y_pixel_shift_, 10);

  std::cout << "x_pixel_shift: " << x_pixel_shift_ << std::endl;
  std::cout << "y_pixel_shift: " << y_pixel_shift_ << std::endl;

  std::vector<double> vector_cam1_K;
  // 美高底盘中间有rgb相机，后续传感器外惨均可从机器的urdf中获取
  GNodeHandle_.getParam("cam1_K", vector_cam1_K);

  cv::Mat mat_cam1_K(vector_cam1_K);
  cam1_K = mat_cam1_K.reshape(0, 3).clone();
  return 1;
}

int PoseTransition::PoseTransitionInit()
{
  tf::TransformListener tf_listener;
  tf::StampedTransform transform;

  double roll, pitch, yaw;
  while (ros::ok())
  {
    try
    {
      ROS_INFO("Waiting for tf");
      tf_listener.waitForTransform("base_footprint", "camera_01_link", ros::Time(0), ros::Duration(3.0));
      tf_listener.lookupTransform("base_footprint", "camera_01_link", ros::Time(0), transform);
      Eigen::Translation3d translation(transform.getOrigin().getX(), transform.getOrigin().getY(), transform.getOrigin().getZ());

      tf::Matrix3x3(transform.getRotation()).getEulerYPR(yaw, pitch, roll);
      Eigen::AngleAxisd rot_x(roll, Eigen::Vector3d::UnitX());
      Eigen::AngleAxisd rot_y(pitch, Eigen::Vector3d::UnitY());
      Eigen::AngleAxisd rot_z(yaw, Eigen::Vector3d::UnitZ());

      E_camera1_to_base_footprint_ = (translation * rot_z * rot_y * rot_x).matrix();
      std::cout << "=== E_camera1_to_base_footprint_ : " << std::endl;
      std::cout << E_camera1_to_base_footprint_ << std::endl;
      break;
    }
    catch (tf::TransformException ex)
    {
      ROS_WARN("SubPusCallbackParamInit, %s", ex.what());
    }
  }

  pcl_cloud_to_image_.width = 640;
  pcl_cloud_to_image_.height = 480;

  pcl::PointXYZ pclPoint = {0, 0, 0};

  for (int i = 0; i < pcl_cloud_to_image_.width; ++i)
  {
    for (int j = 0; j < pcl_cloud_to_image_.height; ++j)
    {
      pcl_cloud_to_image_.points.push_back(pclPoint);
    }
  }

  return 1;
}

// 获取 rgb_image 的分辨率
int PoseTransition::GetRgbImageResolution(int img_width, int img_height)
{
  if (0 == img_width || 0 == img_height)
  {
    std::cout << "=== Error, PoseTransition GetRgbImageResolution img_width or img_height is zero." << std::endl;
    return 0;
  }

  image_width_ = img_width;
  image_height_ = img_height;

  return 1;
}

// 将下采样的点云转换回图像坐标系（和RGB图像对齐）
int PoseTransition::DownSamplingCloudPointToImage(pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw)
{
  if (pcl_cloud_raw.size() <= 10)
  {
    return 0;
  }

  pcl::PointXYZ pclPoint = {NAN, NAN, NAN};
  pcl_cloud_to_image_.points.assign(pcl_cloud_to_image_.width * pcl_cloud_to_image_.height, pclPoint);

  cv::Mat world(4, 1, cv::DataType<double>::type);
  cv::Mat pixel(3, 1, cv::DataType<double>::type);
  cv::Point pt;

  for (int i = 0; i < pcl_cloud_raw.size(); i++)
  {
    world.at<double>(0, 0) = pcl_cloud_raw.points[i].x;
    world.at<double>(1, 0) = pcl_cloud_raw.points[i].y;
    world.at<double>(2, 0) = pcl_cloud_raw.points[i].z;
    world.at<double>(3, 0) = 1;

    // std::cout << "world:" << world << std::endl;

    pixel = cam1_K * world;

    if (!isinf(pixel.at<double>(0, 0)) && !isnan(pixel.at<double>(0, 0)))
    {
      pt.x = int(pixel.at<double>(0, 0) / pixel.at<double>(2, 0));
      pt.y = int(pixel.at<double>(1, 0) / pixel.at<double>(2, 0));

      if (pt.x >= 0 && pt.x < image_width_ && pt.y >= 0 && pt.y < 480)
      {
        // pcl_cloud_to_image_.points[pt.x * pt.y] = pcl_cloud_raw[i];
        pcl_cloud_to_image_.at(pt.x, pt.y) = pcl_cloud_raw.points[i];
      }
    }
    else
    {
      continue;
    }
  }

  if (pcl_cloud_to_image_.points.size() <= 0)
  {
    std::cout << "=== Error, DownSamplingCloudPointToImage pcl_cloud_to_image points size is error." << std::endl;
    return 0;
  }

  return 1;
}

int PoseTransition::ProcessPoseTransition(DetectionRect &DetectRectResult, Eigen::Isometry3d &RT_base_link_to_map)
{
  RT_base_link_to_map(2, 3) = 0;
  E_camera_to_map_ = RT_base_link_to_map * E_camera1_to_base_footprint_;

  // 对机器位置进行校验
  if (isnan(E_camera_to_map_(0, 3)) || isnan(E_camera_to_map_(1, 3)) || isinf(E_camera_to_map_(0, 3)) || isinf(E_camera_to_map_(1, 3)))
  {
    E_camera_to_map_(0, 3) = 0;
    E_camera_to_map_(1, 3) = 0;
  }

  DetectionRect DetectRect = {0};
  DetectRect.xmin = DetectRectResult.xmin;
  DetectRect.ymin = DetectRectResult.ymin;
  DetectRect.xmax = DetectRectResult.xmax;
  DetectRect.ymax = DetectRectResult.ymax;

  int result_center_x = floor((float(DetectRect.xmin) + float(DetectRect.xmax)) / 2.0);
  int result_center_y = floor((float(DetectRect.ymin) + float(DetectRect.ymax)) / 2.0);

  if (result_center_y > (image_height_ - 1))
  {
    result_center_y = (image_height_ - 1);
  }
  if (result_center_x > (image_width_ - 1))
  {
    result_center_x = (image_width_ - 1);
  }

  if (result_center_y < 0)
  {
    result_center_y = 0;
  }
  if (result_center_x < 0)
  {
    result_center_x = 0;
  }

  int pixel_shift = 5;

  int center_x_begin = (floor(result_center_x - pixel_shift) > 0) ? floor(result_center_x - pixel_shift) : 0;
  int center_x_end = (floor(result_center_x + pixel_shift) < (image_width_ - 1)) ? floor(result_center_x + pixel_shift) : (image_width_ - 1);
  int center_y_begin = (floor(result_center_y - pixel_shift) > 0) ? floor(result_center_y - pixel_shift) : 0;
  int center_y_end = (floor(result_center_y + pixel_shift) < (image_height_ - 1)) ? floor(result_center_y + pixel_shift) : (image_height_ - 1);

  double x_mean = 0;
  double y_mean = 0;
  double z_mean = 0;
  int count = 0;
  pcl::PointXYZ target;

  for (int i = center_x_begin; i < center_x_end; i++)
  {
    for (int j = center_y_begin; j < center_y_end; j++)
    {
      target = pcl_cloud_to_image_.at(i, j);

      if (isnan(target.x) || isnan(target.y) || isnan(target.z) || isinf(target.x) || isinf(target.y) || isinf(target.z))
      {
        continue;
      }
      else
      {
        x_mean += target.x;
        y_mean += target.y;
        z_mean += target.z;
        count++;
      }
    }
  }
  if (0 == count)
  {
    x_mean = 0;
    y_mean = 0;
    z_mean = 0;

    Eigen::Vector4d point_camera(x_mean, y_mean, z_mean, 1);
    position_map_cloud_ = E_camera_to_map_ * point_camera;
    return 0;
  }
  else
  {
    x_mean /= double(count);
    y_mean /= double(count);
    z_mean /= double(count);
  }
  Eigen::Vector4d point_camera(x_mean, y_mean, z_mean, 1);
  position_map_cloud_ = E_camera_to_map_ * point_camera;
  return 1;
}

// 高度计算
int PoseTransition::ComputeObjectHeightByCloud(DetectionRect &DetectRectResult)
{
  int x_low = (floor(DetectRectResult.xmin - x_pixel_shift_) > 0) ? floor(DetectRectResult.xmin - x_pixel_shift_) : 0;
  int x_high = (floor(DetectRectResult.xmax + x_pixel_shift_) < (image_width_ - 1)) ? floor(DetectRectResult.xmax + x_pixel_shift_) : (image_width_ - 1);
  int y_low = (floor(DetectRectResult.ymin - y_pixel_shift_) > 0) ? floor(DetectRectResult.ymin - y_pixel_shift_) : 0;
  int y_high = (floor(DetectRectResult.ymax + y_pixel_shift_) < (image_height_ - 1)) ? floor(DetectRectResult.ymax + y_pixel_shift_) : (image_height_ - 1);

  // 原始坐标系加上地面的点云
  pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud_raw(new pcl::PointCloud<pcl::PointXYZ>);
  // 原始坐标系目标的点云
  pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud_obj(new pcl::PointCloud<pcl::PointXYZ>);

  // 目标点云
  ObjectPointCloud_.points.clear();

  pcl::PointXYZ target;

  for (int i = x_low; i <= x_high; i++)
  {
    for (int j = y_low; j <= y_high; j++)
    {
      target = pcl_cloud_to_image_.at(i, j);

      if ((isnan(target.x) || isnan(target.y) || isnan(target.z) || isinf(target.x) || isinf(target.y) || isinf(target.z)))
      {
        continue;
      }
      else
      {
        ObjectPointCloud_.points.push_back(target);
        point_cloud_obj->push_back(target);
      }
    }
  }

  object_height_ = 0.0;
  // 处理目标点云

  pcl::transformPointCloud(*point_cloud_obj, point_cloud_map_obj_, E_camera_to_map_);
  std::vector<double> point_z_obj(point_cloud_map_obj_.points.size());
  for (int i = 0; i < point_cloud_map_obj_.points.size(); i++)
  {
    if (isnan(point_cloud_map_obj_.points[i].z) || isinf(point_cloud_map_obj_.points[i].z))
    {
      continue;
    }
    else
    {
      point_z_obj.push_back(point_cloud_map_obj_.points[i].z);
    }
  }

  // 将点云进行排序，默认升序列
  sort(point_z_obj.begin(), point_z_obj.end());

  double min_obj = 0.0;
  double max_obj = 0.0;

  if (0 == point_z_obj.size())
  {
    ROS_INFO_STREAM("Info no point_z_obj point cloud!");
    return 0;
  }
  else if (point_z_obj.size() <= 5)
  {
    ROS_INFO_STREAM("Info point_z_obj number is 1.");
    max_obj = point_z_obj[point_z_obj.size() - 1];
    min_obj = point_z_obj[0];
  }
  else
  {
    min_obj = (point_z_obj[0] + point_z_obj[1] + point_z_obj[2]) / 3;
    max_obj = (point_z_obj[point_z_obj.size() - 1] + point_z_obj[point_z_obj.size() - 2] + point_z_obj[point_z_obj.size() - 3]) / 3;
  }

  object_height_ = max_obj - min_obj;

  return 1;
}

int PoseTransition::DBProcessPose(const float &XDistance, const float &YDistance, Eigen::Isometry3d &RT_base_link_to_map)
{
  PositionMapDB_ = {0, 0, 0, 0};
  RT_base_link_to_map(2, 3) = 0;
  Eigen::Vector4d point_camera(YDistance + 0.2703, -XDistance - 0.01, -0.07, 1);
  PositionMapDB_ = RT_base_link_to_map * point_camera;
  return 1;
}
