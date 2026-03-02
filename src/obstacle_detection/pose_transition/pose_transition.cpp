#include "pose_transition.hpp"
PoseTransition::PoseTransition(int &cameraId, ros::NodeHandle &nodeHandle) : g_nodeHandle_("~")
{
    this->camera_Id_ = cameraId;
    this->g_nodeHandle_ = nodeHandle;
    int ret = ReadParameters();
    ret = PoseTransitionInit();

    std::cout << "=== PoseTransition init camera0" << camera_Id_ << " finished and success!" << std::endl;
}

PoseTransition::~PoseTransition()
{
}

// 参数读取，已经改为从launch中启动参数服务器，这里读
int PoseTransition::ReadParameters()
{
    std::vector<double> vector_cam1_K;
    // 美高底盘中间有rgb相机，后续传感器外惨均可从机器的urdf中获取
    g_nodeHandle_.getParam("cam1_K", vector_cam1_K);

    cv::Mat mat_cam1_K(vector_cam1_K);
    cam1_K_ = mat_cam1_K.reshape(0, 3).clone();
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
            if (2 == camera_Id_)
            {
                {
                    tf_listener.waitForTransform("base_footprint", "laser_link", ros::Time(0), ros::Duration(3.0));
                    tf_listener.lookupTransform("base_footprint", "laser_link", ros::Time(0), transform);
                    Eigen::Translation3d translation(transform.getOrigin().getX(), transform.getOrigin().getY(), transform.getOrigin().getZ());
                    tf::Matrix3x3(transform.getRotation()).getEulerYPR(yaw, pitch, roll);

                    Eigen::AngleAxisd rot_x(roll, Eigen::Vector3d::UnitX());
                    Eigen::AngleAxisd rot_y(pitch, Eigen::Vector3d::UnitY());
                    Eigen::AngleAxisd rot_z(yaw, Eigen::Vector3d::UnitZ());
                    E_lidar_2_base_ = (translation * rot_z * rot_y * rot_x).matrix();
                    std::cout << "=== E_lidar_2_base_ : " << std::endl;
                    std::cout << E_lidar_2_base_ << std::endl;
                }

                {
                    tf_listener.waitForTransform("shunyu_cam_0", "laser_link", ros::Time(0), ros::Duration(3.0)); // camera_link
                    tf_listener.lookupTransform("shunyu_cam_0", "laser_link", ros::Time(0), transform);
                    Eigen::Translation3d translation(transform.getOrigin().getX(), transform.getOrigin().getY(), transform.getOrigin().getZ());
                    tf::Matrix3x3(transform.getRotation()).getEulerYPR(yaw, pitch, roll);

                    Eigen::AngleAxisd rot_x(roll, Eigen::Vector3d::UnitX());
                    Eigen::AngleAxisd rot_y(pitch, Eigen::Vector3d::UnitY());
                    Eigen::AngleAxisd rot_z(yaw, Eigen::Vector3d::UnitZ());
                    E_lidar_2_camera_ = (translation * rot_z * rot_y * rot_x).matrix();
                    std::cout << "=== E_lidar_2_camera_ : " << std::endl;
                    std::cout << E_lidar_2_camera_ << std::endl;

                    cv::eigen2cv(E_lidar_2_camera_, lidar_2_camera_mat_);

                    std::cout << "=== cam1_K_ : " << std::endl;
                    std::cout << cam1_K_ << std::endl;

                    lidar_to_camera_trans_ = cam1_K_ * lidar_2_camera_mat_;
                    std::cout << "=== lidar_to_camera_trans_ : " << std::endl;
                    std::cout << lidar_to_camera_trans_ << std::endl;
                }
            }

            break;
        }
        catch (tf::TransformException ex)
        {
            ROS_WARN("SubPusCallbackParamInit, %s", ex.what());
        }
    }

    E_lidar_to_map_(0, 3) = 0;
    E_lidar_to_map_(1, 3) = 0;

    return 1;
}

int PoseTransition::GetObjectPointcloud(std::vector<DetectObjectInfo> &DetectObjects, pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw)
{
    cv::Mat world(4, 1, cv::DataType<double>::type);
    cv::Mat pixel(3, 1, cv::DataType<double>::type);
    cv::Point pt;

    float sx = 0, sy = 0, sz = 0;

    for (int i = 0; i < pcl_cloud_raw.size(); i++)
    {
        sx = pcl_cloud_raw.points[i].x;
        sy = pcl_cloud_raw.points[i].y;
        sz = pcl_cloud_raw.points[i].z;

        if (isnan(sx) || isinf(sx) || isnan(sy) || isinf(sy))
        {
            continue;
        }

        if (sx > 7.0 || sy < -4.0 || sy > 4.0 || sz > 1.0)
        {
            continue;
        }

        world.at<double>(0, 0) = sx;
        world.at<double>(1, 0) = sy;
        world.at<double>(2, 0) = 0.0; // sz;
        world.at<double>(3, 0) = 1;

        pixel = lidar_to_camera_trans_ * world;

        if (!isinf(pixel.at<double>(0, 0)) && !isnan(pixel.at<double>(0, 0)))
        {
            pt.x = pixel.at<double>(0, 0) / pixel.at<double>(2, 0);
            pt.y = pixel.at<double>(1, 0) / pixel.at<double>(2, 0);
        }
        else
        {
            continue;
        }

        for (auto &Val : DetectObjects)
        {
            // 对于非常近的目标对齐后的点云可能在图像上没有办法显示，需要进行约束
            if (pt.y > 719 && pt.y > Val.DetectBox.ymax && Val.DetectBox.ymax > 700)
            {
                pt.y = Val.DetectBox.ymax - 1;
            }

            // 对于单线激光雷达不用关注y方向
            if (Val.DetectBox.xmin <= pt.x && pt.x <= Val.DetectBox.xmax && Val.DetectBox.ymin < pt.y && pt.y < Val.DetectBox.ymax)
            {
                Val.RectAlignLaserPoint.push_back(pcl_cloud_raw.points[i]);
                Val.RectAlignLaserPointOnImage.push_back(pt);
            }
        }
    }

    int ret = 0;
    for (auto &Val : DetectObjects)
    {
        ret = GetObjectNearestPointcloud(Val, Val.RectAlignLaserPoint, Val.NearestAlignLaserPoint, Val.NearestAlignLaserPointOnImage);
    }

    return 1;
}

int PoseTransition::GetObjectNearestPointcloud(DetectObjectInfo &ObjectInfo, pcl::PointCloud<pcl::PointXYZ> &RectAlignLaserPoint, pcl::PointCloud<pcl::PointXYZ> &NearestAlignLaserPoint, std::vector<cv::Point> &NearestAlignLaserPointOnImage)
{
    cv::Mat world(4, 1, cv::DataType<double>::type);
    cv::Mat pixel(3, 1, cv::DataType<double>::type);
    cv::Point pt;

    int PointCloudNum = RectAlignLaserPoint.size();
    if (PointCloudNum >= 2)
    {
        std::sort(RectAlignLaserPoint.begin(), RectAlignLaserPoint.end(), [](pcl::PointXYZ &Point1, pcl::PointXYZ &Point2) -> bool
                  { return (sqrt(pow(Point1.x, 2) + pow(Point1.y, 2)) < sqrt(pow(Point2.x, 2) + pow(Point2.y, 2))); });
    }
    else
    {
        return 0;
    }

    std::vector<int> XPoint;
    std::vector<int> YPoint;
    pcl::PointCloud<pcl::PointXYZ> NearestPoint;
    std::vector<cv::Point> NearestPointOnImage;

    for (int i = 0; i < PointCloudNum; i++)
    {
        if (fabs(ObjectInfo.BoxDistance - RectAlignLaserPoint.points[i].x) > 2.0)
        {
            continue;
        }

        if (NearestPointOnImage.size() >= 4)
        {
            break;
        }

        world.at<double>(0, 0) = RectAlignLaserPoint.points[i].x;
        world.at<double>(1, 0) = RectAlignLaserPoint.points[i].y;
        world.at<double>(2, 0) = 0.0; // RectAlignLaserPoint.points[i].z;
        world.at<double>(3, 0) = 1;

        pixel = lidar_to_camera_trans_ * world;
        pt.x = pixel.at<double>(0, 0) / pixel.at<double>(2, 0);
        pt.y = pixel.at<double>(1, 0) / pixel.at<double>(2, 0);

        if (pt.y > 719 && pt.y > ObjectInfo.DetectBox.ymax && ObjectInfo.DetectBox.ymax > 700)
        {
            pt.y = ObjectInfo.DetectBox.ymax - 1;
        }

        XPoint.push_back(pt.x);
        YPoint.push_back(pt.y);

        NearestPoint.points.push_back(RectAlignLaserPoint.points[i]);
        NearestPointOnImage.push_back(pt);
    }

    // 离群点云去除
    if (NearestPointOnImage.size() >= 2)
    {
        // 对 X 的坐标求均值和方差
        float XSum = std::accumulate(std::begin(XPoint), std::end(XPoint), 0.0);
        float XMean = XSum / XPoint.size();
        float XStdev = 0.0;
        for (int i = 0; i < XPoint.size(); i++)
        {
            XStdev = XStdev + pow(XPoint[i] - XMean, 2);
        }
        XStdev = sqrt(XStdev / XPoint.size());

        // 对 Y 的坐标求均值和方差
        float YSum = std::accumulate(std::begin(YPoint), std::end(YPoint), 0.0);
        float YMean = YSum / YPoint.size();
        float YStdev = 0.0;
        for (int i = 0; i < YPoint.size(); i++)
        {
            YStdev = YStdev + pow(YPoint[i] - YMean, 2);
        }
        YStdev = sqrt(YStdev / YPoint.size());

        // 保留标志位
        std::vector<int> ReserveFlag;
        for (auto Val : NearestPointOnImage)
        {
            if (fabs(float(Val.x) - XMean) / XStdev > 1.5 || fabs(float(Val.y) - YMean) / YStdev > 1.5)
            {
                ReserveFlag.push_back(0);
            }
            else
            {
                ReserveFlag.push_back(1);
            }
        }

        // 将有效点云保存到输出结果中
        for (int i = 0; i < ReserveFlag.size(); i++)
        {
            if (ReserveFlag[i] == 1)
            {
                NearestAlignLaserPoint.points.push_back(NearestPoint.points[i]);
                NearestAlignLaserPointOnImage.push_back(NearestPointOnImage[i]);
            }
        }
    }
    else
    {
        for (int i = 0; i < NearestPoint.size(); i++)
        {
            NearestAlignLaserPoint.points.push_back(NearestPoint.points[i]);
            NearestAlignLaserPointOnImage.push_back(NearestPointOnImage[i]);
        }
    }

    return 1;
}

// 将目标位置坐标转换到地图
int PoseTransition::GetObjectPose(pcl::PointCloud<pcl::PointXYZ> &pcl_cloud_raw, Eigen::Isometry3d &RT_base_link_to_map)
{
    double x_mean = 0;
    double y_mean = 0;
    double z_mean = 0;

    pcl::PointXYZ target;
    int ValidPointCloudNum = 0;

    for (int i = 0; i < pcl_cloud_raw.points.size(); i++)
    {
        target = pcl_cloud_raw[i];
        if (isnan(target.x) || isnan(target.y) || isnan(target.z) || isinf(target.x) || isinf(target.y) || isinf(target.z))
        {
            continue;
        }
        else
        {
            x_mean += target.x;
            y_mean += target.y;
            z_mean += target.z;
            ValidPointCloudNum += 1;
        }
    }

    if (0 == ValidPointCloudNum)
    {
        object_position_.x() = 0;
        object_position_.y() = 0;

        std::cout << "Warning, GetObjectPose ValidPointCloudNum point cloud number is zero!" << std::endl;
        return 0;
    }
    else
    {
        x_mean /= double(ValidPointCloudNum);
        y_mean /= double(ValidPointCloudNum);
        z_mean /= double(ValidPointCloudNum);
    }

    RT_base_link_to_map(2, 3) = 0;

    E_lidar_to_map_ = RT_base_link_to_map * E_lidar_2_base_;

    if (isnan(E_lidar_to_map_(0, 3)) || isnan(E_lidar_to_map_(1, 3)) || isinf(E_lidar_to_map_(0, 3)) || isinf(E_lidar_to_map_(1, 3)))
    {
        E_lidar_to_map_(0, 3) = 0;
        E_lidar_to_map_(1, 3) = 0;
    }

    Eigen::Vector4d point_camera(x_mean, y_mean, z_mean, 1);

    object_position_ = E_lidar_to_map_ * point_camera;
    return 1;
}
