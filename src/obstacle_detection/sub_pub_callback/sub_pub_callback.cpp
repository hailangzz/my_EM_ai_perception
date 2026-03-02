#include "sub_pub_callback.hpp"

MultiTopicsSubscribe::MultiTopicsSubscribe()
{
    StartCallback();
}

MultiTopicsSubscribe::~MultiTopicsSubscribe()
{
}

void MultiTopicsSubscribe::CallbackWork()
{
    char temps[128];
    ros::NodeHandle ImageSubNode;
    ros::CallbackQueue CallbackQueueImage;
    ImageSubNode.setCallbackQueue(&CallbackQueueImage);
    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/device_%d/color/image_raw", 0);
    ImageSub_ = ImageSubNode.subscribe(temps, BufferSize_, &MultiTopicsSubscribe::ImageCallback, this);

    ros::NodeHandle LaserScanSubNode;
    ros::CallbackQueue CallbackQueueScan;
    LaserScanSubNode.setCallbackQueue(&CallbackQueueScan);
    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/scan");
    LaserScanSub_ = LaserScanSubNode.subscribe(temps, BufferSize_, &MultiTopicsSubscribe::LaserScanCallback, this);

    ros::NodeHandle PoseSubNode;
    ros::CallbackQueue CallbackQueuePose;
    PoseSubNode.setCallbackQueue(&CallbackQueuePose);
    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/pose_with_cov");
    PoseSub_ = PoseSubNode.subscribe(temps, BufferSize_, &MultiTopicsSubscribe::PoseCallback, this);

    ros::AsyncSpinner SpinnerImage(1, &CallbackQueueImage);
    SpinnerImage.start();

    ros::AsyncSpinner SpinnerLaser(1, &CallbackQueueScan);
    SpinnerLaser.start();

    ros::AsyncSpinner SpinnerPose(1, &CallbackQueuePose);
    SpinnerPose.start();

    ros::waitForShutdown();
}

void MultiTopicsSubscribe::StartCallback()
{
    std::thread CallbackThread(&MultiTopicsSubscribe::CallbackWork, this);
    CallbackThread.detach();
}

void MultiTopicsSubscribe::ImageCallback(const sensor_msgs::ImageConstPtr &color_image_msg)
{
    if (nullptr == color_image_msg)
    {
        std::cout << "---Error, color_image_msg input is nullptr!" << std::endl;
        return;
    }

    TopicSubData_.color_image_msg = color_image_msg;
}

void MultiTopicsSubscribe::LaserScanCallback(const sensor_msgs::LaserScan::ConstPtr &laser_msg)
{
    if (nullptr == laser_msg)
    {
        std::cout << "---Error, laser_msg input is nullptr!" << std::endl;
        return;
    }

    TopicSubData_.laser_msg = laser_msg;
}

void MultiTopicsSubscribe::PoseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg)
{
    if (nullptr == pose_cov_msg)
    {
        std::cout << "---Error, pose_cov_msg input is nullptr!" << std::endl;
        return;
    }

    TopicSubData_.pose_cov_msg = pose_cov_msg;
}

SubPubCallback::SubPubCallback()
{
    std::cout << "------ SubPubCallback constructor! ------" << std::endl;
}

SubPubCallback::SubPubCallback(int &cameraId, ros::NodeHandle &nodeHandle) : g_nodeHandle_("~")
{
    this->camera_id_ = cameraId;
    this->g_nodeHandle_ = nodeHandle;

    int ret = SubPubCallbackInit();
    if (ret > 0)
    {
        std::cout << "---Success, SubPubCallbackInit Carmera0" << camera_id_ << "work success!" << std::endl;
    }
    else
    {
        std::cout << "---Error, SubPubCallbackInit Carmera0" << camera_id_ << "work failed!" << std::endl;
    }

    if (false == UseMessageFilters_)
    {
        PtrMultiTopicsSubscribe_ = new MultiTopicsSubscribe();
    }
    else
    {
        ret = SubPubCallbackWork();
        if (ret > 0)
        {
            std::cout << "---Success, Garbage Detect SubPubCallback Carmera0" << camera_id_ << "work success!" << std::endl;
        }
        else
        {
            std::cout << "---Error, Garbage Detect SubPubCallback Carmera0" << camera_id_ << "work failed!" << std::endl;
        }
    }
}

SubPubCallback::~SubPubCallback()
{
    if (NULL != PtrMultiTopicsSubscribe_)
    {
        delete PtrMultiTopicsSubscribe_;
        PtrMultiTopicsSubscribe_ = NULL;
    }
    std::cout << "------ SubPubCallback Destructor! ------" << std::endl;
}

int SubPubCallback::SubPubCallbackInit()
{
    AiObjectsSemanticsPub_ = g_nodeHandle_.advertise<ai_result_msgs::AiObjectsSemantics>("/AiObjectsSemantics", 10);

    AiObjectsPointCloudPub_ = g_nodeHandle_.advertise<sensor_msgs::PointCloud2>("/AiObjectsPointCloud", 10);

    AiObjectsDebugImagePub_ = g_nodeHandle_.advertise<cv_bridge::CvImage>("/ObstacleDebugImage", 10);

    PoseArrayDebugPub_ = g_nodeHandle_.advertise<geometry_msgs::PoseArray>("/AiObjectPoseArray", 10);
    return 1;
}

int SubPubCallback::SubPubCallbackWork()
{
    g_nodeHandle_.param("UseDescrewCloud", UseDescrewCloud_, false);
    std::cout << "=== Info, UseDescrewCloud_ is :" << UseDescrewCloud_ << std::endl;

    char temps[128];
    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/device_%d/color/image_raw", 0);
    color_image_sub_.subscribe(g_nodeHandle_, temps, BufferSize_);

    if (true == UseDescrewCloud_)
    {
        memset(temps, '\0', sizeof(temps));
        sprintf(temps, "/descrew_cloud");
        point_cloud_sub_.subscribe(g_nodeHandle_, temps, BufferSize_);
    }
    else
    {
        memset(temps, '\0', sizeof(temps));
        sprintf(temps, "/scan");
        Laser_sub_.subscribe(g_nodeHandle_, temps, BufferSize_);
    }

    memset(temps, '\0', sizeof(temps));
    sprintf(temps, "/pose_with_cov");
    pose_sub_.subscribe(g_nodeHandle_, temps, BufferSize_);

    // 订阅图像、深度图、位置
    if (true == UseDescrewCloud_)
    {
        ImagePointPoseSynPolicy_.reset(new message_filters::Synchronizer<ImagePointPosePolicy>(ImagePointPosePolicy(BufferSize_), color_image_sub_, point_cloud_sub_, pose_sub_));
        ImagePointPoseSynPolicy_->registerCallback(boost::bind(&SubPubCallback::ImagePointPoseCallback, this, _1, _2, _3));
    }
    else
    {
        ImageLaserPoseSyncPolicy_.reset(new message_filters::Synchronizer<ImageLaserPosePolicy>(ImageLaserPosePolicy(BufferSize_), color_image_sub_, Laser_sub_, pose_sub_));
        ImageLaserPoseSyncPolicy_->registerCallback(boost::bind(&SubPubCallback::ImageLaserPoseCallback, this, _1, _2, _3));
    }

    return 1;
}

void SubPubCallback::ImageLaserPoseCallback(const sensor_msgs::ImageConstPtr &color_image_msg,
                                            const sensor_msgs::LaserScan::ConstPtr &laser_msg,
                                            const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg)
{
    if (nullptr == color_image_msg)
    {
        std::cout << "---Error, color_image_msg input is nullptr!" << std::endl;
        return;
    }

    if (nullptr == laser_msg)
    {
        std::cout << "---Error, point_cloud_msg input is nullptr!" << std::endl;
        return;
    }

    if (nullptr == pose_cov_msg)
    {
        std::cout << "---Error, pose_cov_msg input is nullptr!" << std::endl;
        return;
    }

    // 指示回调的消息是否需要更新(确保图像、点云、位姿是同一个状态的)
    if (interActiveMsgsFlag_)
    {
        interActiveMsgs_.color_image_msg = color_image_msg;
        interActiveMsgs_.laser_msg = laser_msg;
        interActiveMsgs_.pose_cov_msg = pose_cov_msg;
        interActiveMsgsFlag_ = false;
    }
}

void SubPubCallback::ImagePointPoseCallback(const sensor_msgs::ImageConstPtr &color_image_msg,
                                            const sensor_msgs::PointCloud2ConstPtr &point_cloud_msg,
                                            const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_cov_msg)
{
    if (nullptr == color_image_msg || nullptr == point_cloud_msg || nullptr == pose_cov_msg)
    {
        std::cout << "---Error, ImagePointPoseCallback input is nullptr!" << std::endl;
        return;
    }

    // 指示回调的消息是否需要更新(确保图像、点云、位姿是同一个状态的)
    if (interActiveMsgsFlag_)
    {
        interActiveMsgs_.color_image_msg = color_image_msg;
        interActiveMsgs_.point_cloud_msg = point_cloud_msg;
        interActiveMsgs_.pose_cov_msg = pose_cov_msg;
        interActiveMsgsFlag_ = false;
    }
}

int SubPubCallback::GetCallbackResult()
{
    if (true == interActiveMsgsFlag_)
    {
        interActiveMsgs_.color_image_msg = PtrMultiTopicsSubscribe_->TopicSubData_.color_image_msg;
        interActiveMsgs_.laser_msg = PtrMultiTopicsSubscribe_->TopicSubData_.laser_msg;
        interActiveMsgs_.pose_cov_msg = PtrMultiTopicsSubscribe_->TopicSubData_.pose_cov_msg;

        interActiveMsgsFlag_ = false;
    }
    return 1;
}

int SubPubCallback::RosImage2CvImage()
{
    color_image_msg_ = interActiveMsgs_.color_image_msg;
    try
    {
        if (nullptr == interActiveMsgs_.color_image_msg)
        {
            std::cout << "--- Error, interActiveMsgs_ color_image_msg is nullptr, on carmara " << camera_id_ << std::endl;
            return 0;
        }

        image_ptr_ = cv_bridge::toCvCopy(interActiveMsgs_.color_image_msg, "rgb8");
    }
    catch (cv_bridge::Exception &e)
    {
        std::cout << "--- Error, cv_bridge exception: " << e.what() << std::endl;
        return 0;
    }
    rgb_image_ = image_ptr_->image;

    return 1;
}

int SubPubCallback::RosLaser2PclPointcloud()
{
    pcl_point_cloud_.points.clear();
    laser_cloud_msg_ = interActiveMsgs_.laser_msg;

    pcl::PointXYZ point;
    double angle = 0;

    if (nullptr == interActiveMsgs_.laser_msg)
    {
        std::cout << "--- Error, interActiveMsgs_ laser_msg is nullptr " << std::endl;
        return 0;
    }

    if (interActiveMsgs_.laser_msg->ranges.size() <= 0)
    {
        std::cout << "--- Error, laser size is zero " << std::endl;
        return 0;
    }

    for (int i = 0; i < laser_cloud_msg_->ranges.size(); i++)
    {
        angle = laser_cloud_msg_->angle_min + laser_cloud_msg_->angle_increment * i;
        if (laser_cloud_msg_->ranges[i] < 0.3)
        {
            continue;
        }

        point.x = laser_cloud_msg_->ranges[i] * cos(angle);
        point.y = laser_cloud_msg_->ranges[i] * sin(angle);
        point.z = 0.0;
        pcl_point_cloud_.points.push_back(point);
    }

    return 1;
}

int SubPubCallback::RosCloud2PclPointcloud()
{
    pcl_point_cloud_.points.clear();
    point_cloud_msg_ = interActiveMsgs_.point_cloud_msg;

    if (nullptr == interActiveMsgs_.point_cloud_msg)
    {
        std::cout << "--- Error, interActiveMsgs_ point_cloud_msg is nullptr" << std::endl;
        return 0;
    }

    if (0 == interActiveMsgs_.point_cloud_msg->data.size())
    {
        std::cout << "--- Error, pointcloud size is : " << interActiveMsgs_.point_cloud_msg->data.size() << std::endl;
        return 0;
    }
    else
    {
        pcl::fromROSMsg(*(interActiveMsgs_.point_cloud_msg), pcl_point_cloud_);
    }

    return 1;
}

int SubPubCallback::RosCloud2PclCloudWork()
{
    if (true == UseDescrewCloud_)
    {
        int ret = RosCloud2PclPointcloud();
        if (ret <= 0)
        {
            std::cout << "--- Error, RosCloud2PclCloudWork RosCloud2PclPointcloud is error." << std::endl;
            return 0;
        }
    }
    else
    {
        int ret = RosLaser2PclPointcloud();
        if (ret <= 0)
        {
            std::cout << "--- Error, RosCloud2PclCloudWork RosLaser2PclPointcloud is error." << std::endl;
            return 0;
        }
    }
    return 1;
}

int SubPubCallback::RosPose2EigenPos()
{
    pose_cov_msg_ = interActiveMsgs_.pose_cov_msg;
    if (nullptr == interActiveMsgs_.pose_cov_msg)
    {
        std::cout << "--- Error, interActiveMsgs_ pose_cov_msg is nullptr, on carmara " << camera_id_ << std::endl;
        return 0;
    }
    else
    {
        tf::poseMsgToEigen(interActiveMsgs_.pose_cov_msg->pose.pose, RT_base_link_to_map_);
    }
    return 1;
}

int SubPubCallback::PubAiObjectsSemantics(std::vector<DetectObjectInfo> &DetectObjectInfoQueue)
{
    ai_result_msgs::AiObjectsSemantics SemanticsObjects;

    SemanticsObjects.header.stamp = ros::Time::now();
    SemanticsObjects.header.frame_id = "map";

    int PubFlag = 0;
    int EscalatorFlag = 0; // 针对检测到多个扶梯（单把手）则只需要发送一个mask

    for (auto Val : DetectObjectInfoQueue)
    {
        if (Val.NeedToSend)
        {
            ai_result_msgs::AiPerceptionObject SingleObject;
            SingleObject.ObjectType = Val.ClassName;

            if (PERSON == Val.DetectBox.classNum)
            {
                pcl::toROSMsg(Val.NearestAlignLaserPoint, SingleObject.ObjectPointCloud);
                SingleObject.ObjectPointCloud.width = Val.NearestAlignLaserPoint.size();

                if (true == UseDescrewCloud_)
                {
                    SingleObject.header = point_cloud_msg_->header;
                    SingleObject.ObjectPointCloud.header = point_cloud_msg_->header;
                }
                else
                {
                    SingleObject.header = laser_cloud_msg_->header;
                    SingleObject.ObjectPointCloud.header = laser_cloud_msg_->header;
                }

                SingleObject.ObjectMoveState = Val.MoveState;
                SingleObject.ObjectSpeed = Val.ObjectSpeed;
                SingleObject.ObjectOrientations.x = Val.PoseOnMap.x();
                SingleObject.ObjectOrientations.y = Val.PoseOnMap.y();
                SingleObject.ObjectOrientations.z = Val.ObjectOrientation;

                SemanticsObjects.AiObjects.push_back(SingleObject);
            }

            if (ESCALATOR == Val.DetectBox.classNum && 0 == EscalatorFlag)
            {
                SingleObject.header = color_image_msg_->header;

                geometry_msgs::Polygon MaskPolygon;
                MaskPolygon.points.resize(Val.MaskPolygon.size());
                for (int i = 0; i < Val.MaskPolygon.size(); i++)
                {
                    MaskPolygon.points[i].x = float(Val.MaskPolygon[i].x);
                    MaskPolygon.points[i].y = float(Val.MaskPolygon[i].y);
                }
                SingleObject.MaskPolygon = MaskPolygon;
                EscalatorFlag += 1;

                SemanticsObjects.AiObjects.push_back(SingleObject);
                ROS_INFO_STREAM("Info, Pub Escalator Ai Semantics.");
            }

            if (TRAFFICCONE == Val.DetectBox.classNum)
            {
                pcl::toROSMsg(Val.NearestAlignLaserPoint, SingleObject.ObjectPointCloud);
                SingleObject.ObjectPointCloud.width = Val.NearestAlignLaserPoint.size();

                if (true == UseDescrewCloud_)
                {
                    SingleObject.header = point_cloud_msg_->header;
                    SingleObject.ObjectPointCloud.header = point_cloud_msg_->header;
                }
                else
                {
                    SingleObject.header = laser_cloud_msg_->header;
                    SingleObject.ObjectPointCloud.header = laser_cloud_msg_->header;
                }
                SemanticsObjects.AiObjects.push_back(SingleObject);
            }

            PubFlag += 1;
        }
    }

    if (PubFlag >= 1)
    {
        AiObjectsSemanticsPub_.publish(SemanticsObjects);
    }

    return 1;
}

int SubPubCallback::PubPointCloud(std::vector<DetectObjectInfo> &DetectObjectInfoQueue)
{
    pcl::PointCloud<pcl::PointXYZ> PclPointCloud;
    for (auto Val : DetectObjectInfoQueue)
    {
        if (Val.NeedToSend)
        {
            PclPointCloud += Val.NearestAlignLaserPoint;
        }
    }

    sensor_msgs::PointCloud2 MsgPointCloud;
    pcl::toROSMsg(PclPointCloud, MsgPointCloud);

    if (true == UseDescrewCloud_)
    {
        MsgPointCloud.header = point_cloud_msg_->header;
    }
    else
    {
        MsgPointCloud.header = laser_cloud_msg_->header;
    }

    AiObjectsPointCloudPub_.publish(MsgPointCloud);

    return 1;
}

int SubPubCallback::PubDegbugImage(cv::Mat &RgbImage, ros::Publisher &ImagePub)
{
    cv_bridge::CvImage CvImg;
    if (true == UseDescrewCloud_)
    {
        CvImg.header = point_cloud_msg_->header;
    }
    else
    {
        CvImg.header = laser_cloud_msg_->header;
    }
    CvImg.encoding = "rgb8";

    cv::Mat ReSizeImage;
    cv::resize(RgbImage, ReSizeImage, cv::Size(640, 360));

    CvImg.image = ReSizeImage;
    sensor_msgs::Image MsgsImage;
    CvImg.toImageMsg(MsgsImage);
    ImagePub.publish(MsgsImage);

    return 1;
}

int SubPubCallback::PubObjectPoseArray(std::vector<DetectObjectInfo> &DetectObjectInfoQueue)
{
    geometry_msgs::PoseArray PoseArrays;
    PoseArrays.header.stamp = ros::Time::now();
    PoseArrays.header.frame_id = "map";

    geometry_msgs::Pose ObjPose;

    for (auto &ObjectInfo : DetectObjectInfoQueue)
    {
        if (ObjectInfo.NeedToSend)
        {
            for (auto &Val : ObjectInfo.PoseQueue)
            {
                ObjPose.position.x = Val.x();
                ObjPose.position.y = Val.y();
                ObjPose.position.z = 0;

                PoseArrays.poses.push_back(ObjPose);
            }
        }
    }

    PoseArrayDebugPub_.publish(PoseArrays);
    return 1;
}
