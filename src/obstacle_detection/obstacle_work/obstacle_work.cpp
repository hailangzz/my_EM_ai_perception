#include "obstacle_work.hpp"

ImortantObstacle::ImortantObstacle()
{
}

ImortantObstacle::ImortantObstacle(int camera_id, ros::NodeHandle &nodeHandle) : NodeHandle_("~")
{
    this->CameraId_ = camera_id;
    this->NodeHandle_ = nodeHandle;
    int ret = ImortantObstacleInit();
}

ImortantObstacle::~ImortantObstacle()
{
    int ret = ImortantObstacleDeInit();
}

int ImortantObstacle::ImortantObstacleInit()
{
    std::string RootPath = ros::package::getPath("obstacle_detection");
    char ModelPath[256];
    std::string temp_str;

    NodeHandle_.param("save_frequency", SaveFrequency_, 5);
    std::cout << "SaveFrequency_ : " << SaveFrequency_ << std::endl;

    NodeHandle_.param("ObstacleWorkDistance", ObstacleWorkDistance_, 2.5);
    std::cout << "ObstacleWorkDistance_ : " << ObstacleWorkDistance_ << std::endl;

    NodeHandle_.param("TrackFillingFrame", TrackFillingFrame_, false);
    std::cout << "=== Info, TrackFillingFrame_ :" << TrackFillingFrame_ << std::endl;

    NodeHandle_.param("ConfigStartObstacleDetect", ConfigStartObstacleDetect_, false);
    std::cout << "=== Info, ConfigStartObstacleDetect_ :" << ConfigStartObstacleDetect_ << std::endl;

    NodeHandle_.param("SegClallFrequency", SegClallFrequency_, 5);
    std::cout << "SegClallFrequency_: " << SegClallFrequency_ << std::endl;

    NodeHandle_.param("OpenEscalator", OpenEscalator_, false);
    std::cout << "OpenEscalator_: " << OpenEscalator_ << std::endl;

    NodeHandle_.param("OpenTrafficcone", OpenTrafficcone_, false);
    std::cout << "OpenTrafficcone_: " << OpenTrafficcone_ << std::endl;

    NodeHandle_.param("UsePersonClassifier", UsePersonClassifier_, false);
    std::cout << "UsePersonClassifier_: " << UsePersonClassifier_ << std::endl;

    NodeHandle_.param("save_result", SaveResultForDebug_, false);
    std::cout << "=== Info, SaveResultForDebug_ is :" << SaveResultForDebug_ << std::endl;
    if (SaveResultForDebug_)
    {
        int ret = MakeDirForSaveDebugImage(SaveMainPath_);
    }

    if (NULL == PtrSubPubCallback_)
    {
        PtrSubPubCallback_ = new SubPubCallback(CameraId_, NodeHandle_);
        ROS_INFO("=== Success, PtrSubPubCallback_ Init finished!");

        if (NULL == PtrSubPubCallback_)
        {
            ROS_ERROR("=== Error, ImortantObstacleInit PtrSubPubCallback_ failed!");
            return 0;
        }
    }

    if (NULL == PtrDetector_)
    {
        temp_str.clear();
        NodeHandle_.getParam("model_path_camera02", temp_str);
        sprintf(ModelPath, "%s/%s", RootPath.c_str(), temp_str.c_str());
        std::cout << " === model_path_camera02 = " << ModelPath << std::endl;

        PtrDetector_ = new Detector(ModelPath, 3);
        ROS_INFO("=== Success, PtrDetector_ Init finished!");

        if (NULL == PtrDetector_)
        {
            ROS_ERROR("=== Error, ImortantObstacleInit PtrDetector_ failed!");
            return 0;
        }
    }

    if (OpenEscalator_)
    {
        if (NULL == PtrSegment_)
        {
            temp_str.clear();
            NodeHandle_.getParam("model_path_camera02_seg", temp_str);
            sprintf(ModelPath, "%s/%s", RootPath.c_str(), temp_str.c_str());
            std::cout << " === Segment model_path = " << ModelPath << std::endl;

            PtrSegment_ = new Segment(ModelPath, 2);
            ROS_INFO("=== Success, PtrSegment_ Init finished!");

            if (NULL == PtrSegment_)
            {
                ROS_ERROR("=== Error, ImortantObstacleInit PtrSegment_ failed!");
                return 0;
            }
        }
    }

    if (UsePersonClassifier_)
    {
        if (NULL == PtrClassifier_)
        {
            temp_str.clear();
            NodeHandle_.getParam("model_path_person_classifier", temp_str);
            sprintf(ModelPath, "%s/%s", RootPath.c_str(), temp_str.c_str());
            std::cout << " === person classifier model_path = " << ModelPath << std::endl;

            PtrClassifier_ = new Classifier(ModelPath, 2, 96, 160);
            ROS_INFO("=== Success, PtrClassifier_ Init finished!");

            if (NULL == PtrClassifier_)
            {
                ROS_ERROR("=== Error, ImortantObstacleInit PtrClassifier_ failed!");
                return 0;
            }
        }
    }

    if (NULL == PtrPoseTransition_)
    {
        PtrPoseTransition_ = new PoseTransition(CameraId_, NodeHandle_);
        ROS_INFO("=== Success, PtrPoseTransition_ Init finished!");

        if (NULL == PtrPoseTransition_)
        {
            ROS_ERROR("=== Error, ImortantObstacleInit PtrPoseTransition_ failed!");
            return 0;
        }
    }

    int BottomTemp = DistanceToYMax(ObstacleWorkDistance_);
    if (BottomTemp <= 0)
    {
        ObstacleWorkBottom_ = 455;
    }
    else
    {
        ObstacleWorkBottom_ = BottomTemp;
    }
    std::cout << "ObstacleWorkBottom_: " << ObstacleWorkBottom_ << std::endl;

    ConstrainedRegionRect_.xmin = 16;
    ConstrainedRegionRect_.ymin = ObstacleWorkBottom_;
    ConstrainedRegionRect_.xmax = 1253;
    ConstrainedRegionRect_.ymax = 719;

    // 扶梯约束区域
    float Temp = ObstacleWorkDistance_;
    if (Temp <= 2.0)
    {
        Temp += 0.7;
    }
    BottomTemp = DistanceToYMax(Temp);
    if (BottomTemp <= 0)
    {
        BottomTemp = 455;
    }

    ConstrainedRegionEscalator_.xmin = 16;
    ConstrainedRegionEscalator_.ymin = BottomTemp;
    ConstrainedRegionEscalator_.xmax = 1253;
    ConstrainedRegionEscalator_.ymax = 719;
    return 0;
}

int ImortantObstacle::ImortantObstacleDeInit()
{
    if (NULL != PtrSubPubCallback_)
    {
        delete PtrSubPubCallback_;
        PtrSubPubCallback_ = NULL;
    }

    if (NULL != PtrDetector_)
    {
        delete PtrDetector_;
        PtrDetector_ = NULL;
    }

    if (NULL != PtrPoseTransition_)
    {
        delete PtrPoseTransition_;
        PtrPoseTransition_ = NULL;
    }

    if (NULL != PtrClassifier_)
    {
        delete PtrClassifier_;
        PtrClassifier_ = NULL;
    }

    if (NULL != PtrSegment_)
    {
        delete PtrSegment_;
        PtrSegment_ = NULL;
    }

    if (NULL != PtrSubPubCallback_ || NULL != PtrDetector_ || NULL != PtrPoseTransition_ || NULL != PtrClassifier_ || NULL != PtrSegment_)
    {
        std::cout << "Error, ImortantObstacleDeInit failed! " << std::endl;
        return 0;
    }

    return 0;
}

int ImortantObstacle::MakeDirForSaveDebugImage(std::string &path)
{
    std::string MainPath = ros::package::getPath("obstacle_detection");
    std::cout << "---Info, Detect save image MainPath: " << MainPath << std::endl;

    struct timeval now_time;
    gettimeofday(&now_time, NULL);
    time_t tt = now_time.tv_sec;
    tm *temp = localtime(&tt);
    char time_str[256] = {0};
    sprintf(time_str, "%s/obs_%04d_%02d_%02d_%02d_%02d_%02d", MainPath.c_str(), temp->tm_year + 1900, temp->tm_mon + 1, temp->tm_mday, temp->tm_hour, temp->tm_min, temp->tm_sec);
    auto oldmask = umask(0);
    path += time_str;
    mkdir(path.c_str(), 0777);
    umask(oldmask);
    path += "/";
    std::cout << "---Info, Save image for debug path is:" << path << std::endl;

    return 1;
}

int ImortantObstacle::GetDetectResult()
{
    int ret = 0;
    if (NULL != PtrSubPubCallback_->PtrMultiTopicsSubscribe_)
    {
        ret = PtrSubPubCallback_->GetCallbackResult();
    }

    if (true == PtrSubPubCallback_->interActiveMsgsFlag_)
    {
        std::cout << "Warning, Synchronization callback failed on Frame " << FrameIndex_ << "!" << std::endl;
        ROS_WARN("Warning, Synchronization callback failed!");
        return 0;
    }

    ret = PtrSubPubCallback_->RosImage2CvImage();
    if (ret <= 0)
    {
        std::cout << "Error, RosImage2CvImage failed! " << std::endl;
        ROS_ERROR("=== Error, RosImage2CvImage failed!");
        PtrSubPubCallback_->interActiveMsgsFlag_ = true;
        return 0;
    }

    ret = PtrDetector_->DetectorWork(PtrSubPubCallback_->rgb_image_);
    if (ret <= 0 || PtrDetector_->DetectRectResults_.empty())
    {
        PtrSubPubCallback_->interActiveMsgsFlag_ = true;
        return 0;
    }

    ret = PtrSubPubCallback_->RosCloud2PclCloudWork();
    if (ret <= 0)
    {
        std::cout << "Error, RosCloud2PclCloudWork failed! " << std::endl;
        ROS_ERROR("=== Error, RosCloud2PclCloudWork failed!");
        PtrSubPubCallback_->interActiveMsgsFlag_ = true;
        return 0;
    }

    ret = PtrSubPubCallback_->RosPose2EigenPos();
    if (ret <= 0)
    {
        std::cout << "Error, RosPose2EigenPos failed! " << std::endl;
        ROS_ERROR("=== Error, RosPose2EigenPos failed!");
        PtrSubPubCallback_->interActiveMsgsFlag_ = true;
        return 0;
    }

    // 点云、位姿更新完了, 可以回调获取下一个消息了
    PtrSubPubCallback_->interActiveMsgsFlag_ = true;

    return 1;
}

float ImortantObstacle::GetBinaryClassifyResult(DetectionRect &DetectRect)
{
    DetectionRect TempRect;
    int XPading = int(float(DetectRect.xmax - DetectRect.xmin) * 0.1);
    int YPading = int(float(DetectRect.ymax - DetectRect.ymin) * 0.05);

    TempRect.xmin = DetectRect.xmin - XPading > 0 ? DetectRect.xmin - XPading : 0;
    TempRect.xmax = DetectRect.xmax + XPading < PtrSubPubCallback_->rgb_image_.cols ? DetectRect.xmax + XPading : PtrSubPubCallback_->rgb_image_.cols - 1;

    TempRect.ymin = DetectRect.ymin - YPading > 0 ? DetectRect.ymin - YPading : 0;
    TempRect.ymax = DetectRect.ymax + YPading < PtrSubPubCallback_->rgb_image_.rows ? DetectRect.ymax + YPading : PtrSubPubCallback_->rgb_image_.rows - 1;

    im_rect Rect;
    Rect.x = TempRect.xmin;
    Rect.y = TempRect.ymin;
    Rect.width = TempRect.xmax - TempRect.xmin;
    Rect.height = TempRect.ymax - TempRect.ymin;

    int ret = PtrClassifier_->ClassifierWork(PtrSubPubCallback_->rgb_image_, Rect);
    if (ret <= 0)
    {
        std::cout << "---Error, PtrClassifier_ ClassifierWork failed!" << std::endl;
        return 0;
    }

    // 分类输出 "背景类", "背景类得分", "非背景类", "非背景类得分"
    float ClassifyScore = PtrClassifier_->ClassifyResult_[3];

    return ClassifyScore;
}

bool ImortantObstacle::InConstrainedRegion(DetectionRect &DetectRect)
{
    int XCenter = int(float(DetectRect.xmin + DetectRect.xmax) / 2.0);
    if (PERSON == DetectRect.classNum)
    {
        if (XCenter < ConstrainedRegionRect_.xmin || XCenter > ConstrainedRegionRect_.xmax || DetectRect.ymax < ConstrainedRegionRect_.ymin)
        {
            return false;
        }
    }
    else if (ESCALATOR == DetectRect.classNum)
    {
        if (XCenter < ConstrainedRegionEscalator_.xmin || XCenter > ConstrainedRegionEscalator_.xmax || DetectRect.ymax < ConstrainedRegionEscalator_.ymin)
        {
            return false;
        }
    }
    else if (TRAFFICCONE == DetectRect.classNum)
    {
        if (DetectRect.ymax > 710 || DetectRect.ymax < ConstrainedRegionRect_.ymin)
        {
            return false;
        }
    }

    return true;
}

int ImortantObstacle::GetObejectSpeedStateOrientation(DetectObjectInfo &ObjectInfo)
{
    if (ObjectInfo.DetectedNum < SendNeedFrameNum_)
    {
        return 0;
    }

    std::vector<float> PoseX;
    std::vector<float> PoseY;
    for (auto Val : ObjectInfo.PoseQueue)
    {
        if (0 == Val.x() && 0 == Val.y())
        {
            continue;
        }
        PoseX.push_back(float(Val.x()));
        PoseY.push_back(float(Val.y()));
    }

    float Speed = 0.0;
    bool MoveState = false;
    float Theta = 0.0;
    float PoseVaribleX = 0.0;
    float PoseVaribleY = 0.0;

    if (PoseX.size() >= SendNeedFrameNum_)
    {
        // 目标运动速度
        float Distances = 0;
        for (int i = 1; i < PoseX.size(); i++)
        {
            Distances += sqrt(pow((PoseX[i] - PoseX[i - 1]), 2) + pow((PoseY[i] - PoseY[i - 1]), 2));
        }
        Speed = Distances / ((PoseY.size() - 1) * 0.125);

        // 目标朝向
        Theta = atan((PoseY[PoseY.size() - 1] - PoseY[0]) / (PoseX[PoseX.size() - 1] - PoseX[0] + 0.00001));

        // 目标运动状态
        std::sort(PoseX.begin(), PoseX.end());
        std::sort(PoseY.begin(), PoseY.end());

        PoseVaribleX = fabs(PoseX[0] - PoseX[PoseX.size() - 1]);
        PoseVaribleY = fabs(PoseY[0] - PoseY[PoseY.size() - 1]);

        if (((PoseVaribleX > 0.4 || PoseVaribleY > 0.4) && Speed > 0.01) || Speed > 0.6)
        {
            MoveState = true;
        }
    }

    // 目标速度
    ObjectInfo.ObjectSpeed = Speed;

    // 目标朝向
    ObjectInfo.ObjectOrientation = Theta;

    // 目标运动状态
    ObjectInfo.MoveState = MoveState;

    // X Y 方向位置分别最大值和最小值的绝对值
    ObjectInfo.PoseVaribleX = PoseVaribleX;
    ObjectInfo.PoseVaribleY = PoseVaribleY;

    return 1;
}

float ImortantObstacle::IOU(DetectionRect &Rect1, DetectionRect &Rect2)
{
    int maxX = (Rect1.xmin > Rect2.xmin) ? Rect1.xmin : Rect2.xmin;
    int maxY = (Rect1.ymin > Rect2.ymin) ? Rect1.ymin : Rect2.ymin;
    int minX = (Rect1.xmax > Rect2.xmax) ? Rect2.xmax : Rect1.xmax;
    int minY = (Rect1.ymax > Rect2.ymax) ? Rect2.ymax : Rect1.ymax;

    maxX = ((minX - maxX) > 0) ? (minX - maxX) : 0;
    maxY = ((minY - maxY) > 0) ? (minY - maxY) : 0;

    float iou = maxX * maxY;
    float area1 = (Rect1.xmax - Rect1.xmin) * (Rect1.ymax - Rect1.ymin);
    float area2 = (Rect2.xmax - Rect2.xmin) * (Rect2.ymax - Rect2.ymin);
    iou = iou / (area1 + area2 - iou + 0.0005);

    return iou;
}

int ImortantObstacle::VectorEraseLostObject(std::vector<DetectObjectInfo> &ObjectQueue)
{
    std::vector<DetectObjectInfo>::iterator Iter;
    for (Iter = ObjectQueue.begin(); Iter != ObjectQueue.end();)
    {
        if (FrameIndex_ - Iter->FrameIndex > 200 || ObjectQueue.size() > 50)
        {
            Iter = ObjectQueue.erase(Iter);
        }
        else
        {
            ++Iter;
        }
    }

    return 1;
}

bool ImortantObstacle::IsRepateObjectByPose(Eigen::Vector4d &CurrentPose, Eigen::Vector4d &HistoryPose, int &DetectClassNum)
{
    Eigen::Vector4d VDist = CurrentPose - HistoryPose;
    float distacne = std::sqrt(std::pow(VDist[0], 2) + std::pow(VDist[1], 2));
    float x_distance = std::fabs(VDist.x());
    float y_distance = std::fabs(VDist.y());

    if (0 == DetectClassNum)
    {
        if (distacne < 0.4)
        {
            return true;
        }
    }
    else
    {
        if (distacne < 0.5)
        {
            return true;
        }
    }

    return false;
}

float ImortantObstacle::ComputeDistance(int YMax)
{
    float Distance = 0.0;
    if (YMax < 0 || YMax > 720)
    {
        std::cout << "Error, ComputeDistance input YMax is " << YMax << std::endl;
        return Distance;
    }
    // 输出单位是米(m)
    Distance = -2.00024403e-07 * float(YMax * YMax * YMax) + 3.75351686e-04 * float(YMax * YMax) - 2.37135483e-01 * float(YMax) + 5.12123567e+01;
    if (YMax < 0 || YMax > 720)
    {
        std::cout << "Error, ComputeDistance compute output Distance is " << Distance << std::endl;
        return 0;
    }

    return Distance;
}

int ImortantObstacle::DistanceToYMax(float Distance)
{
    int YMax = 0;
    if (Distance < 0 || Distance > 3.5)
    {
        std::cout << "Error, DistanceToYMax input Distance is " << Distance << std::endl;
        return YMax;
    }

    // 输入距离值, 输出YMax
    YMax = int(-54.63573683 * (Distance * Distance * Distance) + 331.85294089 * (Distance * Distance) - 714.89314233 * Distance + 1004.89691038);
    if (YMax < 0 || YMax > 720)
    {
        std::cout << "Error, DistanceToYMax compute output YMax is " << YMax << std::endl;
        return 0;
    }

    return YMax;
}

int ImortantObstacle::ImportantObstaclesWork()
{
    ros::Rate loop_rate(10);
    usleep(50 * 1000);

    int ret = 0;
    bool CurrentObjectIsRepate = false;
    bool NeedToSendFlag = false;
    std::vector<DetectObjectInfo> DetectObjects;

    while (ros::ok())
    {
        FrameIndex_ += 1;

        ros::spinOnce();
        loop_rate.sleep();

        // HMI上打开、关闭（扶梯等）AI功能状态
        ret = GetHmiOpenAiDetectStatus();

        // 通过配置启动AI障碍物检测功能
        if (false == ConfigStartObstacleDetect_)
        {
            std::cout << "Info, obstacle detect no start, frame index = " << FrameIndex_ << "!" << std::endl;
            continue;
        }
        std::cout << "Info, FrameIndex_ = " << FrameIndex_ << std::endl;

        NeedToSendFlag = false;
        DetectObjects.clear();

        EscalatorContours_.clear();
        EscalatorHierarchy_.clear();
        EscalatorRectXCenter_.clear();
        HaveValidContour_ = false;

        // 得到检测结果
        if (GetDetectResult() <= 0)
        {
            std::cout << "Notice, No object on camera0" << CameraId_ << ", FrameIndex_ = " << FrameIndex_ << std::endl;
            continue;
        }
        std::cout << "Notice, Camera0" << CameraId_ << " Detect num is:" << PtrDetector_->DetectRectResults_.size() << std::endl;

        // 是否开启扶梯功能
        if (OpenEscalator_)
        {
            ret = CallEscalatorSeg(PtrDetector_->DetectRectResults_);
            if (ret <= 0)
            {
                std::cout << "Warn, CallEscalatorSeg failed , SegmentWork return 0." << std::endl;
                continue;
            }
        }

        // 将历史目标全部置为不需发送
        for (auto &HistoryValue : DetectObjectInfoQueue_)
        {
            HistoryValue.NeedToSend = false;
        }

        // 遍历所有目标
        for (auto ValRect : PtrDetector_->DetectRectResults_)
        {
            //  是否在约束区域内
            if (!InConstrainedRegion(ValRect))
            {
                std::cout << "Info, Object no in ConstrainedRegion." << std::endl;
                continue;
            }

            // 扶梯功能是否打开
            if (ESCALATOR == ValRect.classNum && false == HmiOpenEscalator_)
            {
                std::cout << "Info, Detected Escalator, but HMI ai Escalator detection function is closed!" << std::endl;
                continue;
            }
            if (ESCALATOR == ValRect.classNum && false == OpenEscalator_)
            {
                std::cout << "Info, Detected Escalator, but config ai Escalator detection function is closed!" << std::endl;
                continue;
            }

            // 交通锥功能是否打开
            if (TRAFFICCONE == ValRect.classNum && false == OpenTrafficcone_)
            {
                continue;
            }

            // 如果不用补帧策略，则不处理得分为-1的
            if (false == TrackFillingFrame_)
            {
                if (-1.0 == ValRect.score)
                {
                    continue;
                }
            }

            DetectObjectInfo ObjectInfo;
            ObjectInfo.DetectBox = ValRect;

            // 对行人进行二次分类，如果不是行人分类得分暂置为-1.0
            if (UsePersonClassifier_ && PERSON == ValRect.classNum)
            {
                ObjectInfo.ClassifyScore = GetBinaryClassifyResult(ValRect);
            }
            else
            {
                ObjectInfo.ClassifyScore = -1.0;
            }
            ObjectInfo.BoxDistance = ComputeDistance(ValRect.ymax);
            DetectObjects.push_back(ObjectInfo);
        }

        // 一次性对所有在区域内的目标进行点云和目标框对齐
        ret = PtrPoseTransition_->GetObjectPointcloud(DetectObjects, PtrSubPubCallback_->pcl_point_cloud_);

        // 遍历所有在约束区域内的目标（DetectObjects内只有行人）
        for (auto ObjInfo : DetectObjects)
        {
            CurrentObjectIsRepate = false;

            // 分类得分小于0.5则不进行处理
            if (UsePersonClassifier_ && PERSON == ObjInfo.DetectBox.classNum && ObjInfo.ClassifyScore < 0.499)
            {
                continue;
            }

            ObjInfo.FrameIndex = FrameIndex_;
            ObjInfo.CameraId = CameraId_;
            ObjInfo.EarliestFrameIndex = FrameIndex_;
            ObjInfo.ClassName = ClassIndexName_[ObjInfo.DetectBox.classNum];
            ObjInfo.NeedToSend = false;

            ObjInfo.ValidPointCloudNum = ObjInfo.RectAlignLaserPointOnImage.size();
            ObjInfo.NearestPointCloudNum = ObjInfo.NearestAlignLaserPointOnImage.size();

            ObjInfo.DetectedNum = 1;

            ret = PtrPoseTransition_->GetObjectPose(ObjInfo.NearestAlignLaserPoint, PtrSubPubCallback_->RT_base_link_to_map_);
            ObjInfo.PoseOnMap = PtrPoseTransition_->object_position_;
            ObjInfo.PoseQueue.push_back(ObjInfo.PoseOnMap);
            ObjInfo.PoseJump = false;

            ObjInfo.MoveState = false;
            ObjInfo.ObjectSpeed = 0.0;
            ObjInfo.ObjectOrientation = 0.0;
            ObjInfo.PoseVaribleX = 0.0;
            ObjInfo.PoseVaribleY = 0.0;

            if (DetectObjectInfoQueue_.empty())
            {
                DetectObjectInfoQueue_.push_back(ObjInfo);
            }
            else
            {
                // 如果 DetectObjectInfoQueue_ 队列不为空则需要将当前帧检测到目标和历史队列进比较
                for (auto &HistoryValue : DetectObjectInfoQueue_)
                {
                    // 如果检测类别不一致，则和下一个历史值进行比较
                    if (ObjInfo.DetectBox.classNum != HistoryValue.DetectBox.classNum)
                    {
                        continue;
                    }

                    // 如果当前检测框和历史检测框iou小于阈值，则和下一个历史进行比较
                    ObjInfo.IouValue = IOU(ObjInfo.DetectBox, HistoryValue.DetectBox);
                    if (ObjInfo.IouValue < 0.25)
                    {
                        continue;
                    }

                    // 若跟踪id或在map上的位置比较近，则认为是重复目标，对于重复目标更新部分信息
                    if (HistoryValue.DetectBox.trackId == ObjInfo.DetectBox.trackId || IsRepateObjectByPose(ObjInfo.PoseOnMap, HistoryValue.PoseOnMap, ObjInfo.DetectBox.classNum))
                    {
                        // 对于重复目标更新部分信息
                        CurrentObjectIsRepate = true;

                        // 如果跟踪的id相等，但位置差距太远，则可能是目标点云选择的异常，则将目标的上一帧位置进行替换
                        if (HistoryValue.PoseJump == false && ObjInfo.NearestPointCloudNum >= 2 && HistoryValue.DetectedNum > 3 &&
                            HistoryValue.DetectBox.trackId == ObjInfo.DetectBox.trackId &&
                            !IsRepateObjectByPose(ObjInfo.PoseOnMap, HistoryValue.PoseOnMap, ObjInfo.DetectBox.classNum))
                        {
                            ObjInfo.PoseJump = true;
                            ObjInfo.PoseOnMap = HistoryValue.PoseOnMap;
                        }

                        HistoryValue.FrameIndex = ObjInfo.FrameIndex;
                        HistoryValue.DetectBox = ObjInfo.DetectBox;
                        HistoryValue.ClassifyScore = ObjInfo.ClassifyScore;
                        HistoryValue.BoxDistance = ObjInfo.BoxDistance;

                        // 目标框内的点云
                        HistoryValue.RectAlignLaserPoint.clear();
                        HistoryValue.RectAlignLaserPoint = ObjInfo.RectAlignLaserPoint;
                        HistoryValue.RectAlignLaserPointOnImage.clear();
                        HistoryValue.RectAlignLaserPointOnImage = ObjInfo.RectAlignLaserPointOnImage;
                        HistoryValue.ValidPointCloudNum = ObjInfo.ValidPointCloudNum;

                        // 代表目标的点云
                        HistoryValue.NearestAlignLaserPoint.clear();
                        HistoryValue.NearestAlignLaserPoint = ObjInfo.NearestAlignLaserPoint;
                        HistoryValue.NearestAlignLaserPointOnImage.clear();
                        HistoryValue.NearestAlignLaserPointOnImage = ObjInfo.NearestAlignLaserPointOnImage;
                        HistoryValue.NearestPointCloudNum = ObjInfo.NearestPointCloudNum;

                        HistoryValue.DetectedNum += 1;

                        HistoryValue.PoseOnMap = ObjInfo.PoseOnMap;
                        HistoryValue.PoseQueue.push_back(ObjInfo.PoseOnMap);
                        HistoryValue.PoseJump = ObjInfo.PoseJump;

                        // 目标的历史PoseQueue大于一定的数量需要擦除
                        while (HistoryValue.PoseQueue.size() > PoseQueueMaxNum_)
                        {
                            HistoryValue.PoseQueue.erase(HistoryValue.PoseQueue.begin());
                        }

                        // 行人才有运动状态
                        if (PERSON == HistoryValue.DetectBox.classNum)
                        {
                            ret = GetObejectSpeedStateOrientation(HistoryValue);
                        }

                        // 扶梯采用分割 mask
                        if (ESCALATOR == HistoryValue.DetectBox.classNum)
                        {
                            if (HaveValidContour_ && !EscalatorContours_.empty())
                            {
                                HistoryValue.MaskPolygon = EscalatorContours_[0];
                            }
                        }

                        HistoryValue.IouValue = ObjInfo.IouValue;
                    }

                    // 满足一定的条件则该目标就需要发送出去 (对于行人需要确保有代表行人的点云，对于扶梯则不需要有点云约束)
                    if (HistoryValue.DetectedNum >= SendNeedFrameNum_ && FrameIndex_ == HistoryValue.FrameIndex)
                    {
                        if (PERSON == HistoryValue.DetectBox.classNum || TRAFFICCONE == HistoryValue.DetectBox.classNum)
                        {
                            if (HistoryValue.NearestPointCloudNum >= 1)
                            {
                                HistoryValue.NeedToSend = true;
                                NeedToSendFlag = true;
                            }
                        }
                        else if (ESCALATOR == HistoryValue.DetectBox.classNum)
                        {
                            // 若是扶梯则需要满足有有效的 Contour 才发送
                            if (HaveValidContour_ && !EscalatorContours_.empty())
                            {
                                HistoryValue.NeedToSend = true;
                                NeedToSendFlag = true;
                            }
                        }
                    }

                    // 如果当前值和历史满足是同一个目标的约束，则跳出与历史比较
                    if (CurrentObjectIsRepate)
                    {
                        break;
                    }
                }

                // 和历史都比较完了还不是重复目标，则push为新目标
                if (!CurrentObjectIsRepate)
                {
                    DetectObjectInfoQueue_.push_back(ObjInfo);
                }
            }
        }

        // 维护目标队列擦除
        ret = VectorEraseLostObject(DetectObjectInfoQueue_);

        // 发布语义
        ret = PtrSubPubCallback_->PubAiObjectsSemantics(DetectObjectInfoQueue_);
        if (NeedToSendFlag)
        {
            std::cout << "Info, Pub AiObjectsSemantics on FrameIndex_" << FrameIndex_ << " ===." << std::endl;
        }

        // 发布多个行人的历史位置（每个行人的轨迹）
        ret = PtrSubPubCallback_->PubObjectPoseArray(DetectObjectInfoQueue_);

        // 调试用的发布检测结果
        if (SaveResultForDebug_)
        {
            ret = PtrSubPubCallback_->PubPointCloud(DetectObjectInfoQueue_);

            ret = DetectClassifyShowoffDebug(false);
        }
    }

    return 1;
}

int ImortantObstacle::CallEscalatorSeg(std::vector<DetectionRect> &DetectRectResults)
{
    // 遍历检测目标是否有"扶梯"，有扶梯需要进行分割（进行分割条件：单个扶手>=2（且高度大于宽度）,  至少有一个扶手在距离约束内, 至少有一个扶梯把手高度大于图像的一定比例）
    int CallSegFlag = 0;
    int EscalatorNum = 0;
    int EscalatorSizeNum = 0;
    for (auto ValRect : DetectRectResults)
    {
        if (ESCALATOR == ValRect.classNum)
        {
            // 至少有一个扶梯把手检测框高度大于图像的1/4（防止过小的物体误检）
            if (ValRect.ymax - ValRect.ymin > int(720 / 4))
            {
                EscalatorSizeNum += 1;
            }

            if (ValRect.ymax - ValRect.ymin > ValRect.xmax - ValRect.xmin)
            {
                EscalatorNum += 1;
                EscalatorRectXCenter_.push_back(int((ValRect.xmin + ValRect.xmax) / 2));
                if (ConstrainedRegionEscalator_.ymin < ValRect.ymax && 0 == FrameIndex_ % SegClallFrequency_)
                {
                    CallSegFlag += 1;
                }
            }
        }
    }

    if (EscalatorNum >= 2 && CallSegFlag >= 1 && EscalatorSizeNum >= 1)
    {
        int ret = PtrSegment_->SegmentWork(PtrSubPubCallback_->rgb_image_);
        if (ret <= 0)
        {
            return 0;
        }
        cv::resize(PtrSegment_->SegmentationMaskOne_, SegMask_, cv::Size(PtrSubPubCallback_->rgb_image_.cols, PtrSubPubCallback_->rgb_image_.rows), 0, 0, cv::INTER_LINEAR);
        ret = MaskPostprocess(SegMask_, EscalatorContours_, EscalatorHierarchy_);
        std::cout << "Info, SegmentWork runs, and EscalatorContours_ size = " << EscalatorContours_.size() << std::endl;
    }

    return 1;
}

int ImortantObstacle::MaskPostprocess(cv::Mat &Mask, std::vector<std::vector<cv::Point>> &Contours, std::vector<cv::Vec4i> &Hierarchy)
{
    cv::findContours(Mask, Contours, Hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE, cv::Point(0, 0));

    std::vector<std::vector<cv::Point>>::iterator IterC;
    std::vector<cv::Vec4i>::iterator IterH;

    for (IterC = Contours.begin(), IterH = Hierarchy.begin(); IterC != Contours.end(), IterH != Hierarchy.end();)
    {
        if (IterC->size() < 5)
        {
            IterC = Contours.erase(IterC);
            IterH = Hierarchy.erase(IterH);
        }
        else
        {
            ++IterC;
            ++IterH;
        }
    }

    for (auto &Val : Contours)
    {
        int PointSize = Val.size();
        if (PointSize > MaxContourPointNum_)
        {
            int ModeValue = int(PointSize / MaxContourPointNum_);
            int Index = 0;
            std::vector<cv::Point>::iterator Iter;
            for (Iter = Val.begin(); Iter != Val.end();)
            {
                Index += 1;
                if (0 != Index % ModeValue)
                {
                    Iter = Val.erase(Iter);
                }
                else
                {
                    ++Iter;
                }
            }
        }
    }

    std::sort(Contours.begin(), Contours.end(), [](std::vector<cv::Point> &P1, std::vector<cv::Point> &P2) -> bool
              { return (P1.size() > P2.size()); });

    for (int i = 0; i < Contours.size(); i++)
    {
        for (auto Val : Contours[i])
        {
            for (auto XCenter : EscalatorRectXCenter_)
            {
                if (abs(Val.x - XCenter) < 10)
                {
                    HaveValidContour_ = true;
                }
            }
            if (HaveValidContour_)
            {
                break;
            }
        }

        if (HaveValidContour_)
        {
            if (i != 0)
            {
                Contours[0] = Contours[i];
            }
            break;
        }
    }

    if (false == HaveValidContour_)
    {
        Contours.clear();
        Hierarchy.clear();
    }

    return 1;
}

int ImortantObstacle::DetectClassifyShowoffDebug(bool SaveKeyframe)
{
    if ((FrameIndex_ % SaveFrequency_ == 0) || SaveKeyframe)
    {
        cv::Mat DebugImage = PtrSubPubCallback_->rgb_image_.clone();
        char text[256];

        bool SaveNewObject = false;
        int Xmin = 0;
        int Ymin = 0;
        int Xmax = 0;
        int Ymax = 0;

        // 约束区域框
        rectangle(DebugImage, cv::Point(ConstrainedRegionRect_.xmin, ConstrainedRegionRect_.ymin), cv::Point(ConstrainedRegionRect_.xmax, ConstrainedRegionRect_.ymax), cv::Scalar(0, 255, 255), 1);
        rectangle(DebugImage, cv::Point(ConstrainedRegionEscalator_.xmin, ConstrainedRegionEscalator_.ymin), cv::Point(ConstrainedRegionEscalator_.xmax, ConstrainedRegionEscalator_.ymax), cv::Scalar(0, 255, 255), 1);

        // 帧号
        if (SaveKeyframe)
        {
            sprintf(text, "FN:%d_KF", FrameIndex_);
        }
        else
        {
            sprintf(text, "FN:%d", FrameIndex_);
        }
        putText(DebugImage, text, cv::Point(20, 15), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0));

        // 检测目标个数/队列目标个数
        sprintf(text, "ON:%d:%d", int(PtrDetector_->DetectRectResults_.size()), int(DetectObjectInfoQueue_.size()));
        putText(DebugImage, text, cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0));

        // 机器人位置
        sprintf(text, "RP:%.2f:%.2f", PtrPoseTransition_->E_lidar_to_map_(0, 3), PtrPoseTransition_->E_lidar_to_map_(1, 3));
        putText(DebugImage, text, cv::Point(20, 45), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // 障碍物底边约束
        sprintf(text, "SB:%.2f:%d", ObstacleWorkDistance_, ObstacleWorkBottom_);
        putText(DebugImage, text, cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // 配置文件扶梯功能Open
        sprintf(text, "EO:%d", OpenEscalator_);
        putText(DebugImage, text, cv::Point(20, 75), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // HMI扶梯功能Open
        sprintf(text, "HE:%d", HmiOpenEscalator_);
        putText(DebugImage, text, cv::Point(20, 90), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // 交通锥功能Open
        sprintf(text, "TO:%d", OpenTrafficcone_);
        putText(DebugImage, text, cv::Point(20, 105), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // 使用行人分类二次过滤
        sprintf(text, "PC:%d", UsePersonClassifier_);
        putText(DebugImage, text, cv::Point(20, 120), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0));

        // 所有的检测结果
        for (auto &Val : PtrDetector_->DetectRectResults_)
        {
            if (false == TrackFillingFrame_)
            {
                if (-1.0 == Val.score)
                {
                    continue;
                }
            }

            sprintf(text, "CI:%d:%d:%.2f", Val.trackId, Val.classNum, Val.score);
            putText(DebugImage, text, cv::Point(Val.xmin, Val.ymax - 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 0), 1);
            if (-1 != Val.score)
            {
                rectangle(DebugImage, cv::Point(Val.xmin + 3, Val.ymin + 3), cv::Point(Val.xmax - 3, Val.ymax - 3), cv::Scalar(0, 0, 0), 1);
            }
            else
            {
                rectangle(DebugImage, cv::Point(Val.xmin + 3, Val.ymin + 3), cv::Point(Val.xmax - 3, Val.ymax - 3), cv::Scalar(0, 0, 0), 1);
            }
        }

        // 所有目标信息
        for (auto &Val : DetectObjectInfoQueue_)
        {
            if (Val.FrameIndex == FrameIndex_)
            {
                SaveNewObject = true;

                Xmin = Val.DetectBox.xmin;
                Ymin = Val.DetectBox.ymin;
                Xmax = Val.DetectBox.xmax;
                Ymax = Val.DetectBox.ymax;

                // 检测框
                if (PERSON == Val.DetectBox.classNum)
                {
                    if (-1 != Val.DetectBox.score)
                    {
                        rectangle(DebugImage, cv::Point(Xmin, Ymin), cv::Point(Xmax, Ymax), cv::Scalar(0, 0, 255), 1);
                    }
                    else
                    {
                        rectangle(DebugImage, cv::Point(Xmin, Ymin), cv::Point(Xmax, Ymax), cv::Scalar(255, 255, 0), 1);
                    }
                }
                else
                {
                    rectangle(DebugImage, cv::Point(Xmin, Ymin), cv::Point(Xmax, Ymax), cv::Scalar(128, 0, 128), 1);
                }

                // 跟踪id:类别:得分
                sprintf(text, "CS:%d:%d:%.2f", Val.DetectBox.trackId, Val.DetectBox.classNum, Val.DetectBox.score);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 最早出现帧号/第几次检测到/当前帧号
                sprintf(text, "EF:%d:%d", Val.EarliestFrameIndex, Val.FrameIndex);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 25), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 第几帧检测到/IOU
                sprintf(text, "DN:%d:%.2f", Val.DetectedNum, Val.IouValue);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 40), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 检测框内有效点云的数量
                sprintf(text, "IV:%d:%d", Val.ValidPointCloudNum, Val.NearestPointCloudNum);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 55), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 目标位置:位置是否有跳变
                sprintf(text, "OP:%.2f:%.2f:%d", Val.PoseOnMap.x(), Val.PoseOnMap.y(), Val.PoseJump);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 70), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 目标运动状态
                sprintf(text, "MS:%d:%.2f:%.2f", Val.MoveState, Val.ObjectSpeed, Val.ObjectOrientation);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 85), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 目标XY方向位置距离最大最小值差的绝对
                sprintf(text, "XY:%.2f:%.2f", Val.PoseVaribleX, Val.PoseVaribleY);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 100), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 目标距离/分类得分
                sprintf(text, "DS:%.2f:%.2f", Val.BoxDistance, Val.ClassifyScore);
                putText(DebugImage, text, cv::Point(Xmin, Ymin + 115), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);

                // 画在目标检测框内的点云
                for (auto &pt : Val.RectAlignLaserPointOnImage)
                {
                    cv::circle(DebugImage, pt, 1, cv::Scalar(255, 0, 0), -1);
                }

                // 代表目标的点云
                for (auto &pt : Val.NearestAlignLaserPointOnImage)
                {
                    cv::circle(DebugImage, pt, 2, cv::Scalar(0, 0, 255), -1);
                }
            }
        }

        if (EscalatorContours_.size() >= 1)
        {
            cv::drawContours(DebugImage, EscalatorContours_, 0, cv::Scalar(255, 128, 0), 1, 8, -1, 0, cv::Point());
        }

        int ret = PtrSubPubCallback_->PubDegbugImage(DebugImage, PtrSubPubCallback_->AiObjectsDebugImagePub_);

        cv::cvtColor(DebugImage, DebugImage, cv::COLOR_RGB2BGR);
        ret = SmallBEVForShowoffDebug(DebugImage);

        if (SaveKeyframe)
        {
            cv::imwrite(SaveMainPath_ + "/camera0" + std::to_string(CameraId_) + "_" + std::to_string(FrameIndex_) + "_kf.jpg", DebugImage);
        }
        else
        {
            cv::imwrite(SaveMainPath_ + "/camera0" + std::to_string(CameraId_) + "_" + std::to_string(FrameIndex_) + ".jpg", DebugImage);
        }
    }

    return 1;
}

int ImortantObstacle::CoordinateTransformation(float InputX, float InputY, int &OutputX, int &OutputY)
{
    int MaxX = 1280;
    int MaxY = 720;
    OutputX = int(InputX * 10.0 + MaxX / 2);
    OutputY = int(InputY * 10.0 + MaxY / 2);

    OutputX = OutputX > MaxX ? MaxX - 1 : OutputX;
    OutputY = OutputY > MaxY ? MaxY - 1 : OutputY;

    OutputX = OutputX < 0 ? 0 : OutputX;
    OutputY = OutputY < 0 ? 0 : OutputY;
    return 1;
}

int ImortantObstacle::SmallBEVForShowoffDebug(cv::Mat &MapImage)
{
    int ret = 0;
    if (RobotPoseQueue_.size() > PoseQueueMaxNum_)
    {
        RobotPoseQueue_.erase(RobotPoseQueue_.begin());
    }
    RobotPoseQueue_.push_back(PtrPoseTransition_->E_lidar_to_map_);

    int PointX = 0;
    int PointY = 0;
    if (RobotPoseQueue_.size() > 5)
    {
        for (auto Val : RobotPoseQueue_)
        {
            if (0 == Val(0, 3) || 0 == Val(1, 3))
            {
                continue;
            }
            ret = CoordinateTransformation(Val(0, 3), Val(1, 3), PointX, PointY);
            cv::circle(MapImage, cv::Point(PointX, PointY), 5, cv::Scalar(255, 0, 0), cv::FILLED);
        }

        bool WriteId = true;
        char text[256];

        for (auto &Val : DetectObjectInfoQueue_)
        {
            WriteId = true;
            if (Val.FrameIndex == FrameIndex_ && Val.PoseQueue.size() > 5 && NeedTOGetMoveStateClass_ == Val.DetectBox.classNum)
            {
                cv::Scalar Color = cv::Scalar(ColorList_[Val.DetectBox.trackId % 10][0], ColorList_[Val.DetectBox.trackId % 10][1], ColorList_[Val.DetectBox.trackId % 10][2]);
                for (auto V : Val.PoseQueue)
                {
                    if (0 == V.x() || 0 == V.y())
                    {
                        continue;
                    }

                    ret = CoordinateTransformation(V.x(), V.y(), PointX, PointY);
                    if (WriteId)
                    {
                        sprintf(text, "Id:%d", Val.DetectBox.trackId);
                        putText(MapImage, text, cv::Point(PointX, PointY), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);
                        WriteId = false;
                    }

                    cv::circle(MapImage, cv::Point(PointX, PointY), 3, Color, cv::FILLED);
                }
            }
        }
    }

    return 1;
}

// 获取 Hmi 上 AI 识别某个障碍识别状态
int ImortantObstacle::GetHmiOpenAiDetectStatus()
{
    bool HmiOpenEscalatorTemp = false;
    NodeHandle_.getParam("/obstacle_detection/obstacle_detection/open_escalator", HmiOpenEscalatorTemp);
    if (1 == FrameIndex_)
    {
        ROS_INFO_STREAM("Info, Start HMI Escalator detection function status is " << HmiOpenEscalatorTemp << ".");
    }
    if (HmiOpenEscalatorTemp != HmiOpenEscalator_)
    {
        if (true == HmiOpenEscalatorTemp)
        {
            HmiOpenEscalator_ = true;
            ROS_INFO_STREAM("Info, HMI open ai Escalator detection function!");
        }
        else
        {
            HmiOpenEscalator_ = false;
            ROS_INFO_STREAM("Info, HMI closed ai Escalator detection function!");
        }
    }
    return 1;
}