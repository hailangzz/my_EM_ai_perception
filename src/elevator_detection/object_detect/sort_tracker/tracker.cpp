#include "tracker.hpp"
using namespace std;
using namespace cv;
/* base track */

int BaseTrack::_count = 0;

int BaseTrack::next_id()
{
    return ++_count;
}

int BaseTrack::end_frame()
{
    return frame_id;
}

void BaseTrack::mark_lost()
{
    this->state = TrackState::Lost;
}

void BaseTrack::mark_removed()
{
    this->state = TrackState::Removed;
}

/* STrack */
STrack::STrack(Mat tlwh, float score, int classNum)
{
    this->_tlwh = tlwh;
    this->score = score;
    this->classNum = classNum;
    covarianve = Mat::zeros(8, 8, CV_64F);
    mean = Mat::zeros(1, 8, CV_64F);
}

STrack::~STrack()
{
}

void STrack::predict()
{
    Mat mean_state = mean;
    if (state != TrackState::Tracked)
    {
        mean_state.at<double>(0, 7) = 0;
    }

    kalman_filter.predict(mean, covarianve);
}

void STrack::activate(int frame_id)
{
    this->track_id = next_id();
    kalman_filter.initiate(tlwh_to_xyah(_tlwh), mean, covarianve);
    tracklet_len = 0;
    state = TrackState::Tracked;
    this->frame_id = frame_id;
    this->start_frame = frame_id;
}

void STrack::update(STrack new_track, int frame_id, int classNum)
{
    this->frame_id = frame_id;
    this->tracklet_len++;
    Mat new_tlwh = new_track.tlwh();
    kalman_filter.update(mean, covarianve, tlwh_to_xyah(new_tlwh));
    this->state = TrackState::Tracked;
    this->is_activated = true;
    this->score = new_track.score;
    this->classNum = classNum;
}

Mat STrack::tlwh()
{
    if (countNonZero(mean) < 1)
    {
        return _tlwh;
    }

    Mat res = Mat::zeros(1, 4, CV_64F);
    for (int i = 0; i < 4; i++)
    {
        res.at<double>(0, i) = mean.at<double>(0, i);
    }

// 使用了中心点、宽、高
#if 0
    res.at<double>(0, 0) -= res.at<double>(0, 2) / 2;
    res.at<double>(0, 1) -= res.at<double>(0, 3) / 2;
#endif

// 使用了中心点、宽高比、高度
#if 0
    res.at<double>(0, 2) *= res.at<double>(0, 3);
    res.at<double>(0, 0) -= res.at<double>(0, 2) / 2;
    res.at<double>(0, 1) -= res.at<double>(0, 3) / 2;
#endif

// 使用了中心点、宽度、宽高比
#if 0
    res.at<double>(0, 3) = res.at<double>(0, 2) / res.at<double>(0, 3);

    res.at<double>(0, 0) -= res.at<double>(0, 2) / 2;
    res.at<double>(0, 1) -= res.at<double>(0, 3) / 2;
#endif

// 使用了中心点、面积、宽高比
#if 0
	double s0 = res.at<double>(0, 0);
	double s1 = res.at<double>(0, 1);
	double s2 = res.at<double>(0, 2);
	double s3 = res.at<double>(0, 3);

    double w = sqrt(s2 * s3);
    double h = s2 / w;

    res.at<double>(0, 0) = s0 - w / 2;
    res.at<double>(0, 1) = s1 - h / 2;
    res.at<double>(0, 2) = w;
    res.at<double>(0, 3) = h;
#endif

// 使用底边中心点、宽高
#if 1
    res.at<double>(0, 0) -= res.at<double>(0, 2) / 2;
    res.at<double>(0, 1) -= res.at<double>(0, 3);
#endif

    return res;
}

Mat STrack::tlbr()
{
    Mat res = tlwh();
    res.at<double>(0, 2) += res.at<double>(0, 0);
    res.at<double>(0, 3) += res.at<double>(0, 1);
    return res;
}

Mat STrack::tlwh_to_xyah(Mat tlwh)
{
    Mat res = tlwh;

// 使用了中心点、宽、高
#if 0
    res.at<double>(0, 0) += (res.at<double>(0, 2) / 2);
    res.at<double>(0, 1) += (res.at<double>(0, 3) / 2);
#endif

// 使用了中心点、宽高比、高度
#if 0
    res.at<double>(0, 0) += (res.at<double>(0, 2) / 2);
    res.at<double>(0, 1) += (res.at<double>(0, 3) / 2);
    res.at<double>(0, 2) /= res.at<double>(0, 3);
#endif

// 使用了中心点、宽度、宽高比
#if 0
    res.at<double>(0, 0) += (res.at<double>(0, 2) / 2);
    res.at<double>(0, 1) += (res.at<double>(0, 3) / 2);
    res.at<double>(0, 3) = res.at<double>(0, 2) / res.at<double>(0, 3);
#endif

// 使用了中心点、面积、宽高比
#if 0
	double w = res.at<double>(0, 2);
	double h = res.at<double>(0, 3);
	
    res.at<double>(0, 0) += (res.at<double>(0, 2) / 2);
    res.at<double>(0, 1) += (res.at<double>(0, 3) / 2);
    res.at<double>(0, 2) = w * h;
	res.at<double>(0, 3) /= res.at<double>(0, 3);
#endif

// 使用底边中心点、宽高
#if 1
    res.at<double>(0, 0) += (res.at<double>(0, 2) / 2);
    res.at<double>(0, 1) += res.at<double>(0, 3);

#endif

    return res;
}

Mat STrack::tlwh_to_tlbr(Mat tlwh)
{
    Mat res = tlwh;
    res.at<double>(0, 2) += res.at<double>(0, 0);
    res.at<double>(0, 3) += res.at<double>(0, 1);
    return res;
}

Mat STrack::tlbr_to_tlwh(Mat tlbr)
{
    Mat res = tlbr;
    res.at<double>(0, 2) -= res.at<double>(0, 0);
    res.at<double>(0, 3) -= res.at<double>(0, 1);
    return res;
}

Mat STrack::to_xyah()
{
    return tlwh_to_xyah(tlwh());
}

/* iou tracker */
IOUTracker::IOUTracker()
{
}

IOUTracker::~IOUTracker()
{
}

int IOUTracker::getMaxWidthHeight(int ImageWidth, int ImageHeigth)
{
    if (ImageWidth <= 0 || ImageHeigth <= 0)
    {
        std::cout << "Error, IOUTracker getMaxWidthHeight is error!" << std::endl;
        return 0;
    }

    MAX_WIDTH = ImageWidth;
    MAX_HEIGHT = ImageHeigth;
    return 1;
}

void IOUTracker::update(DetectMap boxes_dict, int frame_id)
{
    // 最外层的检测结果[car, carResult], [person, personResult]。
    for (auto box : boxes_dict)
    {
        auto key = box.first;
        auto value = box.second;

        if (track_dict.find(key) == track_dict.end())
        {
            track_dict[key] = {};
        }
        std::vector<YJHRect> track_bboxs; // tlbr

        // 当前的追踪结果。
        for (auto track : track_dict[key])
        {
            track.predict();
            Mat ret = track.tlwh();
            ret.at<double>(0, 2) += ret.at<double>(0, 0);
            ret.at<double>(0, 3) += ret.at<double>(0, 1);
            track_bboxs.push_back(cv_mat_to_rect(ret));
        }

        int track_size = track_bboxs.size();

        // 匈牙利匹配变量
        std::vector<int> assignment;
        std::vector<std::vector<double>> costMatrix;
        std::vector<double> costRow;

        // 遍历所有检测结果。
        for (int i = 0; i < value.size(); i++)
        {
            costRow.clear();

            // match逻辑。
            for (int j = 0; j < track_size; j++) // 遍历追踪结果
            {
                float iou = calcRectIOU(value[i], track_bboxs[j]);

                if (iou > iou_threshold)
                {
                    costRow.push_back(-iou);
                }
                else
                {
                    costRow.push_back(0.0);
                }
            }

            if (!costRow.empty())
            {
                costMatrix.push_back(costRow);
            }
        }

        if (!costMatrix.empty())
        {
            double cost = HungAlgo.Solve(costMatrix, assignment);
        }

        // 遍历assignment, assignmen中存储的是检测目标匹配上的track
        if (!costMatrix.empty())
        {
            for (int ass = 0; ass < costMatrix.size(); ass++)
            {
                int indexMatch = assignment[ass];
                float iou = calcRectIOU(value[ass], track_bboxs[indexMatch]);
                if (indexMatch != -1 && iou > 0.1)
                {
                    track_dict[key][indexMatch].update(STrack(STrack::tlbr_to_tlwh(rect_to_cv_mat(value[ass])), value[ass].score), frame_id, value[ass].classNum);
                }
                else
                {
                    STrack newTracker(STrack::tlbr_to_tlwh(rect_to_cv_mat(value[ass])), value[ass].score, value[ass].classNum);
                    newTracker.activate(frame_id);
                    track_dict[key].push_back(newTracker);
                }
            }
        }
        else
        {
            for (int d = 0; d < value.size(); d++)
            {
                STrack newTracker(STrack::tlbr_to_tlwh(rect_to_cv_mat(value[d])), value[d].score, value[d].classNum);
                newTracker.activate(frame_id);
                track_dict[key].push_back(newTracker);
            }
        }
    }

    if (!track_dict.empty())
    {
        for (auto box : track_dict)
        {
            auto key = box.first;
            if (track_dict.count(key))
            {
                for (auto &track : track_dict[key])
                {
                    if (track.frame_id != frame_id)
                    {
                        track.mark_lost();
                        if (frame_id - track.frame_id > 3)
                        {
                            track.mark_removed();
                        }
                    }
                }
            }
        }
    }
}

DetectMap IOUTracker::predict(int frame_id)
{
    DetectMap out_dict;
    for (auto tracker : track_dict)
    {
        std::string key = tracker.first;
        std::vector<STrack> remain_tracks;

        for (auto track : tracker.second)
        {
            if (track.state == TrackState::Tracked)
            {
                YJHRect rect = cv_mat_to_rect(track.tlwh_to_tlbr(track.tlwh()));
                rect.score = track.score;
                rect.trackId = track.track_id;
                rect.classNum = track.classNum;
                out_dict[key].push_back(rect);
            }

            // 去除track removed.
            if (track.state != TrackState::Removed)
            {
                remain_tracks.push_back(track);
            }

            // 将 Lost 的目标进行补帧
            if (track.state == TrackState::Lost)
            {
                if (frame_id - track.frame_id <= 2)
                {
                    YJHRect rect = cv_mat_to_rect(track.tlwh_to_tlbr(track.tlwh()));
                    rect.score = -1;
                    rect.trackId = track.track_id;
                    rect.classNum = track.classNum;
                    out_dict[key].push_back(rect);
                }
            }
        }
        track_dict[key].swap(remain_tracks);
    }
    return out_dict;
}

// 四个位置的偏移量。
int IOUTracker::rectExcursion(const YJHRect &v1, const YJHRect &v2)
{
    return (v1.top - v2.top) + (v1.bottom - v2.bottom) + (v1.left - v2.left) + (v1.right - v2.right);
}

float IOUTracker::rectAreaRatio(const YJHRect &v1, const YJHRect &v2)
{
    float Area1 = (v1.right - v1.left) * (v1.bottom - v1.top);
    float Area2 = (v2.right - v2.left) * (v2.bottom - v2.top);
    return (Area1 < Area2) ? (Area1 / Area2) : (Area2 / Area1);
}

float IOUTracker::calcRectIOU(const YJHRect &v1, const YJHRect &v2)
{
    int maxX = (v1.left > v2.left) ? v1.left : v2.left;
    int maxY = (v1.top > v2.top) ? v1.top : v2.top;
    int minX = (v1.right > v2.right) ? v2.right : v1.right;
    int minY = (v1.bottom > v2.bottom) ? v2.bottom : v1.bottom;
    // maxX1 and maxY1 reuse
    maxX = ((minX - maxX) > 0) ? (minX - maxX) : 0;
    maxY = ((minY - maxY) > 0) ? (minY - maxY) : 0;
    // IOU reuse for the area of two bbox
    float IOU = maxX * maxY;
    float area1 = (v1.right - v1.left) * (v1.bottom - v1.top);
    float area2 = (v2.right - v2.left) * (v2.bottom - v2.top);

    if (1)
    {
        IOU = IOU / (area1 + area2 - IOU);
    }
    else
    {
        float minarea = min(area1, area2);
        IOU = IOU / minarea;
    }

    return IOU;
}

Mat IOUTracker::rect_to_cv_mat(YJHRect rect)
{
    Mat_<double> tlbr = (Mat_<double>(1, 4) << rect.top, rect.left, rect.bottom, rect.right);
    return tlbr;
}

YJHRect IOUTracker::cv_mat_to_rect(Mat tlbr)
{
    YJHRect rect;
    rect.top = max(0, static_cast<int>(tlbr.at<double>(0, 0)));
    rect.left = max(0, static_cast<int>(tlbr.at<double>(0, 1)));
    rect.bottom = min(MAX_HEIGHT - 1, static_cast<int>(tlbr.at<double>(0, 2)));
    rect.right = min(MAX_WIDTH - 1, static_cast<int>(tlbr.at<double>(0, 3)));
    return rect;
}
