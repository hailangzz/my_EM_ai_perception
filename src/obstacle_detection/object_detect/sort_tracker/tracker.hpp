#ifndef TRACKER_H
#define TRACKER_H

#include "Hungarian.h"
#include "Kalman.h"
#include "common_struct.hpp"
#include <opencv2/opencv.hpp>
#include <set>
#include <string>

enum class TrackState
{
    New = 0,
    Tracked = 1,
    Lost = 2,
    Removed = 3
};

typedef struct
{
    int top;
    int left;
    int right;
    int bottom;
    float score;
    unsigned int trackId;
} trackResult;

class STrack;
class BaseTrack
{
public:
    static int _count; // 计数器

    int track_id = 0;
    bool is_activated = false;
    TrackState state = TrackState::New;

    float score = 0;                          // 得分
    int start_frame = 0;                      // 开始帧
    int frame_id = 0;                         // 帧号
    int classNum = 0;                         // 类别
    unsigned long long time_since_update = 0; // 上次更新时间

    /* 接口部分 子类必须实现 */
public:
    virtual void activate(int frame_id) = 0;
    virtual void predict() = 0;
    virtual void update(STrack new_track, int frame_id, int classNum) = 0;

    /* 静态函数 */
public:
    static int next_id();

public:
    int end_frame();
    void mark_lost();
    void mark_removed();
};

class STrack : public BaseTrack
{
private:
    cv::Mat _tlwh;
    Kalman kalman_filter;
    // Kalman *kalman_filter;
    cv::Mat mean;       // 均值
    cv::Mat covarianve; // 协方差
    int tracklet_len = 0;

public:
    int track_id;

public:
    void re_activate(); // 暂未用到

public:
    STrack(cv::Mat tlwh, float score = 1, int classNum = 0);
    ~STrack();
    virtual void predict() override;
    virtual void activate(int frame_id) override;
    virtual void update(STrack new_track, int frame_id, int classNum) override;

    cv::Mat tlwh();
    cv::Mat tlbr();

    static cv::Mat tlwh_to_xyah(cv::Mat tlwh);
    static cv::Mat tlwh_to_tlbr(cv::Mat tlwh);
    static cv::Mat tlbr_to_tlwh(cv::Mat tlbr);

    cv::Mat to_xyah();
};

typedef std::map<std::string, std::vector<YJHRect>> DetectMap;

class IOUTracker
{
private:
    float iou_threshold = 0.1;
    std::map<std::string, std::vector<STrack>> track_dict;
    HungarianAlgorithm HungAlgo;

public:
    int MAX_WIDTH = 640;
    int MAX_HEIGHT = 400;

public:
    IOUTracker();
    ~IOUTracker();

    int getMaxWidthHeight(int ImageWidth, int ImageHeigth);

    void update(DetectMap boxes_dict, int frame_id);
    DetectMap predict(int frame_id);

    // 四个位置的偏移量。
    int rectExcursion(const YJHRect &v1, const YJHRect &v2);
    float rectAreaRatio(const YJHRect &v1, const YJHRect &v2);
    float calcRectIOU(const YJHRect &v1, const YJHRect &v2);
    cv::Mat rect_to_cv_mat(YJHRect rect);
    YJHRect cv_mat_to_rect(cv::Mat tlbr);
};

#endif