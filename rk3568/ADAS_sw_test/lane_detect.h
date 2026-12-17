#ifndef LANE_DETECT_H
#define LANE_DETECT_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <cstdint>
#include "rknn_api.h"

enum LaneType {
    LANE_TYPE_UNKNOWN = 0,
    LANE_TYPE_SOLID = 1,
    LANE_TYPE_DASHED = 2
};

struct LaneDetectResult {
    std::vector<cv::Point> lanes[4];
    std::vector<cv::Point> lanes_fit[2];
    int lane_type[2];
};

class LaneDetector {
public:
    LaneDetector();
    ~LaneDetector();

    bool init(const char* model_path);
    void release();
    bool detect(const cv::Mat& src_bgr, LaneDetectResult& out);

private:
    void process_row_branch(const int8_t* loc, const int8_t* exist,
                            int32_t loc_zp, float loc_scale,
                            int32_t exist_zp, float exist_scale,
                            std::vector<cv::Point>* lanes, int iw, int ih);
    void process_col_branch(const int8_t* loc, const int8_t* exist,
                            int32_t loc_zp, float loc_scale,
                            int32_t exist_zp, float exist_scale,
                            std::vector<cv::Point>* lanes, int iw, int ih);
    void analyze_dash(const cv::Mat& src_bgr, const std::vector<cv::Point>& pts, int lane_idx);
    void vote_type(int lane_idx, int raw);

    rknn_context ctx_;
    bool ready_;
    int n_out_;
    rknn_tensor_attr out_attrs_[8];
    int idx_loc_row_, idx_loc_col_, idx_exist_row_, idx_exist_col_;

    float row_anchor_[72];
    float col_anchor_[81];

    int vote_buf_[2][7];
    int vote_pos_[2];
    int cur_type_[2];

    static const int IMG_H = 320;
    static const int IMG_W = 1600;
    static const float CROP;
    static const int N_GRID_ROW = 200;
    static const int N_ROW = 72;
    static const int N_GRID_COL = 100;
    static const int N_COL = 81;

    static const float EXIST_THRESH;
    static const float GATE_FRAC;
    static const float NEAR_ANCHOR;
    static const int SNAP_BAND;
    static const int SMOOTH_WIN;
    static const int HYST;

    // 梯形中前段采样范围(row_anchor 归一化 0~1)
    static const float ROW_LOW;
    static const float ROW_HIGH;
    // 线强度: 该点最亮列灰度 - 带内路面灰度, 大于此值算"有线"
    static const int BRIGHT_DELTA;
    // 亮点占空比低于此值判虚线(实线干扰点压不到这个比例)
    static const float DASH_BRIGHT_FRAC;
    // 缺少最少采样点数判定
    static const int MIN_SAMPLES;
};

#endif
