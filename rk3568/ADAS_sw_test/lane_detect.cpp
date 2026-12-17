#include "lane_detect.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <algorithm>

const float LaneDetector::CROP = 0.6f;
const float LaneDetector::EXIST_THRESH = 0.40f;
const float LaneDetector::GATE_FRAC = 0.5f;
const float LaneDetector::NEAR_ANCHOR = 0.55f;
const int LaneDetector::SNAP_BAND = 25;
const int LaneDetector::SMOOTH_WIN = 5;
const int LaneDetector::HYST = 2;
const float LaneDetector::ROW_LOW = 0.45f;
const float LaneDetector::ROW_HIGH = 0.84f;
const int LaneDetector::BRIGHT_DELTA = 8;
const float LaneDetector::DASH_BRIGHT_FRAC = 0.80f;
const int LaneDetector::MIN_SAMPLES = 10;

LaneDetector::LaneDetector() : ctx_(0), ready_(false), n_out_(0),
    idx_loc_row_(-1), idx_loc_col_(-1), idx_exist_row_(-1), idx_exist_col_(-1)
{
    for (int i = 0; i < N_ROW; i++)
    {
        row_anchor_[i] = 0.42f + i * (1.0f - 0.42f) / (N_ROW - 1);
    }
    for (int i = 0; i < N_COL; i++)
    {
        col_anchor_[i] = i / (float)(N_COL - 1);
    }
    for (int i = 0; i < 2; i++)
    {
        vote_pos_[i] = 0;
        cur_type_[i] = LANE_TYPE_UNKNOWN;
        for (int j = 0; j < 7; j++) vote_buf_[i][j] = LANE_TYPE_UNKNOWN;
    }
}

LaneDetector::~LaneDetector()
{
    release();
}

void LaneDetector::release()
{
    if (ctx_ != 0)
    {
        rknn_destroy(ctx_);
        ctx_ = 0;
    }
    ready_ = false;
}

bool LaneDetector::init(const char* model_path)
{
    printf("  load %s\n", model_path);
    FILE* fp = fopen(model_path, "rb");
    if (!fp) { printf("  FAIL fopen\n"); return false; }
    fseek(fp, 0, SEEK_END);
    int sz = (int)ftell(fp);
    fseek(fp, 0, SEEK_SET);
    void* buf = malloc(sz);
    fread(buf, 1, sz, fp);
    fclose(fp);
    int r = rknn_init(&ctx_, buf, sz, 0, NULL);
    free(buf);
    if (r < 0) { printf("  FAIL rknn_init %d\n", r); return false; }

    rknn_input_output_num io_num;
    r = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (r != RKNN_SUCC || io_num.n_output < 4) { printf("  FAIL query num\n"); return false; }
    n_out_ = io_num.n_output;

    for (int i = 0; i < n_out_ && i < 8; i++)
    {
        memset(&out_attrs_[i], 0, sizeof(rknn_tensor_attr));
        out_attrs_[i].index = i;
        r = rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &out_attrs_[i], sizeof(rknn_tensor_attr));
        if (r != RKNN_SUCC) { printf("  FAIL query out attr\n"); return false; }
        printf("  out[%d] dims=[%d,%d,%d,%d] zp=%d scale=%f\n",
               i, out_attrs_[i].dims[0], out_attrs_[i].dims[1],
               out_attrs_[i].dims[2], out_attrs_[i].dims[3],
               out_attrs_[i].zp, out_attrs_[i].scale);
    }

    for (int i = 0; i < n_out_; i++)
    {
        int d1 = out_attrs_[i].dims[1];
        int d2 = out_attrs_[i].dims[2];
        if (d1 == N_GRID_ROW && d2 == N_ROW) idx_loc_row_ = i;
        else if (d1 == N_GRID_COL && d2 == N_COL) idx_loc_col_ = i;
        else if (d1 == 2 && d2 == N_ROW) idx_exist_row_ = i;
        else if (d1 == 2 && d2 == N_COL) idx_exist_col_ = i;
    }
    if (idx_loc_row_ < 0 || idx_loc_col_ < 0 || idx_exist_row_ < 0 || idx_exist_col_ < 0)
    {
        printf("  FAIL identify outputs\n");
        return false;
    }
    printf("  OK\n");
    ready_ = true;
    return true;
}

static inline float deqnt_i8(int8_t v, int32_t zp, float scale)
{
    return ((float)v - (float)zp) * scale;
}

static inline float sigmoid(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

// row 分支(车道 1,2 = 自车左右线): 只取梯形中前段 ROW_LOW..ROW_HIGH
void LaneDetector::process_row_branch(const int8_t* loc, const int8_t* exist,
                                      int32_t loc_zp, float loc_scale,
                                      int32_t exist_zp, float exist_scale,
                                      std::vector<cv::Point>* lanes, int iw, int ih)
{
    for (int l = 1; l <= 2; l++)
    {
        int valid_sum = 0;
        for (int k = 0; k < N_ROW; k++)
        {
            int off = k * 4 + l;
            float f0 = deqnt_i8(exist[off], exist_zp, exist_scale);
            float f1 = deqnt_i8(exist[N_ROW * 4 + off], exist_zp, exist_scale);
            float prob = sigmoid(f1 - f0);
            if (prob > EXIST_THRESH && row_anchor_[k] >= ROW_LOW && row_anchor_[k] <= ROW_HIGH)
                valid_sum++;
        }
        if (valid_sum < MIN_SAMPLES) continue;

        for (int k = 0; k < N_ROW; k++)
        {
            int off = k * 4 + l;
            float f0 = deqnt_i8(exist[off], exist_zp, exist_scale);
            float f1 = deqnt_i8(exist[N_ROW * 4 + off], exist_zp, exist_scale);
            float prob = sigmoid(f1 - f0);
            if (!(prob > EXIST_THRESH && row_anchor_[k] >= ROW_LOW && row_anchor_[k] <= ROW_HIGH))
                continue;

            int8_t best_v = loc[off];
            int best_g = 0;
            for (int g = 1; g < N_GRID_ROW; g++)
            {
                int8_t v = loc[g * N_ROW * 4 + off];
                if (v > best_v) { best_v = v; best_g = g; }
            }

            int lo = std::max(0, best_g - 1);
            int hi = std::min(N_GRID_ROW - 1, best_g) + 1;
            float vals[3];
            float mx = -1e9f, sum = 0;
            int n = 0;
            for (int g = lo; g <= hi; g++, n++)
            {
                float v = deqnt_i8(loc[g * N_ROW * 4 + off], loc_zp, loc_scale);
                vals[n] = v;
                if (v > mx) mx = v;
            }
            float acc = 0;
            for (int t = 0; t < n; t++)
            {
                vals[t] = expf(vals[t] - mx);
                sum += vals[t];
            }
            for (int t = 0; t < n; t++)
            {
                acc += (vals[t] / sum) * (lo + t);
            }

            float x = (acc + 0.5f) / (float)(N_GRID_ROW - 1);
            float y = row_anchor_[k];
            lanes[l].push_back(cv::Point((int)(x * iw), (int)(y * ih)));
        }
    }
}

// col 分支(车道 0,3 = 外侧线, 仅作显示, 不判虚实)
void LaneDetector::process_col_branch(const int8_t* loc, const int8_t* exist,
                                      int32_t loc_zp, float loc_scale,
                                      int32_t exist_zp, float exist_scale,
                                      std::vector<cv::Point>* lanes, int iw, int ih)
{
    for (int l = 0; l <= 3; l += 3)
    {
        int valid_sum = 0;
        for (int k = 0; k < N_COL; k++)
        {
            int off = k * 4 + l;
            float f0 = deqnt_i8(exist[off], exist_zp, exist_scale);
            float f1 = deqnt_i8(exist[N_COL * 4 + off], exist_zp, exist_scale);
            if (sigmoid(f1 - f0) > EXIST_THRESH) valid_sum++;
        }
        if (valid_sum < MIN_SAMPLES) continue;

        for (int k = 0; k < N_COL; k++)
        {
            int off = k * 4 + l;
            float f0 = deqnt_i8(exist[off], exist_zp, exist_scale);
            float f1 = deqnt_i8(exist[N_COL * 4 + off], exist_zp, exist_scale);
            if (!(sigmoid(f1 - f0) > EXIST_THRESH)) continue;

            int8_t best_v = loc[off];
            int best_g = 0;
            for (int g = 1; g < N_GRID_COL; g++)
            {
                int8_t v = loc[g * N_COL * 4 + off];
                if (v > best_v) { best_v = v; best_g = g; }
            }

            int lo = std::max(0, best_g - 1);
            int hi = std::min(N_GRID_COL - 1, best_g) + 1;
            float vals[3];
            float mx = -1e9f, sum = 0;
            int n = 0;
            for (int g = lo; g <= hi; g++, n++)
            {
                float v = deqnt_i8(loc[g * N_COL * 4 + off], loc_zp, loc_scale);
                vals[n] = v;
                if (v > mx) mx = v;
            }
            float acc = 0;
            for (int t = 0; t < n; t++)
            {
                vals[t] = expf(vals[t] - mx);
                sum += vals[t];
            }
            for (int t = 0; t < n; t++)
            {
                acc += (vals[t] / sum) * (lo + t);
            }

            float y = (acc + 0.5f) / (float)(N_GRID_COL - 1);
            float x = col_anchor_[k];
            lanes[l].push_back(cv::Point((int)(x * iw), (int)(y * ih)));
        }
    }
}

static bool fit_quad(const std::vector<cv::Point>& pts, double c[3], double& ymin, double& ymax)
{
    size_t n = pts.size();
    if (n < 8) return false;
    ymin = 1e9;
    ymax = -1e9;
    for (size_t i = 0; i < n; i++)
    {
        ymin = std::min(ymin, (double)pts[i].y);
        ymax = std::max(ymax, (double)pts[i].y);
    }

    std::vector<cv::Point> sel = pts;
    double yy[256];
    double xx[256];
    double resbuf[256];

    for (int iter = 0; iter < 2; iter++)
    {
        size_t m = sel.size();
        if (m > 256) m = 256;
        double s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, sx0 = 0, sx1 = 0, sx2 = 0;
        for (size_t i = 0; i < m; i++)
        {
            double y = sel[i].y - ymin;
            double x = sel[i].x;
            yy[i] = y;
            xx[i] = x;
            s0 += 1;
            s1 += y;
            s2 += y * y;
            s3 += y * y * y;
            s4 += y * y * y * y;
            sx0 += x;
            sx1 += x * y;
            sx2 += x * y * y;
        }
        double A[3][3] = { {s0, s1, s2}, {s1, s2, s3}, {s2, s3, s4} };
        double b[3] = { sx0, sx1, sx2 };
        for (int col = 0; col < 3; col++)
        {
            int piv = col;
            for (int r = col + 1; r < 3; r++)
            {
                if (fabs(A[r][col]) > fabs(A[piv][col])) piv = r;
            }
            if (piv != col)
            {
                std::swap(A[piv][0], A[col][0]);
                std::swap(A[piv][1], A[col][1]);
                std::swap(A[piv][2], A[col][2]);
                std::swap(b[piv], b[col]);
            }
            double d = A[col][col];
            if (fabs(d) < 1e-12) return false;
            for (int r = col + 1; r < 3; r++)
            {
                double f = A[r][col] / d;
                for (int cc = col; cc < 3; cc++) A[r][cc] -= f * A[col][cc];
                b[r] -= f * b[col];
            }
        }
        double x[3];
        for (int r = 2; r >= 0; r--)
        {
            double acc = b[r];
            for (int cc = r + 1; cc < 3; cc++) acc -= A[r][cc] * x[cc];
            x[r] = acc / A[r][r];
        }
        c[0] = x[0];
        c[1] = x[1];
        c[2] = x[2];

        if (iter == 0)
        {
            double mean = 0, var = 0;
            for (size_t i = 0; i < m; i++)
            {
                double r = fabs(xx[i] - (c[0] + c[1] * yy[i] + c[2] * yy[i] * yy[i]));
                resbuf[i] = r;
                mean += r;
            }
            mean /= m;
            for (size_t i = 0; i < m; i++) var += (resbuf[i] - mean) * (resbuf[i] - mean);
            var = sqrt(var / m);
            double th = mean + 2.5 * var;
            std::vector<cv::Point> sel2;
            for (size_t i = 0; i < m; i++)
            {
                if (resbuf[i] < th) sel2.push_back(sel[i]);
            }
            if (sel2.size() >= 8) sel = sel2;
        }
    }
    return true;
}

void LaneDetector::vote_type(int lane_idx, int raw)
{
    vote_buf_[lane_idx][vote_pos_[lane_idx]] = raw;
    vote_pos_[lane_idx] = (vote_pos_[lane_idx] + 1) % SMOOTH_WIN;

    int cnt[3] = {0, 0, 0};
    for (int i = 0; i < SMOOTH_WIN; i++) cnt[vote_buf_[lane_idx][i]]++;
    int maj = LANE_TYPE_UNKNOWN;
    for (int t = LANE_TYPE_SOLID; t <= LANE_TYPE_DASHED; t++)
    {
        if (cnt[t] > cnt[maj]) maj = t;
    }
    int consec = 0;
    for (int i = 0; i < HYST; i++)
    {
        int idx = (vote_pos_[lane_idx] - 1 - i + 2 * SMOOTH_WIN) % SMOOTH_WIN;
        if (vote_buf_[lane_idx][idx] == maj) consec++;
        else break;
    }
    if (consec >= HYST) cur_type_[lane_idx] = maj;
}

void LaneDetector::analyze_dash(const cv::Mat& src_bgr, const std::vector<cv::Point>& pts, int lane_idx)
{
    size_t n = pts.size();
    if (n < MIN_SAMPLES)
    {
        vote_type(lane_idx, LANE_TYPE_UNKNOWN);
        return;
    }

    const int H = src_bgr.rows;
    const int W = src_bgr.cols;
    int band_cols = 2 * SNAP_BAND + 1;
    int cs[64];
    int bright_cnt = 0;

    for (size_t i = 0; i < n; i++)
    {
        int xi = pts[i].x;
        int yi = pts[i].y;
        if (yi < 0 || yi >= H) continue;

        int y0c = std::max(0, yi - 2), y1c = std::min(H - 1, yi + 2);
        int m = 0;
        for (int dx = -SNAP_BAND; dx <= SNAP_BAND; dx++)
        {
            int x = xi + dx;
            if (x < 0 || x >= W) continue;
            int col_sum = 0;
            for (int yy = y0c; yy <= y1c; yy++)
            {
                const uchar* bp = src_bgr.ptr<uchar>(yy);
                int B = bp[x * 3], G = bp[x * 3 + 1], R = bp[x * 3 + 2];
                col_sum += (R * 77 + G * 150 + B * 29) >> 8;   // 灰度
            }
            cs[m++] = col_sum;
        }
        if (m < 3) continue;

        int max_cs = cs[0];
        int cs_sort[64];
        for (int t = 0; t < m; t++) { cs_sort[t] = cs[t]; if (cs[t] > max_cs) max_cs = cs[t]; }
        std::sort(cs_sort, cs_sort + m);
        int med_cs = cs_sort[m / 2];

        // 线强度 = 带内最亮列 - 带内路面中位列(灰度差, 单位 per-row)
        // 每列是 5 行灰度和, 折算单行: 差 / (y1c-y0c+1)
        int rows = y1c - y0c + 1;
        if (max_cs - med_cs >= BRIGHT_DELTA * rows) bright_cnt++;
    }

    if (bright_cnt < 3)
    {
        // 几乎看不到线 -> 未知
        vote_type(lane_idx, LANE_TYPE_UNKNOWN);
        return;
    }

    float ratio = (float)bright_cnt / (float)n;
    int raw;
    if (ratio < DASH_BRIGHT_FRAC) raw = LANE_TYPE_DASHED;
    else raw = LANE_TYPE_SOLID;

    vote_type(lane_idx, raw);

#if 0
    printf("[L%d] n=%d bright=%d ratio=%.2f -> %s\n", lane_idx, (int)n, bright_cnt, ratio,
           raw == LANE_TYPE_DASHED ? "DASH" : (raw == LANE_TYPE_SOLID ? "SOLID" : "UNK"));
#endif
}

bool LaneDetector::detect(const cv::Mat& src_bgr, LaneDetectResult& out)
{
    if (!ready_ || src_bgr.empty()) return false;

    int iw = src_bgr.cols;
    int ih = src_bgr.rows;

    cv::Mat rs;
    cv::resize(src_bgr, rs, cv::Size(IMG_W, (int)(IMG_H / CROP)), 0, 0, cv::INTER_LINEAR);
    cv::Mat crop = rs(cv::Rect(0, rs.rows - IMG_H, IMG_W, IMG_H));
    cv::Mat rgb;
    cv::cvtColor(crop, rgb, cv::COLOR_BGR2RGB);

    rknn_input in[1];
    memset(in, 0, sizeof(in));
    in[0].index = 0;
    in[0].type = RKNN_TENSOR_UINT8;
    in[0].fmt = RKNN_TENSOR_NHWC;
    in[0].size = IMG_W * IMG_H * 3;
    in[0].buf = rgb.data;
    if (rknn_inputs_set(ctx_, 1, in) < 0) return false;
    if (rknn_run(ctx_, nullptr) < 0) return false;

    rknn_output outs[8];
    memset(outs, 0, sizeof(outs));
    for (int i = 0; i < n_out_; i++)
    {
        outs[i].index = i;
        outs[i].want_float = 0;
    }
    if (rknn_outputs_get(ctx_, n_out_, outs, NULL) < 0) return false;

    out = LaneDetectResult();
    out.lane_type[0] = LANE_TYPE_UNKNOWN;
    out.lane_type[1] = LANE_TYPE_UNKNOWN;
    const int8_t* loc_row = (const int8_t*)outs[idx_loc_row_].buf;
    const int8_t* loc_col = (const int8_t*)outs[idx_loc_col_].buf;
    const int8_t* exist_row = (const int8_t*)outs[idx_exist_row_].buf;
    const int8_t* exist_col = (const int8_t*)outs[idx_exist_col_].buf;

    process_row_branch(loc_row, exist_row, out_attrs_[idx_loc_row_].zp,
                       out_attrs_[idx_loc_row_].scale,
                       out_attrs_[idx_exist_row_].zp, out_attrs_[idx_exist_row_].scale,
                       out.lanes, iw, ih);
    process_col_branch(loc_col, exist_col, out_attrs_[idx_loc_col_].zp,
                       out_attrs_[idx_loc_col_].scale,
                       out_attrs_[idx_exist_col_].zp, out_attrs_[idx_exist_col_].scale,
                       out.lanes, iw, ih);

    rknn_outputs_release(ctx_, n_out_, outs);

    for (int l = 0; l < 2; l++)
    {
        double c[3];
        double ymin, ymax;
        out.lanes_fit[l].clear();
        if (fit_quad(out.lanes[l + 1], c, ymin, ymax))
        {
            for (double y = ymin; y <= ymax; y += (ymax - ymin) / 39.0)
            {
                double ys = y - ymin;
                double x = c[0] + c[1] * ys + c[2] * ys * ys;
                out.lanes_fit[l].push_back(cv::Point((int)x, (int)y));
            }
        }
    }

    analyze_dash(src_bgr, out.lanes[1], 0);
    analyze_dash(src_bgr, out.lanes[2], 1);
    out.lane_type[0] = cur_type_[0];
    out.lane_type[1] = cur_type_[1];

    return true;
}
