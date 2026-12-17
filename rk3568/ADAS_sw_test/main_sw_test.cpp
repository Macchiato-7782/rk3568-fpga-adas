//==============================================================================
// main_sw_test.cpp : ADAS 主程�?(RK3568 板端, Qt UI + rknn 感知)
//------------------------------------------------------------------------------
// 编译:
//   板端:  make adas     (Qt5 + rknn + OpenCV, 真感�?
//   PC:   make pcui      (Qt5 + SimPerception, 自测/排练)
// 运行:
//   板端:  ./adas --src udp            (PC 网线 UDP 推流)
//          ./adas --src video:/userdata/test.mp4   (U盘测试视�? 现场评测)
//   PC:   ./pcui [--src video:path] [--auto] [--shots dir] [--seconds N]
// 键盘: 1/2/3 换车�?路口直接�?  �?�?转向申请(虚实校验)  �?行驶  空格 停止  Q 退�?//==============================================================================
#include "adas_state.h"
#include "adas_cockpit.h"
#include "adas_canvas_qt.h"
#include "adas_perception.h"
#include "adas_tl.h"
#include "frame_source.h"
#include "veh_link.h"
#include "voice_tap.h"
#include "ui_shell.h"

#include <opencv2/opencv.hpp>

#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QVBoxLayout>
#include <QStackedWidget>
#include <QPainter>
#include <QTimer>
#include <QKeyEvent>
#include <QResizeEvent>
#include <QElapsedTimer>
#include <QImage>
#include <QPixmap>
#include <QDir>
#include <QScreen>
#include <QGuiApplication>
#include <QDebug>

#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <vector>
#include <string>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <chrono>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif

#ifdef HAS_RKNN
#include "rknn_api.h"
#include "lane_detect.h"
#endif

using namespace adas;

// M0 上行 -> 决策 (激光兜底障碍物 / 左右红外 / 报警)
static bool m0_laser_obs(const VehLink::Status& st)
{
    return laser_obs_trigger(st);   // <=0.40m 进障碍物通道
}

static bool m0_laser_evade(const VehLink::Status& st)
{
    return laser_evade_trigger(st); // 0.20m < d <= 0.40m 允许变道
}

static void apply_m0_status(const VehLink::Status& st, Output& o,
                            bool show_laser, bool allow_laser_alarm)
{
    static const bool ir_swap = (getenv("IR_SWAP") != nullptr);   // 板上若左右反了: IR_SWAP=1
    static const bool m0_dbg  = (getenv("M0_DEBUG") != nullptr);  // M0_DEBUG=1: 每秒打印上行状态
    if (m0_dbg)
    {
        static int n = 0;
        if ((++n % 30) == 0)
            fprintf(stderr, "[M0] valid=%d dist=%dmm L1=%d L2=%d hold=%d stream=%d\n",
                    (int)st.valid, st.dist_mm, (int)st.l1_obj, (int)st.l2_obj,
                    (int)st.laser_hold, (int)st.streaming);
    }
    if (!show_laser) return;                                      // M1/M2: 不用激光/红外 (M2 是视频流)
    const bool ok = st.valid && st.dist_mm > 0;
    // 数据: 只在 M3 (墙/M3 右列); 与激光同一套门控
    o.laser_ok = ok;
    o.laser_dist = ok ? (float)st.dist_mm / 1000.0f : -1.0f;
    o.ir_side[0] = ir_swap ? st.l2_obj : st.l1_obj;
    o.ir_side[1] = ir_swap ? st.l1_obj : st.l2_obj;
    // 报警: 只在 M3 3D (激光/红外一样)
    if (allow_laser_alarm && o.alarm == AL_NONE &&
        ((ok && o.laser_dist <= 0.40f) || o.ir_side[0] || o.ir_side[1]))
        o.alarm = AL_OBS;
}

//==============================================================================
// 常量 / 全局
//==============================================================================
#define IMG_W         1280
#define IMG_H         720
#define FRAME_H       1440        // (旧) PCIe 整帧; 新布局改用运行时窗口, 定义保留兼容
// ---- 按需传输: 每个模式只读对应视角段 (帧内字节偏移 + 2560B 块数) ----
//   M1 拼图 720块 / M2 以太网 720块 / M3 前视720+后视180=900块
#define VIEW_M1_OFF    0x0000000u // M1 拼图       1280x720
#define VIEW_M2_OFF    0x01C2000u // M2 以太网镜像 1280x720
#define VIEW_M3_OFF    0x0384000u // M3 前视全幅   1280x720 (后视紧随其后 0x3F4800)
#define VIEW_M1_CHUNKS 720u
#define VIEW_M2_CHUNKS 720u
#define VIEW_M3_CHUNKS 360u
// 默认按需窗口传输; 驱动/FPGA 未更新时可用 ADAS_PCIE_NO_WIN=1 退回整帧读
static bool g_pcie_win = true;
#define COCKPIT_H     200
#define BAR_H         58
#define BUF_NUM       2
#define DETECT_INTERVAL 1
#define LANE_INTERVAL 3
#define YOLO_W        640
#define YOLO_H        640
#define OBJ_CLASS_NUM 80
#define BOX_THRESH    0.25f
#define NMS_THRESH    0.45f

// ---- 第二模型 (yolo11n_adas14_640, rk3568 int8, 14 类 = 11限速值 + 锥桶 + 水马 + 斑马线) ----
//   0-10 = 限速值; 11 = 锥桶; 12 = 水马; 13 = 斑马线
#define SL_INPUT      640
#define SL_CLASS_NUM  14
#define SL_SIGN_CLS   11       // 0..10 是限速牌类别
#define SL_CLS_CONE   11       // 锥桶类别
#define SL_CLS_WATER  12       // 水马类别
#define SL_CLS_ZEBRA  13       // 斑马线类别
#define SL_OBS_CONF   0.35f    // 锥桶/水马 输出门槛
#define SL_ZEBRA_CONF 0.35f    // 斑马线 输出门槛
#define SL_OBS_TTL_MS 500      // 障碍物框保鲜(ms): 漏检间隔<该值时保留上次框防闪断 (只冻结不移动)
#define SL_ZEBRA_TTL_MS 1000   // 斑马线检出保鲜(ms)
#define SL_BOX_THRESH 0.30f    // 模型内候选阈值 (低一点, 靠下面三道闸筛选)
#define SL_CONF_MIN   0.35f    // 锁存门槛: 置信度
#define SL_H_MIN      0.02f    // 锁存门槛: 框高 >= 输入高 2% (约13px, 远处小牌也进候选)
#define SL_INTERVAL   3        // 限速推理间隔 (UI tick, ~0.1s @30fps; 线程忙时自动重试)

// ADAS 类别 (与板端一�?
enum ADAS_CAT {
    CAT_MOTOR = 0, CAT_NONMOTOR, CAT_PEDESTRIAN, CAT_ANIMAL,
    CAT_TRAFFIC_LIGHT, CAT_STOP_SIGN, CAT_OBSTACLE, CAT_OTHER
};

static const char* COCO_NAMES[OBJ_CLASS_NUM] = {
    "person","bicycle","car","motorbike","aeroplane","bus","train","truck","boat","traffic light",
    "fire hydrant","stop sign","parking meter","bench","bird","cat","dog","horse","sheep","cow",
    "elephant","bear","zebra","giraffe","backpack","umbrella","handbag","tie","suitcase","frisbee",
    "skis","snowboard","sports ball","kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket","bottle",
    "wine glass","cup","fork","knife","spoon","bowl","banana","apple","sandwich","orange",
    "broccoli","carrot","hot dog","pizza","donut","cake","chair","sofa","pottedplant","bed",
    "diningtable","toilet","tvmonitor","laptop","mouse","remote","keyboard","cell phone","microwave","oven",
    "toaster","sink","refrigerator","book","clock","vase","scissors","teddy bear","hair drier","toothbrush"
};

static int coco2adas(int id)
{
    switch (id)
    {
        case 0:  return CAT_PEDESTRIAN;
        case 1:  return CAT_NONMOTOR;
        case 2:  case 3: case 5: case 7: return CAT_MOTOR;
        case 9:  return CAT_TRAFFIC_LIGHT;
        case 11: return CAT_STOP_SIGN;
        case 15: case 16: case 17: case 18: case 19: return CAT_ANIMAL;
        case 10: case 13: return CAT_OBSTACLE;
        default: return CAT_OTHER;
    }
}

// 检测白名单: 只认 行人/自行车/轿车/摩托/公交/卡车/红绿灯/停牌, 其余一律丢弃
static bool coco_whitelist(int id)
{
    switch (id)
    {
        case 0:  case 1:  case 2:  case 3:
        case 5:  case 7:  case 9:  case 11: return true;
        default: return false;
    }
}

// 限速牌类别 -> km/h (必须与 adas14.yaml 的 names 顺序一致!)
//   0:pl20 1:pl30 2:pl40 3:pl50 4:pl60 5:pl70 6:pl80 7:pl90 8:pl100 9:pl110 10:pl120
//   11/12/13 非限速类 (占位 0, 候选循环用 SL_SIGN_CLS 挡住)
static const int SL_VALUES[SL_CLASS_NUM] = {
    20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 0, 0, 0
};

struct Detection {
    cv::Rect box;
    int cls = 0;
    float conf = 0;
    int cat = CAT_OTHER;
    int tl_state = 0;
    int tl_counts[3] = { 0, 0, 0 };   // HSV 红/绿/黄像素计数 (调试)
    bool danger = false;              // 障碍物预警: 在自车道内且过近 (各视图标红)
};

// ---- 板端感知线程共享数据 (�?HAS_RKNN 编译) ----
static std::atomic<bool> g_running{true};
static std::atomic<bool> g_cap_run{true};   // 采集线程开关(切模式时重启帧源)
static std::atomic<int>  g_ui_mode{0};      // 当前界面模式 (0=M1 1=M2 2=M3/3D): 判色分流用

#ifdef HAS_RKNN
static uint8_t g_raw_buf[BUF_NUM][IMG_W * IMG_H * 2];
static cv::Mat g_frame_buf[BUF_NUM];
static cv::Mat g_rear_buf[BUF_NUM];                 // M3 后视小图(640x360)
static bool    g_rear_valid[BUF_NUM] = { false, false };
static std::atomic<int> g_cap_mode{0};              // 采集线程: 当前模式(2=M3 需后视图)
static std::mutex g_frame_mtx, g_det_mtx, g_result_mtx, g_lane_mtx;
static std::condition_variable g_frame_cv, g_det_cv, g_lane_cv;
static int g_latest_idx = -1;
static cv::Mat g_det_frame;
static bool g_det_has_task = false;
static std::vector<Detection> g_detections;
static std::vector<Detection> g_detections_rear;   // 后视(cmos4)检测结果
static bool g_det_task_rear = false;               // 当前检测任务是否为后视
static std::atomic<long long> g_rear_res_ms{0};    // 后视检测结果写入时刻(后视预警超时保护)
static cv::Mat g_lane_frame;
static bool g_lane_has_task = false;
static std::vector<cv::Point> g_lane_fit[2];
static int g_lane_type[2] = { LT_UNKNOWN, LT_UNKNOWN };
static std::vector<cv::Point> g_lane_outer[2];
static LaneDetector g_lane;
static bool g_lane_ready = false;

// 分核 + 优先级 (仅 Linux; ADAS_NOAFF=1 可整体关闭, 便于板端 A/B 对比)
//   只改谁来调度, 不参与任何计算; 失败静默降级为原行为
static void bind_cpu(int cpu, int nice_v)
{
#ifdef __linux__
    if (getenv("ADAS_NOAFF")) return;
    cpu_set_t cs;
    CPU_ZERO(&cs);
    CPU_SET(cpu, &cs);
    pthread_setaffinity_np(pthread_self(), sizeof(cs), &cs);
    if (nice_v) { errno = 0; nice(nice_v); }
#else
    (void)cpu; (void)nice_v;
#endif

}
#endif

//------------------------------------------------------------------------------
// 红绿�?HSV 判色 -> 已抽到共享模�?adas_tl.cpp (PC 可单�?
//------------------------------------------------------------------------------

//==============================================================================
// 板端: YOLO 解码 (三头 int8, 与原版一�?
//==============================================================================
#ifdef HAS_RKNN
struct LI { float r; int pt, pl, nw, nh; };

static cv::Mat lb_resize(const cv::Mat& bgr, cv::Size t, LI& lb)
{
    lb.r = std::min((float)t.width / bgr.cols, (float)t.height / bgr.rows);
    lb.nw = (int)(bgr.cols * lb.r);
    lb.nh = (int)(bgr.rows * lb.r);
    cv::Mat rs;
    cv::resize(bgr, rs, cv::Size(lb.nw, lb.nh));
    int dw = t.width - lb.nw, dh = t.height - lb.nh;
    lb.pt = dh / 2;
    lb.pl = dw / 2;
    cv::Mat pad(t, CV_8UC3, cv::Scalar(114, 114, 114));
    rs.copyTo(pad(cv::Rect(lb.pl, lb.pt, lb.nw, lb.nh)));
    return pad;
}

static cv::Rect map_back(const cv::Rect& b, const LI& lb, int ow, int oh)
{
    float ir = 1.0f / lb.r;
    int x1 = std::max(0, (int)((b.x - lb.pl) * ir));
    int y1 = std::max(0, (int)((b.y - lb.pt) * ir));
    int x2 = std::min(ow, (int)((b.x + b.width - lb.pl) * ir));
    int y2 = std::min(oh, (int)((b.y + b.height - lb.pt) * ir));
    return cv::Rect(x1, y1, std::max(1, x2 - x1), std::max(1, y2 - y1));
}

static inline int clip_i(float val, int mn, int mx)
{
    float f = val <= mn ? mn : (val >= mx ? mx : val);
    return (int)f;
}

static inline int8_t qnt_f32_to_i8(float f32, int32_t zp, float scale)
{
    float dst = (f32 / scale) + zp;
    return (int8_t)clip_i(dst, -128, 127);
}

static inline float deqnt_i8_to_f32(int8_t qnt, int32_t zp, float scale)
{
    return ((float)qnt - (float)zp) * scale;
}

static void compute_dfl(float* t, int dfl_len, float* box)
{
    for (int b = 0; b < 4; b++)
    {
        float exp_t[32];
        float exp_sum = 0, acc_sum = 0;
        for (int i = 0; i < dfl_len; i++)
        {
            exp_t[i] = expf(t[i + b * dfl_len]);
            exp_sum += exp_t[i];
        }
        for (int i = 0; i < dfl_len; i++)
            acc_sum += exp_t[i] / exp_sum * i;
        box[b] = acc_sum;
    }
}

static int process_head_i8(int8_t* box_t, int32_t box_zp, float box_scale,
                           int8_t* cls_t, int32_t cls_zp, float cls_scale,
                           int8_t* sum_t, int32_t sum_zp, float sum_scale,
                           int grid_h, int grid_w, int stride, int dfl_len,
                           float threshold, int nc, bool sign_model,
                           std::vector<Detection>& dets)
{
    int valid = 0;
    int grid_len = grid_h * grid_w;
    int8_t cls_thres = qnt_f32_to_i8(threshold, cls_zp, cls_scale);
    int8_t sum_thres = qnt_f32_to_i8(threshold, sum_zp, sum_scale);

    for (int i = 0; i < grid_h; i++)
    {
        for (int j = 0; j < grid_w; j++)
        {
            int offset = i * grid_w + j;
            if (sum_t != nullptr && sum_t[offset] < sum_thres) continue;

            int max_cls = -1;
            int8_t max_score = (int8_t)(-cls_zp);
            for (int c = 0; c < nc; c++)
            {
                if (cls_t[offset] > cls_thres && cls_t[offset] > max_score)
                {
                    max_score = cls_t[offset];
                    max_cls = c;
                }
                offset += grid_len;
            }

            if (max_score > cls_thres)
            {
                offset = i * grid_w + j;
                float before_dfl[128];
                for (int k = 0; k < dfl_len * 4; k++)
                {
                    before_dfl[k] = deqnt_i8_to_f32(box_t[offset], box_zp, box_scale);
                    offset += grid_len;
                }
                float box[4];
                compute_dfl(before_dfl, dfl_len, box);

                float x1 = (-box[0] + j + 0.5f) * stride;
                float y1 = (-box[1] + i + 0.5f) * stride;
                float x2 = ( box[2] + j + 0.5f) * stride;
                float y2 = ( box[3] + i + 0.5f) * stride;

                Detection d;
                d.box = cv::Rect((int)x1, (int)y1, (int)(x2 - x1), (int)(y2 - y1));
                d.cls = max_cls;
                d.conf = deqnt_i8_to_f32(max_score, cls_zp, cls_scale);
                d.cat = sign_model ? CAT_OTHER : coco2adas(max_cls);
                d.tl_state = 0;
                dets.push_back(d);
                valid++;
            }
        }
    }
    return valid;
}

static void nms_per_class(std::vector<Detection>& dets)
{
    if (dets.empty()) return;
    std::sort(dets.begin(), dets.end(),
              [](const Detection& a, const Detection& b) { return a.conf > b.conf; });
    std::vector<bool> sp(dets.size(), false);
    std::vector<Detection> out;
    for (size_t i = 0; i < dets.size(); i++)
    {
        if (sp[i]) continue;
        const Detection& a = dets[i];
        out.push_back(a);
        for (size_t j = i + 1; j < dets.size(); j++)
        {
            if (sp[j]) continue;
            const Detection& b = dets[j];
            if (b.cls != a.cls) continue;
            cv::Rect inter = a.box & b.box;
            if (inter.area() <= 0) continue;
            float iou = (float)inter.area() / (float)(a.box.area() + b.box.area() - inter.area());
            if (iou > NMS_THRESH) sp[j] = true;
        }
    }
    dets = out;
}
#endif // HAS_RKNN

static std::atomic<float> g_det_ms{0.0f};   // 最近一次检测(YOLO+车道)耗时 ms
static std::atomic<float> g_lane_ms{0.0f};  // 最近一次车道检测耗时 ms

//==============================================================================
// 板端: 感知线程 (rknn)
//==============================================================================
#ifdef HAS_RKNN
static rknn_context g_ctx = 0;
static int g_n_out = 0;
static int32_t g_out_zp[32];
static float g_out_scale[32];
static int g_out_dims[32][4];

// ---- 限速牌第二模型 (独立上下文 + 低频线程; 加载失败自动降级) ----
static rknn_context g_sl_ctx = 0;
static bool  g_sl_ready = false;
static int   g_sl_n_out = 0;
static int32_t g_sl_zp[32];
static float   g_sl_scale[32];
static int     g_sl_dims[32][4];
static std::mutex g_sl_mtx;
static std::condition_variable g_sl_cv;
static cv::Mat g_sl_frame;
static bool g_sl_has_task = false;
static SpeedLatch g_sl_latch;          // 限速锁存 (sl_thread 喂, UI 线程读/计时)
static std::atomic<float> g_sl_ms{0.0f};
static std::atomic<int> g_sl_cand{0};  // 本次候选值 (调试显示)
static std::atomic<int> g_sl_cconf{0}; // 候选置信度 ×100
static std::atomic<int> g_sl_ch{0};    // 候选框高 (1280 输入像素)

// 障碍物/斑马线 输出 (sl_thread 写, 主循环读)
static std::mutex g_sl_obs_mtx;
static std::vector<Detection> g_sl_obs;           // 锥桶/水马 (cat=CAT_OBSTACLE)
static std::atomic<long long> g_sl_obs_ms{0};     // 最后更新时刻(ms)
static std::vector<Detection> g_sl_obs_last;      // 最近一次真实检出 (漏检冻结源)
static long long g_sl_obs_last_ms = 0;            // 最近一次真实检出时刻(ms)
static std::atomic<long long> g_sl_zebra_ms{0};   // 斑马线最后检出时刻(ms)
static std::atomic<float> g_sl_zebra_dist{-1.0f}; // 斑马线估计距离(米)
static std::atomic<float> g_odo{0.0f};            // 自车累计里程(米, 主循环更新)
static std::atomic<float> g_sl_obs_odo{0.0f};     // 障碍物检出时的里程 (动态推算用)

static long long nowMs()
{
    return (long long)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

static bool load_yolo(const char* path)
{
    printf("  load %s\n", path);
    FILE* fp = fopen(path, "rb");
    if (!fp) { printf("  FAIL fopen\n"); return false; }
    fseek(fp, 0, SEEK_END);
    int sz = (int)ftell(fp);
    fseek(fp, 0, SEEK_SET);
    void* buf = malloc(sz);
    fread(buf, 1, sz, fp);
    fclose(fp);
    int r = rknn_init(&g_ctx, buf, sz, 0, NULL);
    free(buf);
    if (r < 0) { printf("  FAIL rknn_init %d\n", r); return false; }

    rknn_input_output_num io_num;
    r = rknn_query(g_ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (r != RKNN_SUCC) return false;
    g_n_out = io_num.n_output;
    printf("  input %d output %d\n", io_num.n_input, io_num.n_output);

    rknn_tensor_attr attr;
    for (int i = 0; i < g_n_out; i++)
    {
        memset(&attr, 0, sizeof(attr));
        attr.index = i;
        rknn_query(g_ctx, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr));
        g_out_zp[i] = attr.zp;
        g_out_scale[i] = attr.scale;
        g_out_dims[i][0] = attr.dims[0];
        g_out_dims[i][1] = attr.dims[1];
        g_out_dims[i][2] = attr.dims[2];
        g_out_dims[i][3] = attr.dims[3];
    }
    return true;
}

// 限速牌模型加载 (yolo11n_pl.rknn; 失败 -> g_sl_ready=false, 功能关闭不影响其它)
static bool load_sl(const char* path)
{
    printf("  load %s\n", path);
    FILE* fp = fopen(path, "rb");
    if (!fp) { printf("  FAIL fopen (限速牌功能关闭)\n"); return false; }
    fseek(fp, 0, SEEK_END);
    int sz = (int)ftell(fp);
    fseek(fp, 0, SEEK_SET);
    void* buf = malloc(sz);
    fread(buf, 1, sz, fp);
    fclose(fp);
    int r = rknn_init(&g_sl_ctx, buf, sz, 0, NULL);
    free(buf);
    if (r < 0) { printf("  FAIL rknn_init %d\n", r); return false; }

    rknn_input_output_num io_num;
    r = rknn_query(g_sl_ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (r != RKNN_SUCC) return false;
    g_sl_n_out = io_num.n_output;
    printf("  input %d output %d (限速牌)\n", io_num.n_input, io_num.n_output);

    rknn_tensor_attr attr;
    for (int i = 0; i < g_sl_n_out; i++)
    {
        memset(&attr, 0, sizeof(attr));
        attr.index = i;
        rknn_query(g_sl_ctx, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr));
        g_sl_zp[i] = attr.zp;
        g_sl_scale[i] = attr.scale;
        g_sl_dims[i][0] = attr.dims[0];
        g_sl_dims[i][1] = attr.dims[1];
        g_sl_dims[i][2] = attr.dims[2];
        g_sl_dims[i][3] = attr.dims[3];
    }
    return true;
}

//========================= 画面增强 + 场景识别 v5 =============================
// FPGA 运行时 LUT(三路: 以太网全幅/cmos2/cmos4), 曲线由本软件按场景下发(0x1C0/0x1C4)
// 识别 v5(抗摄像头AE): 事件(骤暗/骤亮) + 隧道锁存 + 恢复期封锁 + 迟滞
// ★ v5.1 防"增强->识别"反馈: 统计前按当前生效LUT逆映射回等效原图, 任何增强档/渐入下
//   场识别(进/出隧道等)与旁路视图完全一致 (板端帧为FPGA已增强帧; 逆表由单调LUT构造)
// 场景 id: 0白天 1夜间 2隧道中 3出隧道 4大雾 5逆光(不标) 6进隧道
static bool g_enh_ready = false;
static std::atomic<int> g_enh_ctl[3] = {0, 0, 0};   // 0=关闭(默认) 1=自动 2=手动
static std::atomic<int> g_enh_man[3] = {0, 0, 0};   // 手动档: 0原图 1夜间 2隧道 3大雾 4逆光
static std::atomic<int> g_ann_stream{1};            // 场景播报主源流: M1/M3=前视(1) M2=以太网(0), 防多路打架
static const int MAN2SCENE[5] = {-2, 1, 2, 4, 5};   // -2 = 旁路
static std::atomic<int> g_scene[3] = {0, 0, 0};
static int g_ann_pend_sc = -9;        // 待播场景(-9=无): "夜间"延迟播报用 (进隧道则取消)
static long long g_ann_pend_ms = 0;
static std::atomic<int> g_enh_live[3] = {-2, -2, -2};
static unsigned int g_enh_en_last = 0xFFFFFFFFu;
// 调试指标(D 键显示): mu(均值) dmu(快慢EMA差) sd(标准差) rhi(高光‰) r50(暗部‰)
static std::atomic<int> g_m_mu[3], g_m_dmu[3], g_m_sd[3], g_m_rhi[3], g_m_r50[3];

typedef struct { double t_prev, ema_s, ema_f, t_state, lock, ent_base, ent_hold; double exit_hold; double ent_mu, ent_pend, no_darkfast_t; double dark_t; int st, pend; } EnhDet;
static EnhDet g_det[3];
static double enh_now() { return (double)cv::getTickCount() / cv::getTickFrequency(); }

static const char* enh_scene_text(int sc)
{
    switch (sc) {
    case 0: return "\u767d\u5929";       // 白天
    case 1: return "\u591c\u95f4";       // 夜间
    case 2: return "\u96a7\u9053\u4e2d"; // 隧道中
    case 3: return "\u51fa\u96a7\u9053"; // 出隧道
    case 4: return "\u5927\u96fe";       // 大雾
    case 6: return "\u8fdb\u96a7\u9053"; // 进隧道
    default: return "";                  // 逆光: 不标
    }
}

static const char* enh_man_text(int m)
{
    static const char* v[5] = {
        "\u539f\u56fe", "\u591c\u95f4", "\u96a7\u9053", "\u5927\u96fe", "\u9006\u5149"  // 原图/夜间/隧道/大雾/逆光
    };
    return (m >= 0 && m < 5) ? v[m] : v[0];
}

static int enh_det_update(EnhDet& d, double mu, double sd, double rhi, double r30, double r50,
                          double ms, double wash, double bsky, double topS, double topV, double wallV)
{
    double t = enh_now();
    double dt = (d.t_prev > 0.0) ? (t - d.t_prev) : 0.1;
    d.t_prev = t;
    if (dt <= 0.0) dt = 0.01;
    if (dt > 0.5) dt = 0.5;
    if (d.ema_s <= 0.0) { d.ema_s = mu; d.ema_f = mu; }
    d.ema_s += (mu - d.ema_s) * std::min(1.0, dt / 2.0);
    d.ema_f += (mu - d.ema_f) * std::min(1.0, dt / 0.25);
    double dmu = d.ema_f - d.ema_s;
    d.t_state += dt;
    d.lock = std::max(0.0, d.lock - dt);
    d.no_darkfast_t = std::max(0.0, d.no_darkfast_t - dt);
    int S = d.st;
    if (S != 2) d.exit_hold = 0.0;
    // v6: 进隧道=相对骤降(基线35%且至少-12) —— 适配摄像头AE; 深度桥洞(-12%)不误触发
    const double ent_th = std::max(0.35 * d.ema_s, 12.0);
    // 进隧道: 骤暗 + 事件帧本身够暗(mu<95) 且持续>=0.1s (单帧闪暗/树荫/桥洞不触发)
    // ★ 蓝天否决: 顶部蓝天占比高 -> 户外白天, 绝不可能是隧道 (修: 满屏蓝天低亮度被误判隧道)
    if (S != 2 && S != 6 && d.lock <= 0.0 && dmu < -ent_th && mu < 95.0 && bsky < 0.30) d.ent_hold += dt;
    else d.ent_hold = 0.0;
    // ★ 进隧道先挂起 0.9s 验证 (修: 夜间高架/桥下暗段被误当"进隧道"反复跳变):
    //   真隧道内 0.8s 内亮度回升 (实测 入口mu≈41 -> 62); 夜间道路暗段无回升 -> 静默取消
    // ★ 进隧道挂起验证 (修: 夜间高架/桥下暗段误判"进隧道"; 也兼容摄像头拍屏更暗的画面):
    //   真隧道: 0.6~0.8s 内亮度回升 (mu>58 或 +10) 或 "暗但有灯" (mu>=42 且 rhi>=0.006,
    //   实拍隧道 rhi 0.011~0.019, 夜间道路仅 0.002~0.004); 1.5s 内未确认 -> 静默取消
    if (d.ent_pend > 0.0)
    {
        d.ent_pend += dt;
        // 确认条件 (实测): 真隧道 = 暗 + 顶灯 + 发光顶棚 + 亮内壁 (所有通道都需隧道特征, 防夜间道路误进)
        //   隧道: 墙 75~132 / 顶 60~80; 夜间道路: 墙 3~46 / 顶 0.7~5
        if ((mu > 58.0 || mu > d.ent_mu + 10.0 || (mu >= 42.0 && rhi >= 0.006)) &&
            topV >= 40.0 && wallV >= 55.0)
        {
            d.st = 6; d.t_state = 0; d.lock = 4.0; d.pend = 0; d.ent_pend = 0.0;
            return 6;
        }
        if (d.ent_pend >= 1.5) { d.ent_pend = 0.0; d.lock = 2.0; d.no_darkfast_t = 2.0; }   // 取消: 允许夜间尽快落判
    }
    else if (S != 2 && S != 6 && d.lock <= 0.0 && d.ent_hold >= 0.10)
    {
        d.ent_pend = 0.001; d.ent_mu = mu; d.ent_hold = 0.0;
        d.ent_base = d.ema_s;      // 基线 = 事件前慢EMA (用于"回亮撤销")
    }
    // 进隧道期间亮度回到接近进入前水平(>95%基线) -> 误触发, 撤销回环境判定
    if (S == 6 && mu > 0.95 * d.ent_base + 3.0) { d.st = 0; d.t_state = 0; d.lock = 2.0; d.pend = 0; return 0; }
    // ★ 隧道中若变成"极暗且无灯" (实测真隧道 mu>=62/rhi>=0.011; 夜间道路 mu<45/rhi<0.006)
    //   -> 不是隧道, 退回夜间 (修: 误进隧道后卡在隧道/被当成隧道)
    if (S == 2 && mu < 45.0 && rhi < 0.006)
    {
        d.dark_t += dt;
        if (d.dark_t >= 1.5) { d.st = 1; d.t_state = 0; d.lock = 2.0; d.pend = 0; d.dark_t = 0.0; return 1; }
    }
    else d.dark_t = 0.0;
    if (S == 6 && d.t_state >= 1.5) { d.st = 2; d.t_state = 0; return 2; }
    // v6: 出隧道=相对骤升(基线28%且至少+10), 过曝特征或强升幅辅证
    const double ext_th = std::max(0.28 * d.ema_s, 10.0);
    // ★ 出隧道补判 (用户实车复现: "处理过的画面"出口亮度渐变/被压扁 -> 相对突变判定失效, 卡在隧道):
    //   亮度持续达到白天水平 (mu>=100 且 暗部 r50<=0.30) 满 1.0s -> 出隧道 (与事件判定互补)
    if (S == 2 && mu >= 100.0 && r50 <= 0.30)
    {
        d.exit_hold += dt;
        if (d.exit_hold >= 1.0) { d.st = 3; d.t_state = 0; d.lock = 4.0; d.pend = 0; d.exit_hold = 0.0; return 3; }
    }
    if (S == 2 && d.lock <= 0.0 && dmu > ext_th && (rhi > 0.08 || dmu > 0.50 * d.ema_s)) { d.st = 3; d.t_state = 0; d.lock = 4.0; d.pend = 0; return 3; }
    if (S == 3 && d.t_state >= 3.0) { d.st = 0; d.t_state = 0; d.pend = 0; return 0; }
    if ((S == 0 || S == 1 || S == 4 || S == 5) && d.t_state >= 1.5) {
        int nw;
        // ★ 夜晚迟滞 (修"傍晚 夜↔昼 反复横跳"):
        //   进入夜晚: mu<75 或 暗部>0.35 (原条件);
        //   已在夜晚(S==1): 退出要求"明确变亮" —— mu>=100 且 暗部<=0.30 (留迟滞)
        const double night_mu_th  = (S == 1) ? 100.0 : 75.0;
        const double night_r50_th = (S == 1) ? 0.30  : 0.35;
        // ★ 隧道过渡保护 (修"先夜间→再进隧道"): 快速变暗中不判"进入夜间", 等隧道事件结论;
        //   真实黄昏是慢变暗(dmu 小, 实拍 -1~-3)不受影响; 隧道入场实测 dmu=-11→-42
        //   若变暗结束仍暗, dmu 归零后由本判断兜底进夜间
        const bool dark_fast = (S != 1) && (d.no_darkfast_t <= 0.0) &&
                               (dmu < -std::max(0.06 * d.ema_s, 5.0));
        // ★ 纯净蓝天 = 户外白天 (顶部饱和度实测: 蓝天 225~240 vs 黄昏 74~108; 蓝天占比 >=0.7)
        //   防止"低灰度高饱和蓝天空"把白天判成夜间
        const bool sunny_day = (topS >= 180.0 && bsky >= 0.70);
        if (!dark_fast && !sunny_day && (mu < night_mu_th || (mu < (S == 1 ? 125.0 : 115.0) && r50 > night_r50_th))) nw = 1;
        else if (rhi > 0.30) nw = 5;
        else if (rhi > 0.035 && r30 < 0.015 && r50 < 0.20 && mu > 120.0 && sd > 0.36 * mu) nw = 5;  // 逆光(有结构衬底, 区分雾)
        // ★ 大雾必须"灰白低饱和" (ms<45): 实测黄昏彩霞 ms≈88、隧道口彩色画面 ms≈132
        //   -> 不加此门槛会在片段切换/隧道口误判"大雾"(并把彩色画面拉伸成蓝紫色)
        else if ((ms < 45.0) &&
                 ((r30 < 0.02 && r50 < 0.06 && mu > 100.0 && mu < 215.0) ||                     // 纯白化兜底(极少暗部; 收紧: 原 0.05/0.10 会被普通亮场景边界误触)
                  (sd < 0.38 * mu && mu > 60.0 && mu < 220.0 && rhi < 0.15) ||
                  (ms < 35.0 && wash > 0.42 && mu > 110.0 && mu < 220.0))) nw = 4;              // 大雾(灰白低饱和: 实拍雾 ms≈20 wash≈0.5)
        else nw = 0;
        if (nw != d.st) {
            // 夜间/大雾 进出都双窗确认 (防边界抖动; 退出同样要连续2窗)
            const bool need2 = (nw == 1 || nw == 4 || d.st == 1 || d.st == 4);
            if (need2) {
                if (nw == 0) {                          // 退出方向 (1/4 -> 其它)
                    if (d.pend == 9) { d.st = 0; d.t_state = 0; d.pend = 0; }
                    else d.pend = 9;                    // 9="退出已见一次"标记 (0 是默认值不能当标记)
                }
                else if (d.pend == nw) { d.st = nw; d.t_state = 0; d.pend = 0; }
                else d.pend = nw;
            } else { d.st = nw; d.t_state = 0; d.pend = 0; }
        } else d.pend = 0;
    }
    return d.st;
}

// 逆表: inv[y] = 最小 i 使 f[i] >= y (f 单调不减; 恒等->恒等)
static void lut_inv(const unsigned char* f, unsigned char* inv)
{
    int i = 0;
    for (int y = 0; y < 256; ++y) { while (i < 255 && f[i] < y) ++i; inv[y] = (unsigned char)i; }
}

static void enh_metrics(const cv::Mat& bgr, const unsigned char* ir, const unsigned char* ig, const unsigned char* ib,
                        double& mu, double& sd, double& rhi, double& r30, double& r50,
                        double& ms, double& wash, double& bsky, double& topS, double& topV, double& wallV)
{
    cv::Mat small, gray;
    cv::resize(bgr, small, cv::Size(320, 180), 0, 0, cv::INTER_NEAREST);
    if (ir) {          // 逆映射: 消除FPGA增强LUT对场识别统计的影响(与旁路视图等效)
        for (int y = 0; y < small.rows; ++y)
        {
            uchar* p = small.ptr<uchar>(y);
            for (int x = 0; x < small.cols; ++x, p += 3) { p[0] = ib[p[0]]; p[1] = ig[p[1]]; p[2] = ir[p[2]]; }
        }
    }
    // 大雾指标: 平均饱和度 ms + "白化"占比 wash (亮且低饱和 = 灰白雾典型特征;
    //   实拍雾天帧: ms≈17~31 / wash≈0.48~0.53, 其他场景 ms≥46 / wash≤0.36 -> 干净可分)
    {
        cv::Mat hsv;
        cv::cvtColor(small, hsv, cv::COLOR_BGR2HSV);
        double ssum = 0.0; long wcnt = 0;
        for (int y = 0; y < hsv.rows; ++y)
        {
            const uchar* p = hsv.ptr<uchar>(y);
            for (int x = 0; x < hsv.cols; ++x, p += 3)
            {
                ssum += p[1];
                if (p[2] > 150 && p[1] < 60) ++wcnt;
            }
        }
        const double n = (double)(hsv.rows * hsv.cols);
        ms = ssum / n;
        wash = (double)wcnt / n;
        // 蓝天占比 (顶部 45%): H 95~130 且 S>=80 V>=100 —— 隧道内不可能出现蓝天
        const int topn = std::max(1, (int)(hsv.rows * 0.45));
        long bcnt = 0;
        double ssum_top = 0.0, vsum_top = 0.0;
        for (int y = 0; y < topn; ++y)
        {
            const uchar* p = hsv.ptr<uchar>(y);
            for (int x = 0; x < hsv.cols; ++x, p += 3)
            {
                ssum_top += p[1];
                vsum_top += p[2];
                if (p[0] >= 95 && p[0] <= 130 && p[1] >= 80 && p[2] >= 100) ++bcnt;
            }
        }
        bsky = (double)bcnt / (double)(topn * hsv.cols);
        topS = ssum_top / (double)(topn * hsv.cols);
        topV = vsum_top / (double)(topn * hsv.cols);
        // 左右内壁亮度 (中间高度带, 左右各12%宽): 隧道内壁明亮, 夜间路边暗 (实测隧道75~132 / 夜路3~46)
        const int wy0 = (int)(hsv.rows * 0.35), wy1 = (int)(hsv.rows * 0.75);
        const int wxw = std::max(1, (int)(hsv.cols * 0.12));
        double lsum = 0.0, rsum = 0.0;
        for (int y = wy0; y < std::max(wy0 + 1, wy1); ++y)
        {
            const uchar* p = hsv.ptr<uchar>(y);
            for (int x = 0; x < wxw; ++x) lsum += p[x * 3 + 2];
            for (int x = hsv.cols - wxw; x < hsv.cols; ++x) rsum += p[x * 3 + 2];
        }
        const double wn = (double)(std::max(wy0 + 1, wy1) - wy0) * wxw;
        wallV = std::min(lsum / wn, rsum / wn);
    }
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    cv::Scalar m, s;
    cv::meanStdDev(gray, m, s);
    mu = m[0]; sd = s[0];
    long hi = 0, lo30 = 0, lo50 = 0;
    for (int y = 0; y < gray.rows; ++y) {
        const uchar* p = gray.ptr<uchar>(y);
        for (int x = 0; x < gray.cols; ++x) {
            uchar v = p[x];
            if (v > 235) ++hi;
            if (v < 30)  ++lo30;
            if (v < 50)  ++lo50;
        }
    }
    double inv = 1.0 / (double)(gray.rows * gray.cols);
    rhi = hi * inv; r30 = lo30 * inv; r50 = lo50 * inv;
}

static void lut_identity(unsigned char* l) { for (int i = 0; i < 256; ++i) l[i] = (unsigned char)i; }

static void lut_lift(unsigned char* l, int b, double g)
{
    for (int i = 0; i < 256; ++i) {
        double x = (i - b) / (255.0 - b); if (x < 0.0) x = 0.0;
        double y = 255.0 * std::pow(x, g);
        l[i] = (unsigned char)std::min(255.0, std::max(0.0, std::floor(y + 0.5)));
    }
}

static void lut_hidr(unsigned char* l, int b, double gL, int knee, double gH)
{
    for (int i = 0; i < 256; ++i) {
        double x = (i - b) / (255.0 - b); if (x < 0.0) x = 0.0;
        double y = std::pow(x, gL);
        double k = knee / 255.0, out;
        if (y < k) out = y;
        else out = k + (1.0 - k) * std::pow((y - k) / (1.0 - k), gH);
        l[i] = (unsigned char)std::min(255.0, std::max(0.0, std::floor(out * 255.0 + 0.5)));
    }
}

static void wb_gains(const cv::Mat& small, double strength, double& gr, double& gg, double& gb)
{
    cv::Scalar mb = cv::mean(small);
    double b = std::max(mb[0], 1e-3), g = std::max(mb[1], 1e-3), r = std::max(mb[2], 1e-3);
    double m = (b + g + r) / 3.0;
    gr = std::min(1.25, std::max(0.80, 1.0 + (m / r - 1.0) * strength));
    gg = std::min(1.25, std::max(0.80, 1.0 + (m / g - 1.0) * strength));
    gb = std::min(1.25, std::max(0.80, 1.0 + (m / b - 1.0) * strength));
}

static void lut_gain(unsigned char* l, double gain)
{
    unsigned char src[256];
    for (int i = 0; i < 256; ++i) src[i] = l[i];
    for (int i = 0; i < 256; ++i) {
        int j = (int)(i * gain + 0.5);
        if (j < 0)   j = 0;
        if (j > 255) j = 255;
        l[i] = src[j];
    }
}

static void lut_stretch(const cv::Mat& small, unsigned char* l, double plo = 3.0, double phi = 97.0)
{
    cv::Mat gray;
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    std::vector<unsigned char> v(gray.data, gray.data + gray.total());
    int n = (int)v.size();
    size_t i1 = (size_t)((plo / 100.0) * (n - 1));
    size_t i2 = (size_t)((phi / 100.0) * (n - 1));
    std::nth_element(v.begin(), v.begin() + i1, v.end());
    double lo = v[i1];
    std::nth_element(v.begin(), v.begin() + i2, v.end());
    double hi = v[i2];
    if (hi - lo < 8.0) hi = lo + 8.0;
    for (int i = 0; i < 256; ++i) {
        double x = (i - lo) / (hi - lo);
        if (x < 0.0) x = 0.0;
        if (x > 1.0) x = 1.0;
        l[i] = (unsigned char)(x * 255.0 + 0.5);
    }
}

// 生成某场景曲线 (不直接下发) —— 供交叉渐入使用
static void enh_build(int sc, const cv::Mat& frame, unsigned char* lr, unsigned char* lg, unsigned char* lb)
{
    cv::Mat small;
    cv::resize(frame, small, cv::Size(320, 180), 0, 0, cv::INTER_NEAREST);
    switch (sc) {
    case 0:
        lut_identity(lr); lut_identity(lg); lut_identity(lb);
        break;
    case 1: {   // 夜间: 提亮为主; 白平衡只做轻微修正(强度大易把暖光拉绿)
        double gr, gg, gb; wb_gains(small, 0.22, gr, gg, gb);
        lut_lift(lr, 10, 0.58); lut_lift(lg, 10, 0.58); lut_lift(lb, 10, 0.58);
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 2: {   // 隧道中: 温和提亮; 不做白平衡(暖光下白平衡会造成"偏绿"观感)
        double gr, gg, gb; wb_gains(small, 0.0, gr, gg, gb);
        lut_lift(lr, 8, 0.58); lut_lift(lg, 8, 0.58); lut_lift(lb, 8, 0.58);
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 6: {   // 进隧道: 与隧道中同系, 稍缓; 同样不做白平衡
        double gr, gg, gb; wb_gains(small, 0.0, gr, gg, gb);
        lut_lift(lr, 8, 0.52); lut_lift(lg, 8, 0.52); lut_lift(lb, 8, 0.52);
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 3:     // 出隧道: 压高光(过曝抑制) + 缓提暗部
        lut_hidr(lr, 6, 0.80, 160, 1.60);
        lut_hidr(lg, 6, 0.80, 160, 1.60);
        lut_hidr(lb, 6, 0.80, 160, 1.60);
        break;
    case 5:     // 逆光: 压高光为主, 比出隧道再缓一点
        lut_hidr(lr, 6, 0.82, 160, 1.50);
        lut_hidr(lg, 6, 0.82, 160, 1.50);
        lut_hidr(lb, 6, 0.82, 160, 1.50);
        break;
    case 4: {   // 大雾: 全强度对比拉伸 + 轻微提亮(去灰霾观感)
        lut_stretch(small, lr, 2.5, 97.5);
        for (int i = 0; i < 256; ++i)
            lr[i] = (unsigned char)(255.0 * std::pow(lr[i] / 255.0, 0.88) + 0.5);
        for (int i = 0; i < 256; ++i) { lg[i] = lr[i]; lb[i] = lr[i]; }
    } break;
    default:
        lut_identity(lr); lut_identity(lg); lut_identity(lb);
        break;
    }
}

// ---- 交叉渐入: 场景切换后 0.5s 内在旧/新曲线间线性混合下发, 消除瞬间跳变 ----
struct EnhFade {
    bool run = false;
    long long t0 = 0;
    bool off_after = false;               // 渐入结束后回旁路
    int  target = 0;
    unsigned char from[3][256];
    unsigned char to[3][256];
};
static EnhFade g_fade[3];
static unsigned char g_lut_cur[3][3][256];   // 每路当前已下发曲线
static bool g_lut_cur_init = false;
static long long enh_ms() { return (long long)(enh_now() * 1000.0); }

// ---- 场景切换播报: 进隧道/夜间/出隧道/大雾 (同场景 15s 冷却, 多路/抖动去重) ----
static void scene_announce(int sc)
{
    const char* pid = nullptr;
    switch (sc) {
    case 1: pid = "NIGHT";      break;   // 夜间
    case 3: pid = "TUNNEL_OUT"; break;   // 出隧道
    case 4: pid = "FOG";        break;   // 大雾
    case 6: pid = "TUNNEL_IN";  break;   // 进隧道
    default: return;
    }
    static long long last_ms[7] = { 0 };
    const long long t = enh_ms();
    if (t - last_ms[sc] < 15000) return;
    last_ms[sc] = t;
    voice_tap::say(pid);
}

static void enh_step(PcieSource* ps, int stream, const cv::Mat& frame)
{
    if (frame.empty()) return;
    if (!g_lut_cur_init) {
        for (int s = 0; s < 3; ++s)
            for (int c = 0; c < 3; ++c)
                for (int i = 0; i < 256; ++i) g_lut_cur[s][c][i] = (unsigned char)i;
        g_lut_cur_init = true;
    }
    double mu, sd, rhi, r30, r50, ms, wash, bsky, topS, topV, wallV;
    unsigned char inv[3][256];
    for (int c = 0; c < 3; ++c) lut_inv(g_lut_cur[stream][c], inv[c]);   // 识别与增强档解耦(防反馈)
    enh_metrics(frame, inv[0], inv[1], inv[2], mu, sd, rhi, r30, r50, ms, wash, bsky, topS, topV, wallV);
    int sc = enh_det_update(g_det[stream], mu, sd, rhi, r30, r50, ms, wash, bsky, topS, topV, wallV);
    g_scene[stream].store(sc, std::memory_order_relaxed);
    {
        static int g_scene_last[3] = { -1, -1, -1 };   // 场景切换播报(每路独立边沿检测)
        if (stream >= 0 && stream < 3 && sc != g_scene_last[stream]) {
            g_scene_last[stream] = sc;
            if (g_enh_ctl[stream].load(std::memory_order_relaxed) == 1 &&
                stream == g_ann_stream.load(std::memory_order_relaxed))
            {
                if (sc == 1)
                {
                    // ★ "夜间"播报延迟 1.5s: 期间若进隧道则取消 (防"夜间→进隧道"两句连播抢话)
                    g_ann_pend_sc = 1;
                    g_ann_pend_ms = enh_ms();
                }
                else
                {
                    g_ann_pend_sc = -9;        // 场景已切换: 作废待播的"夜间"
                    // 隧道播报等确认(6->2)再播, 防止"夜间高架/蓝天误触发"时误报"进隧道"
                    if (sc == 2) scene_announce(6);
                    else if (sc != 6) scene_announce(sc);        // 仅"自动"且主源流播报(其余流只显示, 防多路打架)
                }
            }
        }
        if (g_ann_pend_sc == 1 && enh_ms() - g_ann_pend_ms >= 1500)   // 夜间坚持超时 -> 补播
        {
            g_ann_pend_sc = -9;
            scene_announce(1);
        }
    }
    {
        const double dmv = g_det[stream].ema_f - g_det[stream].ema_s;
        g_m_mu[stream].store((int)(mu + 0.5), std::memory_order_relaxed);
        g_m_dmu[stream].store((int)(dmv + (dmv >= 0.0 ? 0.5 : -0.5)), std::memory_order_relaxed);
        g_m_sd[stream].store((int)(sd + 0.5), std::memory_order_relaxed);
        g_m_rhi[stream].store((int)(rhi * 1000.0 + 0.5), std::memory_order_relaxed);
        g_m_r50[stream].store((int)(r50 * 1000.0 + 0.5), std::memory_order_relaxed);
    }
    int eff;
    if (g_enh_ctl[stream] == 1)      eff = sc;                              // 自动
    else if (g_enh_ctl[stream] == 2) eff = MAN2SCENE[g_enh_man[stream]];    // 手动
    else                             eff = -2;                              // 关闭

    const long long now = enh_ms();
    EnhFade& f = g_fade[stream];

    // 1) 推进渐变: 每帧下发混合曲线
    if (f.run) {
        double fr = (double)(now - f.t0) / 500.0;
        if (fr < 0.0) fr = 0.0; else if (fr > 1.0) fr = 1.0;
        unsigned char mix[3][256];
        for (int c = 0; c < 3; ++c)
            for (int i = 0; i < 256; ++i)
                mix[c][i] = (unsigned char)(f.from[c][i] * (1.0 - fr) + f.to[c][i] * fr + 0.5);
        ps->writeEnhLut(stream, mix[0], mix[1], mix[2]);
        memcpy(g_lut_cur[stream], mix, sizeof(mix));
        if (fr >= 1.0) {
            f.run = false;
            g_enh_live[stream] = f.off_after ? -2 : f.target;
            printf("[ENH] stream%d fade done -> %s\n", stream, f.off_after ? "off" : "scene");
        }
    }

    // 2) 目标变化: 启动新渐变 (从当前曲线混向目标; 关闭时先渐到原图再旁路)
    if (!f.run) {
        const int  cur_live = g_enh_live[stream];
        const bool want_off = (eff == -2);
        const int  want     = want_off ? 0 : eff;
        const bool same     = want_off ? (cur_live == -2) : (cur_live == eff);
        if (!same) {
            if (want_off) {
                for (int c = 0; c < 3; ++c)
                    for (int i = 0; i < 256; ++i) f.to[c][i] = (unsigned char)i;
            } else {
                unsigned char tr[256], tg[256], tb[256];
                enh_build(eff, frame, tr, tg, tb);
                memcpy(f.to[0], tr, 256); memcpy(f.to[1], tg, 256); memcpy(f.to[2], tb, 256);
            }
            memcpy(f.from, g_lut_cur[stream], sizeof(f.from));
            f.run = true; f.t0 = now; f.off_after = want_off; f.target = want;
            if (cur_live == -2) {   // 由旁路启用: 先写入起点(原图)再使能, 避免残留寄存器值闪一下
                ps->writeEnhLut(stream, g_lut_cur[stream][0], g_lut_cur[stream][1], g_lut_cur[stream][2]);
                g_enh_live[stream] = 0;
            }
            printf("[ENH] stream%d fade start -> %s\n", stream, want_off ? "off" : "scene");
        }
    }
}

static void enh_process(FrameSource* src, const cv::Mat& bgr, const cv::Mat& rb, bool rear_ok)
{
    PcieSource* ps = dynamic_cast<PcieSource*>(src);
    if (!ps) return;
    if (!g_enh_ready) {
        static bool probed = false;
        if (probed) return;
        probed = true;
        g_enh_ready = ps->setEnhEnable(0);   // 探测新驱动/新FPGA; 失败则增强静默禁用
        printf("[ENH] probe setEnhEnable: %s\n",
               g_enh_ready ? "OK" : "FAILED -> 增强禁用(驱动/FPGA未更新?)");
        if (!g_enh_ready) return;
    }
    int mode = g_cap_mode.load();
    if (mode == 1) {                       // M2: 以太网全幅 -> 流0
        enh_step(ps, 0, bgr);
    } else if (mode == 2) {                // M3: 前视(cmos2)->流1, 后视(cmos4)->流2
        enh_step(ps, 1, bgr);
        if (rear_ok) enh_step(ps, 2, rb);
    } else {                               // M1: 右上 cmos2 / 左下 cmos4
        if (bgr.cols >= 64 && bgr.rows >= 64) {
            cv::Mat rtr = bgr(cv::Rect(bgr.cols / 2, 0, bgr.cols / 2, bgr.rows / 2));
            cv::Mat rbl = bgr(cv::Rect(0, bgr.rows / 2, bgr.cols / 2, bgr.rows / 2));
            enh_step(ps, 1, rtr);
            enh_step(ps, 2, rbl);
        }
    }
    unsigned int enmask = 0;
    for (int i = 0; i < 3; ++i)
        if (g_enh_live[i] >= 0) enmask |= (1u << i);
    if (enmask != g_enh_en_last) {
        ps->setEnhEnable(enmask);
        g_enh_en_last = enmask;
        printf("[ENH] enmask=0x%x\n", enmask);
    }
}
//==============================================================================

static void bgr_saturate(cv::Mat& m, float k)
{
    if (m.empty() || m.channels() != 3 || k == 1.0f) return;
    const int kq = (int)(k * 256.0f + 0.5f);        // 8位定点
    for (int y = 0; y < m.rows; ++y)
    {
        uchar* p = m.ptr<uchar>(y);
        for (int x = 0; x < m.cols; ++x, p += 3)
        {
            const int b = p[0], g = p[1], r = p[2];
            const int gray = (b * 29 + g * 150 + r * 77) >> 8;
            int nb = gray + (((b - gray) * kq) >> 8);
            int ng = gray + (((g - gray) * kq) >> 8);
            int nr = gray + (((r - gray) * kq) >> 8);
            p[0] = (uchar)(nb < 0 ? 0 : (nb > 255 ? 255 : nb));
            p[1] = (uchar)(ng < 0 ? 0 : (ng > 255 ? 255 : ng));
            p[2] = (uchar)(nr < 0 ? 0 : (nr > 255 ? 255 : nr));
        }
    }
}

static void cap_thread(FrameSource* src)
{
    bind_cpu(3, -10);            // 采集: 专属核 + 高优先级(内部有忙等, 必须独享)
    int wi = 0;
    cv::Mat bgr, rb;      // 缓冲复用(配合读端"换缓冲", 消除整帧拷贝与每帧分配)
    float satk = 1.25f;   // 画面饱和度: ADAS_SAT 可调(1.0=关, 默认轻度鲜艳)
    if (const char* e = getenv("ADAS_SAT")) satk = (float)atof(e);
    if (satk < 0.5f) satk = 0.5f; else if (satk > 2.0f) satk = 2.0f;
    while (g_running && g_cap_run)
    {
        if (!src->read(bgr)) { bgr.release(); continue; }
        if (bgr.empty()) continue;

        // M3: 窗口尾部含后视小图 (先读出, 再统一进锁写入)
        bool rear_ok = false;
        if (g_cap_mode.load() == 2)
        {
            if (src->readRear(rb) && !rb.empty()) rear_ok = true;
            else rb.release();
        }
        else rb.release();
        // ---- 画面增强: 场景识别 + 曲线下发(按当前视图取流) ----
        enh_process(src, bgr, rb, rear_ok);
        // ---- 饱和度轻增(显示+检测统一): 红/绿更鲜艳, 有助红绿灯判色; ADAS_SAT 可调 ----
        if (satk != 1.0f) {
            bgr_saturate(bgr, satk);
            if (rear_ok && !rb.empty()) bgr_saturate(rb, satk);
        }
        {
            // ★ 数据写入与索引交接同一把锁: 显示端在锁内深拷贝,
            //   杜绝"显示正在读的缓冲被本轮采集覆写"导致的画面撕裂/抽帧
            std::lock_guard<std::mutex> lk(g_frame_mtx);
            if (g_cap_mode.load() == 2) {
                std::swap(g_frame_buf[wi], bgr);   // M3: 640x360 换缓冲(免整帧拷贝)
            } else if (bgr.cols != IMG_W) {
                cv::resize(bgr, g_frame_buf[wi], cv::Size(IMG_W, IMG_H));
            } else {
                std::swap(g_frame_buf[wi], bgr);   // M1/M2: 1280x720 换缓冲(免整帧拷贝)
            }
            g_rear_valid[wi] = rear_ok;
            if (rear_ok) std::swap(g_rear_buf[wi], rb);
            g_latest_idx = wi;
        }
        g_frame_cv.notify_one();
        wi = (wi + 1) % BUF_NUM;
    }
}

static void det_thread()
{
    bind_cpu(1, 0);              // 检测: 核1
    while (g_running)
    {
        cv::Mat fbgr;
        bool rear_task = false;
        {
            std::unique_lock<std::mutex> lk(g_det_mtx);
            g_det_cv.wait(lk, [] { return !g_running || g_det_has_task; });
            if (!g_running && !g_det_has_task) break;
            fbgr = g_det_frame.clone();
            rear_task = g_det_task_rear;
            g_det_has_task = false;
        }
        if (fbgr.empty()) continue;
        auto tdet0 = std::chrono::steady_clock::now();   // 检测耗时计时

        LI lb;
        cv::Mat yi = lb_resize(fbgr, cv::Size(YOLO_W, YOLO_H), lb);
        cv::Mat rgb;
        cv::cvtColor(yi, rgb, cv::COLOR_BGR2RGB);

        rknn_input in[1];
        memset(in, 0, sizeof(in));
        in[0].index = 0;
        in[0].type = RKNN_TENSOR_UINT8;
        in[0].fmt = RKNN_TENSOR_NHWC;
        in[0].size = YOLO_W * YOLO_H * 3;
        in[0].buf = rgb.data;
        if (rknn_inputs_set(g_ctx, 1, in) < 0) continue;
        if (rknn_run(g_ctx, nullptr) < 0) continue;

        rknn_output outs[32];
        memset(outs, 0, sizeof(outs));
        for (int i = 0; i < g_n_out; i++) { outs[i].index = i; outs[i].want_float = 0; }
        if (rknn_outputs_get(g_ctx, g_n_out, outs, NULL) < 0) continue;

        int output_per_branch = g_n_out / 3;
        std::vector<Detection> dets;
        int dfl_len = g_out_dims[0][1] / 4;

        for (int i = 0; i < 3; i++)
        {
            int box_idx = i * output_per_branch;
            int cls_idx = i * output_per_branch + 1;
            int sum_idx = i * output_per_branch + 2;
            int grid_h = g_out_dims[box_idx][2];
            int grid_w = g_out_dims[box_idx][3];
            int stride = YOLO_H / grid_h;
            process_head_i8((int8_t*)outs[box_idx].buf, g_out_zp[box_idx], g_out_scale[box_idx],
                            (int8_t*)outs[cls_idx].buf, g_out_zp[cls_idx], g_out_scale[cls_idx],
                            (int8_t*)outs[sum_idx].buf, g_out_zp[sum_idx], g_out_scale[sum_idx],
                            grid_h, grid_w, stride, dfl_len, BOX_THRESH,
                            OBJ_CLASS_NUM, false, dets);
        }
        rknn_outputs_release(g_ctx, g_n_out, outs);
        nms_per_class(dets);

        // 白名单过滤: 只保留 行人/自行车/轿车/摩托/公交/卡车/红绿灯/停牌
        dets.erase(std::remove_if(dets.begin(), dets.end(),
                   [](const Detection& d) { return !coco_whitelist(d.cls); }),
                   dets.end());

        for (auto& d : dets)
        {
            d.box = map_back(d.box, lb, IMG_W, IMG_H);
            if (d.cls == 9)
            {
                int nr = 0, ng = 0, ny = 0;
                // ★ 两套判色 (用户定): M2 = F盘备份旧版原样 (含已知"红判绿", 不修);
                //   M1/M3/3D = 增强版 "上次的"(v5.2, 三条v5.3门槛已撤); 空壳偶发判色可接受
                if (g_ui_mode.load(std::memory_order_relaxed) == 1)
                    d.tl_state = detect_tl_color(fbgr, d.box, &nr, &ng, &ny);
                else
                    d.tl_state = detect_tl_color_enh(fbgr, d.box, &nr, &ng, &ny);
                d.tl_counts[0] = nr;
                d.tl_counts[1] = ng;
                d.tl_counts[2] = ny;
            }
        }

        g_det_ms.store((float)(std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now() - tdet0).count() / 1000.0f),
                       std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lk(g_result_mtx);
            if (rear_task) g_detections_rear = dets;
            else           g_detections      = dets;
        }
        if (rear_task) g_rear_res_ms.store(nowMs(), std::memory_order_relaxed);
    }
}

static void lane_thread()
{
    bind_cpu(2, 0);              // 车道: 核2
    while (g_running)
    {
        cv::Mat f;
        {
            std::unique_lock<std::mutex> lk(g_lane_mtx);
            g_lane_cv.wait(lk, [] { return !g_running || g_lane_has_task; });
            if (!g_running && !g_lane_has_task) break;
            f = g_lane_frame.clone();
            g_lane_has_task = false;
        }
        if (f.empty()) continue;
        LaneDetectResult res;
        auto tl0 = std::chrono::steady_clock::now();
        bool lok = g_lane.detect(f, res);
        g_lane_ms.store((float)(std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - tl0).count() / 1000.0f),
                        std::memory_order_relaxed);
        if (lok)
        {
            std::lock_guard<std::mutex> lk(g_result_mtx);
            g_lane_fit[0] = res.lanes_fit[0];
            g_lane_fit[1] = res.lanes_fit[1];
            g_lane_type[0] = res.lane_type[0];
            g_lane_type[1] = res.lane_type[1];
            g_lane_outer[0] = res.lanes[0];
            g_lane_outer[1] = res.lanes[3];
        }
    }
}

// 限速牌线程: 低频(SL_INTERVAL 个 UI tick 一帧), 核0 低优先级
//   -> 结果(面积最大且过闸的牌)喂 SpeedLatch (连续 2 次同值才锁存)
static void sl_thread()
{
    bind_cpu(0, 5);
    while (g_running)
    {
        cv::Mat fbgr;
        {
            std::unique_lock<std::mutex> lk(g_sl_mtx);
            g_sl_cv.wait(lk, [] { return !g_running || g_sl_has_task; });
            if (!g_running && !g_sl_has_task) break;
            fbgr = g_sl_frame.clone();
            g_sl_has_task = false;
        }
        if (fbgr.empty()) continue;
        auto t0 = std::chrono::steady_clock::now();

        LI lb;
        cv::Mat yi = lb_resize(fbgr, cv::Size(SL_INPUT, SL_INPUT), lb);
        cv::Mat rgb;
        cv::cvtColor(yi, rgb, cv::COLOR_BGR2RGB);

        rknn_input in[1];
        memset(in, 0, sizeof(in));
        in[0].index = 0;
        in[0].type = RKNN_TENSOR_UINT8;
        in[0].fmt = RKNN_TENSOR_NHWC;
        in[0].size = SL_INPUT * SL_INPUT * 3;
        in[0].buf = rgb.data;
        if (rknn_inputs_set(g_sl_ctx, 1, in) < 0) continue;
        if (rknn_run(g_sl_ctx, nullptr) < 0) continue;

        rknn_output outs[32];
        memset(outs, 0, sizeof(outs));
        for (int i = 0; i < g_sl_n_out; i++) { outs[i].index = i; outs[i].want_float = 0; }
        if (rknn_outputs_get(g_sl_ctx, g_sl_n_out, outs, NULL) < 0) continue;

        const int per = g_sl_n_out / 3;
        std::vector<Detection> dets;
        const int dfl_len = g_sl_dims[0][1] / 4;
        for (int i = 0; i < 3; i++)
        {
            const int bi = i * per, ci = bi + 1, si = bi + 2;
            const int gh = g_sl_dims[bi][2], gw = g_sl_dims[bi][3];
            const int stride = SL_INPUT / gh;
            process_head_i8((int8_t*)outs[bi].buf, g_sl_zp[bi], g_sl_scale[bi],
                            (int8_t*)outs[ci].buf, g_sl_zp[ci], g_sl_scale[ci],
                            (int8_t*)outs[si].buf, g_sl_zp[si], g_sl_scale[si],
                            gh, gw, stride, dfl_len, SL_BOX_THRESH,
                            SL_CLASS_NUM, true, dets);
        }
        rknn_outputs_release(g_sl_ctx, g_sl_n_out, outs);
        nms_per_class(dets);

        // 本次候选值: 置信/大小过闸后取面积最大(最近)的牌子; 无 -> 0 (只取限速类 0..10)
        int cand = 0;
        float best_a = 0.0f, best_c = 0.0f;
        int best_h = 0;
        for (const auto& d : dets)
        {
            if (d.cls >= SL_SIGN_CLS) continue;
            if (d.conf < SL_CONF_MIN) continue;
            if ((float)d.box.height < SL_H_MIN * SL_INPUT) continue;
            const float a = (float)(d.box.width * d.box.height);
            if (a > best_a && d.cls >= 0 && d.cls < SL_CLASS_NUM)
            {
                best_a = a;
                cand = SL_VALUES[d.cls];
                best_c = d.conf;
                best_h = d.box.height;
            }
        }
        g_sl_cand.store(cand, std::memory_order_relaxed);
        g_sl_cconf.store((int)(best_c * 100.0f), std::memory_order_relaxed);
        g_sl_ch.store(best_h, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lk(g_sl_mtx);
            g_sl_latch.feed(cand);
        }

        // 障碍物 (锥桶/水马) -> g_sl_obs; 斑马线 -> 距离 (供状态机世界位置跟踪与减速)
        std::vector<Detection> obs;
        for (const auto& d : dets)
        {
            if (d.cls == SL_CLS_CONE || d.cls == SL_CLS_WATER)
            {
                if (d.conf < SL_OBS_CONF) continue;
                Detection od = d;
                od.cat = CAT_OBSTACLE;
                obs.push_back(od);
            }
            else if (d.cls == SL_CLS_ZEBRA)
            {
                if (d.conf < SL_ZEBRA_CONF) continue;
                // 640 方图 -> 720p 内容行 (16:9 letterbox: 内容 640x360 @ y=140)
                const float v720 = ((float)(d.box.y + d.box.height) - 140.0f) * 2.0f;
                const float hz720 = 0.42f * 720.0f;
                float zd = (v720 > hz720 + 2.0f) ? (1.05f * 720.0f) / (v720 - hz720) : 40.0f;
                if (zd < 0.5f) zd = 0.5f; else if (zd > 40.0f) zd = 40.0f;
                g_sl_zebra_ms.store(nowMs(), std::memory_order_relaxed);
                g_sl_zebra_dist.store(zd, std::memory_order_relaxed);
            }
        }
        {
            std::lock_guard<std::mutex> lk(g_sl_obs_mtx);
            const long long now = nowMs();
            if (!obs.empty())
            {
                g_sl_obs_last = obs;                        // 记住真实检出
                g_sl_obs_last_ms = now;
                g_sl_obs.swap(obs);
                g_sl_obs_odo.store(g_odo.load(), std::memory_order_relaxed);   // 记录检出里程(动态推算)
            }
            else if (!g_sl_obs_last.empty() && now - g_sl_obs_last_ms < SL_OBS_TTL_MS)
            {
                std::vector<Detection> fz = g_sl_obs_last;  // ★ 漏检防闪断: 冻结上次框 (只冻结不移动)
                g_sl_obs.swap(fz);
            }
            else
            {
                g_sl_obs.clear();                           // 真消失 (超过保鲜期)
                g_sl_obs_last.clear();
            }
            g_sl_obs_ms.store(now, std::memory_order_relaxed);
        }
        g_sl_ms.store((float)(std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now() - t0).count() / 1000.0f),
                      std::memory_order_relaxed);
    }
}
#endif // HAS_RKNN

#ifndef HAS_RKNN
// ---- PC(无 FPGA 增强硬件) 占位: UI 编译用; PC 上增强恒为"关闭/白天原图" ----
static bool g_enh_ready = false;
static std::atomic<int> g_enh_ctl[3] = {0, 0, 0};
static std::atomic<int> g_enh_man[3] = {0, 0, 0};
static std::atomic<int> g_ann_stream{1};            // 场景播报主源流(PC 占位)
static std::atomic<int> g_scene[3] = {0, 0, 0};
static std::atomic<int> g_enh_live[3] = {-2, -2, -2};
static std::atomic<int> g_m_mu[3], g_m_dmu[3], g_m_sd[3], g_m_rhi[3], g_m_r50[3];
static const char* enh_scene_text(int sc)
{
    switch (sc) {
    case 0: return "\u767d\u5929";
    case 1: return "\u591c\u95f4";
    case 2: return "\u96a7\u9053\u4e2d";
    case 3: return "\u51fa\u96a7\u9053";
    case 4: return "\u5927\u96fe";
    case 6: return "\u8fdb\u96a7\u9053";
    default: return "";
    }
}
static const char* enh_man_text(int m)
{
    static const char* v[5] = {
        "\u539f\u56fe", "\u591c\u95f4", "\u96a7\u9053", "\u5927\u96fe", "\u9006\u5149"
    };
    return (m >= 0 && m < 5) ? v[m] : v[0];
}
#endif

//==============================================================================
// 感知组装: 检测结�?+ 车道�?-> 状态机 Percept (危险判定/车道区域/灯候�?
//==============================================================================
static void build_percept(Percept& p,
                          std::vector<Detection>& dets,
                          const std::vector<cv::Point>& fitL,
                          const std::vector<cv::Point>& fitR,
                          const std::vector<cv::Point>& outerL,
                          const std::vector<cv::Point>& outerR,
                          const int lane_type[2], bool has_lanes,
                          int* band_src,                    // 0=车道带 1=中央兜底 (诊断)
                          std::vector<TlBox>& tl_out, float& self_cx,
                          TargetTracker& front_trk, TargetTracker& ped_trk,
                          TargetTracker& obs_trk, float obs_red_bottom, float dt)
{
    tl_out.clear();
    // 底部屏蔽带 (加强版): ①框顶边进入底部16% ②"自车体特征框" -> 决策与显示均丢弃
    //   ② 贴底(±10px) + 矮框 + 宽框; 或 贴底 + 超大宽块 (自车车头/仪表台横带)
    //   真切近的车是高框/不够宽, 不受影响, "前车过近"照常
    dets.erase(std::remove_if(dets.begin(), dets.end(),
        [](const Detection& d) {
            if (d.box.y > 0.84f * (float)IMG_H) return true;
            const bool bottom_touch = (d.box.y + d.box.height >= (float)IMG_H - 10.0f);
            const bool ego_shape1 = bottom_touch && (d.box.height <= 0.40f * (float)IMG_H) &&
                                    (d.box.width >= 0.24f * (float)IMG_W);
            const bool ego_shape2 = bottom_touch && (d.box.width >= 0.60f * (float)IMG_W) &&
                                    (d.box.height <= 0.50f * (float)IMG_H);
            return ego_shape1 || ego_shape2;
        }), dets.end());
    p.has_lanes = has_lanes;
    p.lane_type[0] = lane_type[0];
    p.lane_type[1] = lane_type[1];
    p.side_veh[0] = false;
    p.side_veh[1] = false;

    // 车道边界 x (近端底部, 供红绿灯选灯的自车x), 兜底三等分
    float xb_l = IMG_W / 3.0f, xb_r = IMG_W * 2.0f / 3.0f;
    if (has_lanes && fitL.size() >= 2 && fitR.size() >= 2)
    {
        xb_l = fitL.back().x;
        xb_r = fitR.back().x;
        if (xb_l >= xb_r) { xb_l = IMG_W / 3.0f; xb_r = IMG_W * 2.0f / 3.0f; }
    }
    self_cx = (xb_l + xb_r) * 0.5f;

    float lane_w = std::max(50.0f, xb_r - xb_l);

    // 车道带解析 (坏拟合/无车道线 -> 中央兜底), 追踪区与危险判定共用
    float bl, br; bool lane_based;
    resolve_lane_band(xb_l, xb_r, (float)IMG_W, bl, br, lane_based);
    if (band_src) *band_src = lane_based ? 0 : 1;
    const float bn_l = bl / IMG_W, bn_r = br / IMG_W, bn_w = (br - bl) / IMG_W;

    std::vector<float> fr, pr;

    for (const auto& d : dets)
    {
        float cx = d.box.x + d.box.width * 0.5f;
        float cy = d.box.y + d.box.height * 0.5f;
        float bottom = d.box.y + d.box.height;
        // 左右边缘死区: 中心进入左右边缘 10% -> 保留显示, 不进决策
        if (cx < 0.10f * (float)IMG_W || cx > 0.90f * (float)IMG_W) continue;

        if (d.cls == 9)   // 红绿灯: 收集候选 (HSV 已判), 由上层按车道选灯
        {
            // 范围闸: 水平 0.15~0.85 + 垂直上 0.45 (范围外仍画框显示, 不进决策)
            if (tl_cx_ok(cx, (float)IMG_W) && cy < 0.45f * (float)IMG_H)
            {
                TlBox b;
                b.cx = cx;
                b.cy = cy;
                b.tl_state = d.tl_state;
                b.nr = d.tl_counts[0];
                b.ng = d.tl_counts[1];
                b.ny = d.tl_counts[2];
                b.conf = d.conf;
                tl_out.push_back(b);
            }
        }

// 车道区域: 近端底部线判定 (已确认好用的版本)
        //   车道带: 车道线拟合靠谱 -> 用之; 无车道线/拟合坏 -> 中央兜底带 (画面限制当车道, 与危险闸同源)
        //   前车: 本车道带 ±15% 车道宽 内 -> 追踪 (兜底时严格中央带, 与车辆准入规则一致)
        //   侧方: 带外 + 够近(框底>0.5H) + 最外车道外不预警
        //   行人: 本车道带 ±15% 车道宽 内 (宽松条件保留: 行人在车道边缘/穿行也要认;
        //         没车道/坏拟合 -> 基带=中央兜底带(画面限制当车道), 边距不变仍 ±15%)
        float xl = bl, xr = br;

        if (d.cat == CAT_MOTOR)
        {
            // 跟踪准入带: 有车道线 ±15% 车道宽 (收窄防隔壁车道车进"前车"判定); 无车道线严格中央 1/3
            const float mo_ext = lane_based ? 0.15f * lane_w : 0.0f;
            if (cx >= xl - mo_ext && cx <= xr + mo_ext)
            {
                fr.push_back(d.box.x / (float)IMG_W);
                fr.push_back(d.box.y / (float)IMG_H);
                fr.push_back(d.box.width / (float)IMG_W);
                fr.push_back(d.box.height / (float)IMG_H);
            }
        }

        // 侧方: 机动车 + 非机动车(自行车/摩托) 都参与 (用户要求: 自行车/摩托纳入侧方判定)
        if (d.cat == CAT_MOTOR || d.cat == CAT_NONMOTOR)
        {
            if (cx < xl - 0.2f * lane_w)
            {
                if (bottom > 0.5f * IMG_H)
                {
                    // 最外车道外不预警 (外线合理时才启用压制)
                    bool olx = (outerL.size() >= 2) ? (float)outerL.back().x : -1.0f;
                    bool beyond_outer = (olx >= 0.0f) && (olx < xl - 0.3f * lane_w) && (cx < olx);
                    if (!beyond_outer) p.side_veh[0] = true;   // 左侧邻车道
                }
            }
            else if (cx > xr + 0.2f * lane_w)
            {
                if (bottom > 0.5f * IMG_H)
                {
                    bool orx = (outerR.size() >= 2) ? (float)outerR.back().x : -1.0f;
                    bool beyond_outer = (orx >= 0.0f) && (orx > xr + 0.3f * lane_w) && (cx > orx);
                    if (!beyond_outer) p.side_veh[1] = true;   // 右侧邻车道
                }
            }
        }

        if (d.cat == CAT_PEDESTRIAN)
        {
            // 行人带 = 基带 ±15% (宽松条件保留); 基带: 拟合靠谱=真车道, 无车道/坏拟合=中央兜底带
            const float pe_ext = 0.15f * lane_w;
            if (cx >= xl - pe_ext && cx <= xr + pe_ext)
            {
                pr.push_back(d.box.x / (float)IMG_W);
                pr.push_back(d.box.y / (float)IMG_H);
                pr.push_back(d.box.width / (float)IMG_W);
                pr.push_back(d.box.height / (float)IMG_H);
            }
        }
    }

    front_trk.update(fr, dt);
    ped_trk.update(pr, dt);
    p.front_dhdt = front_trk.hasTarget() ? front_trk.dHdt() : 0.0f;
    p.front_H = front_trk.hasTarget() ? front_trk.H() : 0.0f;
    p.front_bottom = front_trk.hasTarget() ? front_trk.bottom() : 0.0f;
    // 碰撞空间闸: 目标中心在自车道带内 (追踪区比它宽, 需再筛)
    p.front_strict = false;
    p.front_inlane = false;
    p.front_intrude = false;
    p.front_deep = 0.0f;
    if (front_trk.hasTarget())
    {
        float fxc = front_trk.x() + 0.5f * front_trk.w();
        p.front_inlane = (fxc >= bn_l && fxc <= bn_r);   // 车道线内
        p.front_strict = p.front_inlane;
        float fx0 = front_trk.x(), fx1 = front_trk.x() + front_trk.w();
        classify_band(fx0, fx1, front_trk.w(), bn_l, bn_r, bn_w,
                      p.front_intrude, p.front_strict);
        float ovl = std::min(fx1, bn_r) - std::max(fx0, bn_l);
        p.front_deep = (ovl > 0.0f && front_trk.w() > 0.0f) ? ovl / front_trk.w() : 0.0f;
        p.front_band_ov = (ovl > 0.0f) ? ovl / std::max(1e-3f, (bn_r - bn_l)) : 0.0f;   // 与决策带重叠比 (前车过近用)
    }
    p.ped_dhdt = ped_trk.hasTarget() ? ped_trk.dHdt() : 0.0f;
    p.ped_H = ped_trk.hasTarget() ? ped_trk.H() : 0.0f;
    p.ped_bottom = ped_trk.hasTarget() ? ped_trk.bottom() : 0.0f;
    p.ped_strict = ped_trk.hasTarget();

    // 停车牌 (STOP): conf>=0.5 且 框高>=5% 画面 才认 (状态机上升沿触发短暂减速)
    p.stop_sign = false;
    {
        float best = 0.0f;
        for (const auto& d : dets)
        {
            if (d.cat != CAT_STOP_SIGN) continue;
            if (d.conf < 0.5f) continue;
            if (d.box.height < 0.05f * IMG_H) continue;
            if (d.conf > best) { best = d.conf; p.stop_sign = true; }
        }
    }

    // 障碍物 (锥桶/水马): 只认自车道带内 -> 喂追踪器(算框高变化率, 真实间隔) -> p.obs_*
    //   分级在状态机 danger_check (前车同构纯画面量: 框底/框高/变化率; 不用车速与米制)
    //   带外(邻道)忽略: 不预警不减速不标红; 框底到画面最下(已到车下)不算
    {
        std::vector<float> ob;
        for (auto& d : dets)
        {
            if (d.cat != CAT_OBSTACLE) continue;
            const float cx  = d.box.x + d.box.width * 0.5f;        // 像素
            const float bot = d.box.y + d.box.height;              // 像素
            // 入带判定: 全部像素单位 (bl/br 是像素车道带; 修复过"像素 vs 归一化"单位混用 bug)
            if (!obs_admit_px(cx, bot, (float)d.box.height, (float)IMG_H, bl, br)) continue;
            // 标红(警示显示): 仅"点刹级"起 (框底 > 点刹门槛, 阈值来自状态机, 单一数据源)
            if (bot > obs_red_bottom * IMG_H) d.danger = true;
            ob.push_back(d.box.x / (float)IMG_W);
            ob.push_back(d.box.y / (float)IMG_H);
            ob.push_back(d.box.width / (float)IMG_W);
            ob.push_back(d.box.height / (float)IMG_H);
        }
        obs_trk.update(ob, dt);
        p.obs_bottom = obs_trk.hasTarget() ? obs_trk.bottom() : 0.0f;
        p.obs_H      = obs_trk.hasTarget() ? obs_trk.H() : 0.0f;
        p.obs_dhdt   = obs_trk.hasTarget() ? obs_trk.dHdt() : 0.0f;
    }
}

// 检测结�?-> 渲染 DetBox 列表
static void build_detboxes(const std::vector<Detection>& dets, std::vector<DetBox>& out)
{
    out.clear();
    for (const auto& d : dets)
    {
        DetBox b;
        b.x = (float)d.box.x; b.y = (float)d.box.y;
        b.w = (float)d.box.width; b.h = (float)d.box.height;
        b.cat = d.cat;
        b.tl_state = d.tl_state;
        b.conf = d.conf;
        b.danger = d.danger;            // 障碍物预警 (各视图标红)
        b.coco = d.cls;                 // COCO 类号 (3D 形体细分用)
        char lb[128];
        if (d.cat == CAT_TRAFFIC_LIGHT)
        {
            if (d.tl_state == 1) snprintf(lb, sizeof(lb), "TL RED %.2f", d.conf);
            else if (d.tl_state == 2) snprintf(lb, sizeof(lb), "TL GREEN %.2f", d.conf);
            else snprintf(lb, sizeof(lb), "TL %.2f", d.conf);
        }
        else if (d.cat == CAT_OBSTACLE && d.cls == SL_CLS_CONE)
        {
            snprintf(lb, sizeof(lb), "cone %.2f", d.conf);
        }
        else if (d.cat == CAT_OBSTACLE && d.cls == SL_CLS_WATER)
        {
            snprintf(lb, sizeof(lb), "water %.2f", d.conf);
        }
        else
        {
            snprintf(lb, sizeof(lb), "%s %.2f", COCO_NAMES[d.cls], d.conf);
        }
        b.label = lb;
        out.push_back(b);
    }
}

// 车道线点 -> 渲染 Pt2 列表 (4 �? 左外/自车�?自车�?右外)
static void build_lane_pts(const std::vector<cv::Point>& fitL,
                           const std::vector<cv::Point>& fitR,
                           const std::vector<cv::Point>& outerL,
                           const std::vector<cv::Point>& outerR,
                           std::vector<std::vector<Pt2>>& out)
{
    out.resize(4);
    for (int i = 0; i < 4; i++) out[i].clear();
    for (const auto& p : outerL) out[0].push_back({ (float)p.x, (float)p.y });
    for (const auto& p : fitL)  out[1].push_back({ (float)p.x, (float)p.y });
    for (const auto& p : fitR)  out[2].push_back({ (float)p.x, (float)p.y });
    for (const auto& p : outerR) out[3].push_back({ (float)p.x, (float)p.y });
}

//==============================================================================
// Qt 渲染组件
//==============================================================================
// M2 演示用彩条 (1280x720, 8 条标准彩条 + 扫描块)
static void make_colorbar(cv::Mat& m, float t)
{
    m.create(IMG_H, IMG_W, CV_8UC3);
    static const int bars[8][3] = {
        {255,255,255},{0,255,255},{255,255,0},{0,255,0},
        {255,0,255},{0,0,255},{255,0,0},{20,20,20}      // BGR
    };
    const int w = IMG_W / 8;
    for (int i = 0; i < 8; ++i)
        m(cv::Rect(i * w, 0, w, IMG_H)).setTo(cv::Scalar(bars[i][0], bars[i][1], bars[i][2]));
    // 底部灰阶
    for (int i = 0; i < 16; ++i) {
        int g = i * 255 / 15;
        m(cv::Rect(i * (IMG_W / 16), IMG_H - 90, IMG_W / 16, 90)).setTo(cv::Scalar(g, g, g));
    }
    // 扫描块
    int bx = (int)(fmodf(t * 520.0f, (float)IMG_W));
    cv::rectangle(m, cv::Rect(bx, 0, 26, IMG_H), cv::Scalar(0, 0, 0), -1);
    cv::rectangle(m, cv::Rect(bx, 0, 26, IMG_H), cv::Scalar(255, 255, 255), 3);
    // 文字
    char b[96];
    snprintf(b, sizeof(b), "M2  DEMO  %dx%d  %s  %.1f", IMG_W, IMG_H, "COLORBAR", t);
    cv::putText(m, b, cv::Point(48, 90), cv::FONT_HERSHEY_SIMPLEX, 1.6,
                cv::Scalar(0, 0, 0), 6);
    cv::putText(m, b, cv::Point(48, 90), cv::FONT_HERSHEY_SIMPLEX, 1.6,
                cv::Scalar(255, 255, 255), 2);
}

static QImage mat2qimg(const cv::Mat& m)
{
#if QT_VERSION >= QT_VERSION_CHECK(5, 14, 0)
    if (m.channels() == 3)   // 免一次整帧 BGR→RGB 转换
    {
        QImage img(m.data, m.cols, m.rows, (int)m.step, QImage::Format_BGR888);
        return img.copy();
    }
#endif
    cv::Mat rgb;
    cv::cvtColor(m, rgb, cv::COLOR_BGR2RGB);
    QImage img(rgb.data, rgb.cols, rgb.rows, (int)rgb.step, QImage::Format_RGB888);
    return img.copy();
}

// 视频显示�?(1280x720): �?+ HUD 叠加
static std::atomic<float> g_paint_ms{0.0f};   // VideoView paint cost (ms): display pacing diag

#ifdef ADAS_VIDEO_GL
class VideoView : public QOpenGLWidget
#else
class VideoView : public ui::AdasViewBase
#endif
{
public:
    explicit VideoView(QWidget* parent = nullptr)
#ifdef ADAS_VIDEO_GL
        : QOpenGLWidget(parent)
#else
        : ui::AdasViewBase(parent)
#endif
    {
        setMinimumSize(320, 180);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }

    void setFrame(const cv::Mat& f, bool fresh = true)
    {
        if (!fresh) return;   // 同一帧重复显示(M2 掉帧保持): 跳过重算
#ifdef ADAS_VIDEO_GL
        qimg_ = mat2qimg(f);              // 720p 原图直传, 缩放交给 GPU (免整帧 CPU resize)
        update();
#else
        // Pre-scale to the widget's actual display size (~5x fewer pixels) so the
        // repaint becomes a 1:1 blit; removes the per-frame Qt software scale of
        // the full 1280x720 image (main display-rate bottleneck).
        const int vw = std::max(64, width()), vh = std::max(36, height());
        const float s = std::min((float)vw / IMG_W, (float)vh / IMG_H);
        const int dw = std::max(1, (int)(IMG_W * s)), dh = std::max(1, (int)(IMG_H * s));
        cv::Mat small;
        if (dw != f.cols || dh != f.rows)
            cv::resize(f, small, cv::Size(dw, dh), 0, 0, cv::INTER_LINEAR);
        qimg_ = mat2qimg(small.empty() ? f : small);
        update();
#endif
    }

    void setLabelStream(int s) { label_stream_ = s; }

    void setOverlay(const Output& o, const std::vector<DetBox>& dets,
                    const std::vector<std::vector<Pt2>>& lanes, int lt[2],
                    float fps, int fc, const char* src, float tsec,
                    const DebugHud* dbg = nullptr)
    {
        out_ = o;
        dets_ = dets;
        lanes_ = lanes;
        lt_[0] = lt[0]; lt_[1] = lt[1];
        fps_ = fps; fc_ = fc; src_ = src; tsec_ = tsec;
        dbg_ = (dbg ? *dbg : DebugHud());
        update();
    }

protected:
#ifdef ADAS_VIDEO_GL
    void paintGL() override { paintTimed(); }
#else
    void paintEvent(QPaintEvent*) override { paintTimed(); }
#endif

    void paintTimed()
    {
        const auto t_p0 = std::chrono::steady_clock::now();
        QPainter p(this);
        paintBody(p);
        g_paint_ms.store((float)(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_p0).count() / 1000.0), std::memory_order_relaxed);
    }

    void paintBody(QPainter& p)
    {
        p.fillRect(rect(), QColor(6, 10, 17));
        const float s  = std::min((float)width() / IMG_W, (float)height() / IMG_H);
        const float dw = IMG_W * s, dh = IMG_H * s;
        const float ox = (width() - dw) * 0.5f, oy = (height() - dh) * 0.5f;
        if (!qimg_.isNull()) p.drawImage(QRectF(ox, oy, dw, dh), qimg_);
        p.save();
        p.translate(ox, oy);
        p.scale(s, s);
        QtCanvas c(&p, IMG_W, IMG_H, true, true);   // M2 HUD: 保持原样(AA 开)
        render_video_hud(c, out_, dets_, lanes_, lt_, fps_, fc_, src_, cfg_, tsec_,
                         dbg_.visible ? &dbg_ : nullptr);
        p.restore();
        // ---- 场景标签(科技感: 发光面板 + 青色亮条 + 发光点) ----
        // 显示跟随 M1 面板: 关闭→"关闭"; 手动→选什么显示什么; 自动→识别结果
        if (label_stream_ >= 0 && label_stream_ < 3) {
            const int lc = g_enh_ctl[label_stream_].load(std::memory_order_relaxed);
            const char* zt;
            if (lc == 0)      zt = "\u5173\u95ed";   // 关闭
            else if (lc == 2) zt = enh_man_text(g_enh_man[label_stream_].load(std::memory_order_relaxed));
            else              zt = enh_scene_text(g_scene[label_stream_].load(std::memory_order_relaxed));
            if (zt[0]) {
                const QString qz = QString::fromUtf8(zt);
                QFont fz = ui::uiFont(30, true);
                QFontMetrics fmz(fz);
                const int tw = fmz.horizontalAdvance(qz);
                QRectF bx(26, 22, std::max(tw + 76, 200), 64);
                p.setRenderHint(QPainter::Antialiasing, true);
                p.setPen(QPen(QColor(34, 211, 238, 200), 2));
                p.setBrush(QColor(11, 20, 31, 225));
                p.drawRoundedRect(bx, 10, 10);
                p.setPen(Qt::NoPen);
                p.setBrush(QColor(34, 211, 238));
                p.drawRoundedRect(QRectF(bx.left(), bx.top(), 5, bx.height()), 2, 2);
                p.drawEllipse(QPointF(bx.left() + 24, bx.center().y()), 5, 5);
                p.setPen(QColor(255, 255, 255));
                p.setFont(fz);
                p.drawText(QPointF(bx.left() + 44, bx.top() + 42), qz);
            }
        }
        // ---- 调试指标(D 键): 本路 mu/dmu/sd/高光/暗部 ----
        if (dbg_.visible && label_stream_ >= 0 && label_stream_ < 3) {
            const double mu = g_m_mu[label_stream_].load(std::memory_order_relaxed);
            const double dm = g_m_dmu[label_stream_].load(std::memory_order_relaxed);
            const double sd = g_m_sd[label_stream_].load(std::memory_order_relaxed);
            const double rh = g_m_rhi[label_stream_].load(std::memory_order_relaxed) / 10.0;
            const double r5 = g_m_r50[label_stream_].load(std::memory_order_relaxed) / 10.0;
            const QString qm = QString::fromUtf8("\u03bc%1  \u0394%2  \u03c3%3  \u9ad8%4%  \u6697%5%")
                .arg(mu, 0, 'f', 0).arg(dm, 0, 'f', 0).arg(sd, 0, 'f', 0)
                .arg(rh, 0, 'f', 1).arg(r5, 0, 'f', 1);
            p.setRenderHint(QPainter::Antialiasing, true);
            p.setFont(ui::uiFont(15, true));
            QFontMetrics fmv(p.font());
            const QRectF mb(26, 94, fmv.horizontalAdvance(qm) + 26, 30);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(11, 20, 31, 212));
            p.drawRoundedRect(mb, 7, 7);
            p.setPen(QColor(148, 226, 250));
            p.drawText(mb, Qt::AlignCenter, qm);
        }
    }

private:
    QImage qimg_;
    Output out_;
    std::vector<DetBox> dets_;
    std::vector<std::vector<Pt2>> lanes_;
    int lt_[2] = { LT_UNKNOWN, LT_UNKNOWN };
    float fps_ = 0, tsec_ = 0;
    int fc_ = 0;
    int label_stream_ = -1;
    const char* src_ = "UDP";
    DebugHud dbg_;
    HudCfg cfg_;
};

// 虚拟座舱�?(1280x200)
class CockpitWidget : public ui::AdasViewBase {
public:
    explicit CockpitWidget(QWidget* parent = nullptr) : ui::AdasViewBase(parent)
    {
        setMinimumSize(320, 90);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }

    void setData(const Output& o, const std::vector<DetBox>& dets,
                 const std::vector<std::vector<Pt2>>& lanes, int lt[2],
                 float fps, int fc, const char* src, float tsec,
                 const std::vector<TlBox>& tl_boxes = {}, int tl_pick = -1,
                 bool side_l = false, bool side_r = false)
    {
        out_ = o;
        dets_ = dets;
        lanes_ = lanes;
        lt_[0] = lt[0]; lt_[1] = lt[1];
        fps_ = fps; fc_ = fc; src_ = src; tsec_ = tsec;
        tl_boxes_ = tl_boxes;
        tl_pick_ = tl_pick;
        side_l_ = side_l; side_r_ = side_r;
        update();
    }

protected:
    ADAS_VIEW_PAINT()
    {
        QPainter p(this);
        QtCanvas c(&p, width(), height(), true, true);   // M2 座舱: 保持原样(AA 开)
        render_cockpit(c, out_, dets_, lanes_, lt_, fps_, fc_, src_, cfg_, tsec_,
                       tl_boxes_, tl_pick_, side_l_, side_r_);
    }

private:
    Output out_;
    std::vector<DetBox> dets_;
    std::vector<std::vector<Pt2>> lanes_;
    int lt_[2] = { LT_UNKNOWN, LT_UNKNOWN };
    float fps_ = 0, tsec_ = 0;
    int fc_ = 0;
    const char* src_ = "UDP";
    std::vector<TlBox> tl_boxes_;
    int tl_pick_ = -1;
    bool side_l_ = false, side_r_ = false;
    HudCfg cfg_;
};

//==============================================================================
// 主窗�?//==============================================================================
class MainWindow : public QMainWindow {
public:
    MainWindow(bool sim_mode, bool auto_mode, const std::string& video_path,
               const std::string& src_spec, const std::string& shots_dir, int seconds)
        : sim_mode_(sim_mode), auto_mode_(auto_mode), shots_dir_(shots_dir),
          seconds_(seconds)
    {
        setWindowTitle(QStringLiteral("ADAS 总控台 · Control Console"));
        setMinimumSize(960, 540);
        setFocusPolicy(Qt::StrongFocus);
        obs_trk_.miss_out_tol = 3;   // 障碍物追踪: 丢帧≤3仍输出(防闪断; 前车/行人通道不变)

        QWidget* central = new QWidget(this);
        QVBoxLayout* lay = new QVBoxLayout(central);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->setSpacing(0);

        // ---- 顶栏: 模式切换 ----
        bar_ = new ui::TopBar(central);
        bar_->onSelect = [this](int m) { switchMode(m); };
        lay->addWidget(bar_);

        // ---- 内容堆叠: M1 全景 / M2 网流演示 / M3 智能驾驶 ----
        stack_ = new QStackedWidget(central);

        m1_ = new ui::M1Page(stack_);
        m1_->panel()->onSet = [](int s, int c, int m) {
            if (s < 0 || s > 2) return;
            g_enh_ctl[s].store(c, std::memory_order_relaxed);
            g_enh_man[s].store(m, std::memory_order_relaxed);
            if (c == 2) {                       // 手动: 选什么播什么(原图/逆光不播)
                // m: 0原图 1夜间 2隧道 3大雾 4逆光 (不用 MAN2SCENE, PC 构建无该表)
                if (m == 1)      voice_tap::say("NIGHT");      // 夜间
                else if (m == 2) voice_tap::say("TUNNEL_IN");  // 隧道
                else if (m == 3) voice_tap::say("FOG");        // 大雾
            }
        };
        m1_->onVolume = [](int v) { voice_tap::set_volume(v); };   // M1 音量条 -> 语音服务

        m2_ = new QWidget(stack_);
        {
            QVBoxLayout* l2 = new QVBoxLayout(m2_);
            l2->setContentsMargins(0, 0, 0, 0);
            l2->setSpacing(0);
            video_   = new VideoView(m2_);
            cockpit_ = new CockpitWidget(m2_);
            l2->addWidget(video_, 78);
            l2->addWidget(cockpit_, 22);
        }

        m3_ = new ui::MonoPage(stack_);

        stack_->addWidget(m1_);
        stack_->addWidget(m2_);
        stack_->addWidget(m3_);
        lay->addWidget(stack_);
        setCentralWidget(central);

        // ---- 全屏第三人称感知视图 + 过渡动画层 + 标定页 ----
        chase_ = new ui::ChaseView(central);
        chase_->hide();
        overlay_ = new ui::SweepOverlay(central);
        overlay_->hide();
        calib_page_ = new ui::CalibPage(central);
        calib_page_->hide();
        calib_.load("bev_calib.ini");
        calib_page_->calib() = calib_;
        calib_page_->onClose = [this]() { calib_on_ = false; calib_page_->hide(); };
        calib_page_->onSave  = [this]() {
            calib_ = calib_page_->calib();
            calib_.save("bev_calib.ini");
            printf("[BEV] calib saved: front_cx=%.1f rear_cx=%.1f rear_slope=%.1f\n",
                   calib_.front_cx, calib_.rear_cx, calib_.rear_slope);
        };

        m3_->button()->onClick = [this]() {
            overlay_->setOrigin(m3_->egoPointIn(centralWidget()));   // 光波从鸟瞰自车扩散
            overlay_->run(centralWidget(), [this]() { enterBev(); }, [this]() {});
        };

        // 初始模式: PCIe 源默认进 M1(先看合成图); UDP 源默认进 M2(网流演示)
        mode_ = (src_spec == "udp") ? 1 : 0;
        if (const char* em = getenv("ADAS_MODE")) {          // 截图/自测用: 指定初始模式
            int v = atoi(em);
            if (v >= 0 && v <= 2) mode_ = v;
        }
        auto_bev_ = (getenv("ADAS_AUTO_BEV") != nullptr);
        auto_calib_ = (getenv("ADAS_CALIB") != nullptr);
        g_ui_mode.store(mode_, std::memory_order_relaxed);   // 判色分流: 当前模式
        bar_->setActive(mode_);
        stack_->setCurrentIndex(mode_);

        // ---- 输入�?----
        if (sim_mode_)
        {
            src_name_ = video_path.empty() ? "SIM" : "VIDEO";
            if (!video_path.empty())
            {
                bg_src_ = new VideoSource(video_path);
                if (!bg_src_->open()) { delete bg_src_; bg_src_ = nullptr; }
            }
            sim_percep_.start();
        }
        else
        {
#ifdef HAS_RKNN
            if (src_spec == "udp")
            {
                src_ = new UdpSource(IMG_W, IMG_H, 8080);
                src_name_ = "UDP";
            }
            else if (src_spec == "pcie")
            {
                // FPGA 经 PCIe 按"运行时读窗口"传图(M1/M2/M3 各取所需段, 见 WIN_* 定义)
                src_ = new PcieSource(IMG_W, IMG_H);
                src_name_ = "PCIE";
            }
            else
            {
                std::string vp = src_spec;
                if (vp.rfind("video:", 0) == 0) vp = vp.substr(6);
                src_ = new VideoSource(vp);
                src_name_ = "VIDEO";
            }
            if (!src_->open())
            {
                qWarning("frame source open fail");
            }
            // 按初始模式设置"按需传输"的视角段(窗口)
            g_cap_mode = mode_;
            if (getenv("ADAS_PCIE_NO_WIN")) g_pcie_win = false;
            if (PcieSource* ps = dynamic_cast<PcieSource*>(src_))
            {
                if (mode_ == 0)      ps->setView(VIEW_M1_OFF, VIEW_M1_CHUNKS, g_pcie_win);
                else if (mode_ == 1) ps->setView(VIEW_M2_OFF, VIEW_M2_CHUNKS, g_pcie_win);
                else                 ps->setView(VIEW_M3_OFF, VIEW_M3_CHUNKS, g_pcie_win, 640, 360);
            }
#else
            (void)src_spec;
#endif
        }

        cur_spec_ = (src_spec == "udp") ? "udp" : "pcie";

        // 决策串口(发给 MSPM0G3507): 默认 /dev/ttyS3; 设备不存在则静默跳过
        //   VEH_PORT=/dev/ttySx 可换口; ADAS_NO_VEH=1 可强制关闭(例如只给人演示画面)
        {
            const char* vp = getenv("VEH_PORT");
            if (!vp || !vp[0]) vp = "/dev/ttyS3";
            if (getenv("ADAS_NO_VEH"))
                fprintf(stderr, "[VehLink] ADAS_NO_VEH 已设置 -> 决策串口不启用\n");
            else if (access(vp, F_OK) != 0)
                fprintf(stderr, "[VehLink] %s 不存在 -> 决策串口不启用 (插上小车自动启用)\n", vp);
            else
                veh_.open(vp, 115200);
        }

        timer_ = new QTimer(this);
        connect(timer_, &QTimer::timeout, this, &MainWindow::onTick);
        timer_->start(33);
        elapsed_.start();
        last_ = elapsed_.nsecsElapsed();
    }

    ~MainWindow() override
    {
        timer_->stop();
        g_running = false;
#ifdef HAS_RKNN
        g_frame_cv.notify_all();
        g_det_cv.notify_all();
        g_lane_cv.notify_all();
        g_sl_cv.notify_all();
        if (cap_th_.joinable()) cap_th_.join();
        if (det_th_.joinable()) det_th_.join();
        if (lane_th_.joinable()) lane_th_.join();
        if (sl_th_.joinable()) sl_th_.join();
        g_lane.release();
        if (g_ctx) rknn_destroy(g_ctx);
        if (g_sl_ctx) rknn_destroy(g_sl_ctx);
#endif
        if (src_) { src_->close(); delete src_; }
        if (bg_src_) { bg_src_->close(); delete bg_src_; }
    }

    // 板端初始�?(rknn 模型 + 线程)
    bool initBoard(const std::string& yolo_model, const std::string& lane_model,
                   const std::string& sign_model = std::string())
    {
#ifdef HAS_RKNN
        for (int i = 0; i < BUF_NUM; i++) g_frame_buf[i] = cv::Mat(IMG_H, IMG_W, CV_8UC3);
        if (!load_yolo(yolo_model.c_str()))
        {
            qWarning("YOLO load fail");
            return false;
        }
        g_lane_ready = g_lane.init(lane_model.c_str());
        if (!g_lane_ready) qWarning("lane disabled");
        g_sl_ready = (!sign_model.empty()) && load_sl(sign_model.c_str());
        if (!g_sl_ready) qWarning("sign model disabled (限速牌功能关闭, 其它不受影响)");
        g_running = true;
        if (src_) cap_th_ = std::thread(cap_thread, src_);
        det_th_ = std::thread(det_thread);
        if (g_lane_ready) lane_th_ = std::thread(lane_thread);
        if (g_sl_ready)   sl_th_   = std::thread(sl_thread);
        return true;
#else
        (void)yolo_model; (void)lane_model; (void)sign_model;
        return false;
#endif
    }

protected:
    // 顶栏高度随窗口自适应 (自适应小屏)
    void resizeEvent(QResizeEvent* e) override
    {
        bar_->setFixedHeight(qBound(34, (int)(height() * 0.058), 60));
        QMainWindow::resizeEvent(e);
    }

    // 模式切换: M1 全景 / M2 网流演示 / M3 智能驾驶
    void switchMode(int m)
    {
        if (m < 0 || m > 2) return;
        const bool changed = (m != mode_);
        mode_ = m;
        g_ui_mode.store(m, std::memory_order_relaxed);   // 判色分流: M2=旧版 / M1+M3=增强版
        bar_->setActive(m);
        stack_->setCurrentIndex(m);
        g_ann_stream.store(m == 1 ? 0 : 1, std::memory_order_relaxed);   // 播报主源: M2=以太网流, M1/M3=前视流
        if (changed) {
            static const char* vp[3] = { "VIEW_M1", "VIEW_M2", "VIEW_M3" };
            voice_tap::say(vp[m]);           // 播报: 视图切换(M1四路采集/M2静态演示/M3小车动态演示)
        }
        if (veh_.ok())
            fprintf(stderr, "[VehLink] 当前模式 M%d: %s\n", m + 1,
                    (m == 0) ? "M1 不发送决策帧 (切 M2/M3 开始发送)"
                             : "正在发送决策帧 (50Hz)");
        if (bev_on_) exitBev();
#ifdef HAS_RKNN
        if (!sim_mode_)
        {
            // 所有模式统一走 PCIe 按需传输(只读对应视角; M2 不切 UDP; UDP 演示用 --src udp 启动)
            g_cap_mode = m;
            if (PcieSource* ps = dynamic_cast<PcieSource*>(src_))
            {
                if (m == 0)      ps->setView(VIEW_M1_OFF, VIEW_M1_CHUNKS, g_pcie_win);
                else if (m == 1) ps->setView(VIEW_M2_OFF, VIEW_M2_CHUNKS, g_pcie_win);
                else             ps->setView(VIEW_M3_OFF, VIEW_M3_CHUNKS, g_pcie_win, 640, 360);
            }
        }
#endif
    }

    void enterBev()
    {
        bev_on_ = true;
        chase_->setGeometry(centralWidget()->rect());
        chase_->show();
        chase_->raise();
        chase_->start();                 // 出场动画(自远而近落位)
        overlay_->raise();
        voice_tap::say("NZP_ON");        // 播报: NZP已激活(语音触发时3s去重)
    }
    void exitBev() { bev_on_ = false; chase_->hide(); chase_->settle(); voice_tap::say("NZP_OFF"); }  // 播报: NZP已退出

    void keyPressEvent(QKeyEvent* e) override
    {
        if (e->isAutoRepeat()) return;          // 过滤按键连发: 按住也只触发一次 (防连续变道)
        float t = sm_.timeSec();
        switch (e->key())
        {
            case Qt::Key_1: pulse_ = { t, 1, 0, false, false, false }; break;
            case Qt::Key_2: pulse_ = { t, 2, 0, false, false, false }; break;
            case Qt::Key_3: pulse_ = { t, 3, 0, false, false, false }; break;
            case Qt::Key_Left:  pulse_ = { t, 0, 1, false, false, false }; break;
            case Qt::Key_Right: pulse_ = { t, 0, 2, false, false, false }; break;
            case Qt::Key_Up:    pulse_ = { t, 0, 0, true, false, false }; break;
            case Qt::Key_Space: pulse_ = { t, 0, 0, false, true, false }; break;
            case Qt::Key_R:     pulse_ = { t, 0, 0, false, false, true }; voice_tap::notify_reset(); break;  // 归正+语音软复位
            case Qt::Key_Shift: shift_held_ = true; break;                         // 模拟油门(按住加速)
            case Qt::Key_D:     show_dbg_ = !show_dbg_; break;
            case Qt::Key_Z:                                                        // 语音"启动智驾"/快捷键: 切M3并进NZP 3D界面
                if (!bev_on_) {
                    if (mode_ != 2) switchMode(2);
                    overlay_->run(centralWidget(), [this]() { enterBev(); }, [this]() {});
                }
                break;
            case Qt::Key_I:                                                        // 语音"启动图像处理"/快捷键: 按当前模式批量开"自动"
                if (mode_ == 0) { g_enh_ctl[0] = 1; g_enh_ctl[1] = 1; g_enh_ctl[2] = 1; }   // M1: 三路全自动
                else if (mode_ == 1) { g_enh_ctl[0] = 1; }                                   // M2: 以太网镜像
                else { g_enh_ctl[1] = 1; g_enh_ctl[2] = 1; }                                 // M3: 前视+后视
                break;
            case Qt::Key_9:                                                        // 关闭图像处理: 按当前模式关闭
                if (mode_ == 0) { g_enh_ctl[0] = 0; g_enh_ctl[1] = 0; g_enh_ctl[2] = 0; }   // M1: 三路全关
                else if (mode_ == 1) { g_enh_ctl[0] = 0; }                                   // M2: 以太网镜像
                else { g_enh_ctl[1] = 0; g_enh_ctl[2] = 0; }                                 // M3: 前视+后视
                break;
            case Qt::Key_0:                                                        // 图像处理一键恢复: 三路回"自动" + 清场景锁存, 回白天重新识别
                g_enh_ctl[0] = 1; g_enh_ctl[1] = 1; g_enh_ctl[2] = 1;
                g_enh_man[0] = 0; g_enh_man[1] = 0; g_enh_man[2] = 0;
#ifdef HAS_RKNN
                for (int i = 0; i < 3; ++i) { g_det[i] = EnhDet(); g_scene[i].store(0, std::memory_order_relaxed); }
                g_ann_pend_sc = -9;                                                // 作废待播的"夜间"
#else
                for (int i = 0; i < 3; ++i) g_scene[i].store(0, std::memory_order_relaxed);
#endif
                break;
        case Qt::Key_B: {                                                      // 测试: 循环"右下·以太网口"增强
            int c = g_enh_ctl[0];
            if (c == 0) { g_enh_ctl[0] = 1; }
            else if (c == 1) { g_enh_ctl[0] = 2; g_enh_man[0] = 1; }
            else {
                int m = g_enh_man[0] + 1;
                if (m > 4) { g_enh_ctl[0] = 0; g_enh_man[0] = 0; g_enh_live[0] = -2; }
                else g_enh_man[0] = m;
            }
            break;
        }                     // 调试HUD
            case Qt::Key_Tab:   switchMode((mode_ + 1) % 3); break;                // 切换总控模式
            case Qt::Key_C:                                                        // M3: 相机标定页
                if (mode_ == 2 && !calib_on_) {
                    shift_held_ = false;                                           // 标定页用 Shift 粗调, 先松开油门
                    calib_page_->calib() = calib_;
                    calib_page_->setGeometry(centralWidget()->rect());
                    calib_page_->show();
                    calib_page_->raise();
                    calib_page_->setFocus();
                    calib_on_ = true;
                }
                break;
            case Qt::Key_Q:
            case Qt::Key_Escape:
                if (bev_on_)   { exitBev(); return; }                              // 先退出鸟瞰全屏
                if (calib_on_) { calib_on_ = false; calib_page_->hide(); return; }
                close();
                return;
            default: break;
        }
        QMainWindow::keyPressEvent(e);
    }

    // Shift 松开 -> 停止模拟油门 (修饰键必须显式处理 keyRelease)
    void keyReleaseEvent(QKeyEvent* e) override
    {
        if (e->key() == Qt::Key_Shift) shift_held_ = false;
        QMainWindow::keyReleaseEvent(e);
    }

private:
    struct Pulse { float t = -1; int lane = 0; int turn = 0; bool go = false; bool stop = false; bool reset = false; };

    void onTick()
    {
        tick_t0_ = std::chrono::steady_clock::now();
        qint64 now = elapsed_.nsecsElapsed();
        float dt = (now - last_) / 1e9f;
        last_ = now;
        if (dt <= 0 || dt > 0.1f) dt = 1.0f / 30.0f;

        Intent it;
        if (sim_mode_ && auto_mode_)
        {
            it = sim_percep_.autoIntent();
        }
        else
        {
            if (sm_.timeSec() - pulse_.t < 0.25f)
            {
                it.lane_req = pulse_.lane;
                it.turn_req = pulse_.turn;
                it.go_cmd = pulse_.go;
                it.stop_cmd = pulse_.stop;
                it.reset_cmd = pulse_.reset;
            }
            it.accel_cmd = shift_held_;              // Shift 按住 = 模拟油门
            it.auto_lane_cmd = (mode_ == 2 && bev_on_);  // 3D(NZP): 报警后避让变道 (先报警后变道); M3 不自动
            it.junc_cmd = (mode_ == 2);                  // M3/3D: 绿灯按车道分流; M2 保持"绿灯=直行"老行为
            if (it.reset_cmd) shift_held_ = false;   // R 归正时一并松开
        }

        if (sim_mode_)
        {
            simTick(dt, it);
        }
        else
        {
            boardTick(dt, it);
        }

        // 自测: 自动触发"智驾启动"(截图验证过渡与鸟瞰)
        if (auto_bev_ && !bev_triggered_ && mode_ == 2 && sm_.timeSec() > 0.4f) {
            bev_triggered_ = true;
            overlay_->run(centralWidget(), [this]() { enterBev(); }, [this]() {});
        }
        // 自测: 自动打开相机标定页
        if (auto_calib_ && !calib_on_ && mode_ == 2 && sm_.timeSec() > 0.4f) {
            calib_page_->calib() = calib_;
            calib_page_->setGeometry(centralWidget()->rect());
            calib_page_->show();
            calib_page_->raise();
            calib_page_->setFocus();
            calib_on_ = true;
        }

        // 截图模式 (PC 自测): �?sim 帧存一�? 命名�?sim 时间严格对应
        if (!shots_dir_.empty() && sim_mode_)
        {
            QPixmap pm = grab();
            QString fn = QString("%1/shot_%2.png")
                             .arg(QString::fromStdString(shots_dir_))
                             .arg((int)(fmodf(sm_.timeSec(), 24.0f) * 30.0f), 4, 10, QLatin1Char('0'));
            pm.save(fn);
            if (seconds_ > 0 && sm_.timeSec() >= seconds_)
            {
                qInfo("shots done, exit");
                QApplication::quit();
            }
        }
    }

    void simTick(float dt, Intent& it)
    {
        PerceptionResult pr;
        if (!sim_percep_.get(pr)) return;

        cv::Mat bg;
        if (bg_src_ && bg_src_->read(bg) && !bg.empty())
        {
            if (bg.cols != IMG_W || bg.rows != IMG_H) cv::resize(bg, bg, cv::Size(IMG_W, IMG_H));
        }
        else
        {
            draw_bg(bg, sim_percep_.timeSec());
        }
        if (mode_ == 1) { make_colorbar(cbar_, sim_percep_.timeSec()); bg = cbar_; }   // M2: 彩条
        video_->setFrame(bg);

        // ---- 总控模式分流 (PC 自测) ----
        if (mode_ == 0) {
            sm_.tick(1.0f / 30.0f, Percept(), it);          // 推进时基(截图/自测退出用)
            m1_->view()->setImage(mat2qimg(bg));
            frame_cnt_++;
            return;
        }
        if (mode_ == 2) {
            m3_->front()->setImage(mat2qimg(bg));       // PC 自测: 同一画面占位
            m3_->rear()->setImage(mat2qimg(bg));
        }

        // 按当前模拟车道选红绿灯 (sim: 自车 x 用两内车道线近端中点)
        Percept p = pr.percept;
        float self_cx = -1.0f;
        if (pr.lanes.size() > 2 && pr.lanes[1].size() > 1 && pr.lanes[2].size() > 1)
            self_cx = (pr.lanes[1].back().x + pr.lanes[2].back().x) * 0.5f;
        int pick = -1;
        p.tl_color = select_tl_color(pr.tl_boxes, last_lane_, self_cx, &pick);
        p.tl_seen = !pr.tl_boxes.empty();   // 本帧检出红绿灯框 (与画面"实线"一致; M3 禁变道用)
        const VehLink::Status vst = veh_.pollStatus();
        {
            const VehLink::Event vev = veh_.pollEvent();   // M0 0x82: 变道/路口完成
            if (vev.valid) sm_.on_lane_event(vev.event, vev.result, vev.lane_after);
        }
        const bool m0_disp = (mode_ == 2);                // M3 页面: 墙/红外显示
        const bool m0_act  = (mode_ == 2 && bev_on_);     // 仅 M3 3D: 报警/决策
        p.laser_obs = m0_act && m0_laser_obs(vst);        // 激光兜底 (<=0.40m)
        p.laser_evade = m0_act && m0_laser_evade(vst);    // 0.20~0.40m 允许变道
        p.ir_active = m0_act && (vst.l1_obj || vst.l2_obj); // 红外任一侧 (M3 3D): 3s 确认后停车
        p.laser_clear = m0_act && laser_clear_trigger(vst);   // >0.40m 或 超量程无目标(仍出数)
        Output o = sm_.tick(1.0f / 30.0f, p, it);
        apply_m0_status(vst, o, m0_disp, m0_act);
        veh_.sendDecision(o, bev_on_);        // 决策串口 (M2/M3; 未配置 VEH_PORT 时空操作)
        voice_tap::send(o, &p, &pr.dets, IMG_W);   // 语音旁路(只发监听socket, 不影响串口)
        last_lane_ = o.ego_lane;

        // 高亮被选中观察的红绿灯
        std::vector<DetBox> dets = pr.dets;
        if (pick >= 0)
        {
            for (auto& b : dets)
            {
                if (b.cat == CAT_TRAFFIC_LIGHT &&
                    fabsf(b.x + b.w * 0.5f - pr.tl_boxes[pick].cx) < 12.0f &&
                    fabsf(b.y + b.h * 0.5f - pr.tl_boxes[pick].cy) < 12.0f)
                    b.tl_active = true;
            }
        }

        // 调试 HUD
        dbg_.visible = show_dbg_;
        dbg_.tl_boxes = pr.tl_boxes;
        dbg_.tl_pick = pick;
        dbg_.tl_cand = o.tl_cand;
        dbg_.tl_cnt = o.tl_cnt;
        dbg_.tl_color = o.tl_color;
        dbg_.tl_need = o.tl_need;
        dbg_.obs_bottom = p.obs_bottom;
        dbg_.obs_H = p.obs_H;
        dbg_.obs_dhdt = p.obs_dhdt;
        dbg_.obs_has = (p.obs_H > 0.02f);
        dbg_.obs_level = o.obs_level;
        dbg_.front_dhdt = p.front_dhdt;
        dbg_.front_H = p.front_H;
        dbg_.front_bottom = p.front_bottom;
        dbg_.front_has = (p.front_H > 0.005f);
        dbg_.front_intrude = p.front_intrude;
        dbg_.front_strict = p.front_strict;
        dbg_.ped_dhdt = p.ped_dhdt;
        dbg_.ped_H = p.ped_H;
        dbg_.ped_bottom = p.ped_bottom;
        dbg_.ped_has = (p.ped_H > 0.02f);
        dbg_.side_veh[0] = p.side_veh[0];
        dbg_.side_veh[1] = p.side_veh[1];
        dbg_.lane_type[0] = p.lane_type[0];
        dbg_.lane_type[1] = p.lane_type[1];
        dbg_.lane_has = p.has_lanes;
        dbg_.band_src = 0;      // sim 车道带 [500,780] 恒有效
        dbg_.ego_lane = last_lane_;
        dbg_.state = o.state;
        dbg_.sl_ready = true;   // sim 注入限速值 (无真实模型)
        dbg_.speed_limit = p.speed_limit;

        if (mode_ == 2) {
            bev_out_ = o;
            bev_fd_.clear(); bev_rd_.clear(); bev_fl_.clear(); bev_rl_.clear();
            const float sx = 640.0f / IMG_W, sy = 360.0f / IMG_H;
            for (const auto& d : dets) {
                DetBox nd = d;
                nd.x *= sx; nd.y *= sy; nd.w *= sx; nd.h *= sy;
                bev_fd_.push_back(nd);
            }
            for (const auto& ln : pr.lanes) {
                std::vector<Pt2> nl;
                for (const auto& q : ln) nl.push_back(Pt2(q.x * sx, q.y * sy));
                bev_fl_.push_back(nl);
            }
            cv::Mat bs; cv::resize(bg, bs, cv::Size(640, 360));
            bev_fimg_ = mat2qimg(bs);
            bev_rimg_ = mat2qimg(bs);
            bev_lt_[0] = p.lane_type[0]; bev_lt_[1] = p.lane_type[1];
            updateBevWidgets();
            frame_cnt_++;
            fps_ = fps_ * 0.9f + (1.0f / std::max(dt, 1e-3f)) * 0.1f;
            return;
        }

        video_->setOverlay(o, dets, pr.lanes, p.lane_type,
                           fps_, frame_cnt_, src_name_, sm_.timeSec(), &dbg_);
        cockpit_->setData(o, dets, pr.lanes, p.lane_type,
                          fps_, frame_cnt_, src_name_, sm_.timeSec(),
                          pr.tl_boxes, pick, p.side_veh[0], p.side_veh[1]);
        frame_cnt_++;
        fps_ = fps_ * 0.9f + (1.0f / std::max(dt, 1e-3f)) * 0.1f;
    }

    void boardTick(float dt, Intent& it)
    {
        video_->setLabelStream(mode_ == 1 ? 0 : (mode_ == 2 ? 1 : -1));
        // M1 增强设置面板: 同步每路状态/当前场景(内部有变化才重绘)
        for (int i = 0; i < 3; ++i) {
            m1_->panel()->setScene(i, g_scene[i].load(std::memory_order_relaxed));
            m1_->panel()->syncState(i, g_enh_ctl[i].load(std::memory_order_relaxed),
                                    g_enh_man[i].load(std::memory_order_relaxed));
        }
#ifdef HAS_RKNN
        int bi = -1;
        cv::Mat ibgr, rearCopy;
        bool rear_ok = false;
        const qint64 nowq = elapsed_.nsecsElapsed();
        {
            std::unique_lock<std::mutex> lk(g_frame_mtx);
            g_frame_cv.wait_for(lk, std::chrono::milliseconds(5));
            if (g_latest_idx >= 0) {
                bi = g_latest_idx; g_latest_idx = -1;
                // ★ 锁内深拷贝: 显示端之后使用私有副本, 不受采集线程下一轮覆写影响
                g_frame_buf[bi].copyTo(ibgr);
                if (g_rear_valid[bi] && !g_rear_buf[bi].empty()) {
                    g_rear_buf[bi].copyTo(rearCopy);
                    rear_ok = true;
                }
            }
        }
        if (mode_ == 1) {
            // M2: PCIe 窗口(0x1C2000) = 以太网全幅镜像 1280x720; 无帧回退彩条(不黑屏/不静止)
            if (bi >= 0) { m2_last_ = ibgr.clone(); m2_last_ns_ = nowq; }
            if (!m2_last_.empty() && (nowq - m2_last_ns_) < 2000000000LL) ibgr = m2_last_;
            else { make_colorbar(cbar_, (float)sm_.timeSec()); ibgr = cbar_; }
        } else if (bi < 0) {
            return;
        }
        disp_cnt_++;   // 本 tick 真正刷新了一帧新帧(真实显示帧计数)
        ui_tick_++;
        const cv::Mat& fp = ibgr;

        // ---- 总控模式分流 ----
        if (mode_ == 0) {                                   // M1: 纯显示 2x2 拼图(窗口0直接是 1280x720)
            m1_->view()->setImage(mat2qimg(ibgr));
            frame_cnt_++;
            // 帧率读数(顶栏) —— M1 在此提前返回, 单独统计
            {
                const qint64 nowp = elapsed_.nsecsElapsed();
                if (fps_win_ns_ == 0) fps_win_ns_ = nowp;
                const double win = (nowp - fps_win_ns_) / 1e9;
                if (win >= 1.0) {
                    fps_disp_ = (float)(disp_cnt_ / win);
                    disp_cnt_    = 0;
                    fps_win_ns_  = nowp;
                    tick_ms_ = (float)(std::chrono::duration_cast<std::chrono::microseconds>(
                                   std::chrono::steady_clock::now() - tick_t0_).count() / 1000.0f);
                    refreshStatus();
                }
            }
            return;
        }
        if (mode_ == 2) {                                   // M3: 前视 640x360 / 后视小图(640x360)
            m3_fimg_ = mat2qimg(ibgr);
            if (rear_ok && !rearCopy.empty())
                m3_rimg_ = mat2qimg(rearCopy);
            else
                m3_rimg_ = m3_fimg_;
            m3_->front()->setImage(m3_fimg_);
            m3_->rear()->setImage(m3_rimg_);
        }

        // 下发检�?车道任务
        static int dc = 0;
        static bool rr_alt = false;
        dc++;
        {
            std::lock_guard<std::mutex> lk(g_det_mtx);
            if (!g_det_has_task && dc >= DETECT_INTERVAL)
            {
                if (mode_ == 2 && rear_ok) {              // 前后交替: 前=640x360, 后=小图640x360
                    rr_alt = !rr_alt;
                    if (rr_alt) { g_det_frame = rearCopy.clone(); g_det_task_rear = true;  }
                    else        { g_det_frame = fp.clone();       g_det_task_rear = false; }
                } else {
                    g_det_frame     = fp.clone();
                    g_det_task_rear = false;
                }
                g_det_has_task = true;
                g_det_cv.notify_one();
                dc = 0;
            }
        }
        static int lc = 0;
        if (g_lane_ready && ++lc >= LANE_INTERVAL)
        {
            lc = 0;
            std::lock_guard<std::mutex> lk(g_lane_mtx);
            if (!g_lane_has_task)
            {
                g_lane_frame = fp.clone();   // 前视全幅 1280x720
                g_lane_has_task = true;
                g_lane_cv.notify_one();
            }
        }

        // 限速牌任务 (高频): 与主检测同区域
        //   M3(前双目拼图) -> 右上角前视裁片; M2(普通单路视频) -> 整帧
        //   线程忙时不重置计数 -> 下一 tick 继续尝试 (尽快出结果, 不白等一整轮)
        static int sc = 0;
        if (g_sl_ready && mode_ != 0 && ++sc >= SL_INTERVAL)
        {
            std::lock_guard<std::mutex> lk(g_sl_mtx);
            if (!g_sl_has_task)
            {
                g_sl_frame = fp.clone();   // 前视全幅 1280x720
                g_sl_has_task = true;
                g_sl_cv.notify_one();
                sc = 0;                 // 只有真正入队才清零
            }
        }

        // 组装感知
        std::vector<Detection> dets;
        std::vector<cv::Point> fitL, fitR, outerL, outerR;
        int lt[2] = { LT_UNKNOWN, LT_UNKNOWN };
        bool has_lanes = false;
        {
            std::lock_guard<std::mutex> lk(g_result_mtx);
            dets = g_detections;
            fitL = g_lane_fit[0];
            fitR = g_lane_fit[1];
            outerL = g_lane_outer[0];
            outerR = g_lane_outer[1];
            lt[0] = g_lane_type[0];
            lt[1] = g_lane_type[1];
            has_lanes = (fitL.size() >= 2 && fitR.size() >= 2);
        }

        Percept p;
        std::vector<TlBox> tl_boxes;
        float self_cx = -1.0f;
        int band_src = 1;
        if (mode_ == 2) {
            // M3: 检测/车道在 640x360 裁剪帧上, 放大 2x 复用 M2 的 1280x720 归一化
            // (否则车道带/侵占/FCW/行人/侧方判定全部差 2 倍)
            for (auto& d : dets) {
                d.box.x *= 2; d.box.y *= 2; d.box.width *= 2; d.box.height *= 2;
            }
            for (auto& v : fitL)   { v.x *= 2; v.y *= 2; }
            for (auto& v : fitR)   { v.x *= 2; v.y *= 2; }
            for (auto& v : outerL) { v.x *= 2; v.y *= 2; }
            for (auto& v : outerR) { v.x *= 2; v.y *= 2; }
        }

        // ---- 障碍物 (第二模型): 640方图坐标 -> 当前模式检测空间 (与 COCO 框同机制) ----
        //   不做跨帧外推 (外推框与下个真实框对不上 -> 锯齿乱跳); 原始框直接映射;
        //   漏检间隔 < SL_OBS_TTL_MS 时保留上次框防闪断 (只冻结不移动)
        {
            std::lock_guard<std::mutex> lk(g_sl_obs_mtx);
            const long long dms = nowMs() - g_sl_obs_ms.load();
            int n = 0, best = 0;
            if (dms < SL_OBS_TTL_MS)
            {
                for (auto od : g_sl_obs)
                {
                    const float x = (float)od.box.x * 2.0f;            // 640方图 -> 720空间
                    const float y = ((float)od.box.y - 140.0f) * 2.0f; // letterbox 上边距 140
                    const float w = (float)od.box.width * 2.0f;
                    const float h = (float)od.box.height * 2.0f;
                    od.box = cv::Rect((int)x, (int)y, (int)w, (int)h);
                    dets.push_back(od);
                    n++;
                    best = std::max(best, (int)(od.conf * 100.0f));
                }
            }
            dbg_.sl_obs_n = n;          // 调试: SL 检出框数/最高置信度 (D 面板显示)
            dbg_.sl_obs_conf = best;
        }

        // ---- 融合抑制: 锥桶/水马已检出 -> 丢弃与其重叠的其他类检测 (人/车/自行车...) ----
        //   (COCO 通用模型会把锥桶误检成人/车 -> 走错预警分支; 14 类模型对锥桶是权威)
        {
            std::vector<BoxI> obs_r;
            for (const auto& d : dets)
                if (d.cat == CAT_OBSTACLE) obs_r.push_back(BoxI{ d.box.x, d.box.y, d.box.width, d.box.height });
            if (!obs_r.empty())
            {
                dets.erase(std::remove_if(dets.begin(), dets.end(),
                    [&](const Detection& d) {
                        if (d.cat == CAT_OBSTACLE) return false;
                        for (const auto& r : obs_r)
                            if (boxes_same_object(BoxI{ d.box.x, d.box.y, d.box.width, d.box.height }, r)) return true;
                        return false;
                    }), dets.end());
            }
        }

        build_percept(p, dets, fitL, fitR, outerL, outerR, lt, has_lanes, &band_src,
                      tl_boxes, self_cx, front_trk_, ped_trk_, obs_trk_,
                      sm_.thresh().obs_slow_bottom, dt);

        // 限速牌锁存: TTL 计时 + 注入 Percept (R 归正同时清锁存与超速)
        {
            std::lock_guard<std::mutex> lk(g_sl_mtx);
            g_sl_latch.tick(dt);
            if (it.reset_cmd) g_sl_latch.reset();
            p.speed_limit = g_sl_latch.value;
        }

        // 斑马线: 检出保鲜 + 距离 (状态机做世界位置跟踪与减速触发)
        p.zebra_present = (nowMs() - g_sl_zebra_ms.load() < SL_ZEBRA_TTL_MS);
        p.zebra_dist = g_sl_zebra_dist.load();

        // 按当前模拟车道选红绿灯 (lane1=最�?lane3=最�?lane2=距自车最�?
        int pick = -1;
        p.tl_color = select_tl_color(tl_boxes, last_lane_, self_cx, &pick);

        if (mode_ == 2) {
            // M3 后视预警(卡严防误报): 只认车辆 + "框高/框底(低于画面2/3)"双判据必须够近 + 连续 3 帧确认
            //   超时保护: 后视流断/任务停 >0.6s 时旧框不再参与, 防止闪红卡住不灭
            const bool rear_fresh = (nowMs() - g_rear_res_ms.load(std::memory_order_relaxed)) < 600;
            int cl = 0, cr = 0, cc = 0;
            if (rear_fresh) {
                std::lock_guard<std::mutex> lk(g_result_mtx);
                for (const auto& d : g_detections_rear) {
                    if (d.cat != CAT_MOTOR && d.cat != CAT_NONMOTOR) continue;
                    const float hh  = d.box.height / 360.0f;
                    const float bot = (d.box.y + d.box.height) / 360.0f;
                    if (hh < 0.22f || bot < 2.0f / 3.0f) continue;        // 不够近 -> 一律不报
                    const float u    = d.box.x + d.box.width * 0.5f;
                    const float Cc   = calib_.rear_cx + calib_.rear_slope * 0.5f;
                    const float latn = ((Cc - u) * calib_.rear_scale) / 320.0f;
                    if (latn < -0.38f)     ++cl;                          // 左后方
                    else if (latn > 0.38f) ++cr;                          // 右后方
                    else                   ++cc;                          // 正后方
                }
            }
            rear_side_cnt_[0] = cl ? std::min(rear_side_cnt_[0] + 1, 6) : 0;
            rear_side_cnt_[1] = cr ? std::min(rear_side_cnt_[1] + 1, 6) : 0;
            rear_close_cnt_   = cc ? std::min(rear_close_cnt_ + 1, 6) : 0;
            if (rear_side_cnt_[0] >= 3) p.side_veh[0] = true;    // 左后方有车 -> 禁变道(BSD)
            if (rear_side_cnt_[1] >= 3) p.side_veh[1] = true;    // 右后方有车 -> 禁变道
            rear_close_ = (rear_close_cnt_ >= 3);                // 正后方逼近 -> 只提示
        }

        p.tl_seen = !tl_boxes.empty();   // 本帧检出红绿灯框 (与画面"实线"一致; M3 禁变道用)
        const VehLink::Status vst = veh_.pollStatus();
        {
            const VehLink::Event vev = veh_.pollEvent();   // M0 0x82: 变道/路口完成
            if (vev.valid) sm_.on_lane_event(vev.event, vev.result, vev.lane_after);
        }
        const bool m0_disp = (mode_ == 2);                // M3 页面: 墙/红外显示
        const bool m0_act  = (mode_ == 2 && bev_on_);     // 仅 M3 3D: 报警/决策
        p.laser_obs = m0_act && m0_laser_obs(vst);        // 激光兜底 (<=0.40m)
        p.laser_evade = m0_act && m0_laser_evade(vst);    // 0.20~0.40m 允许变道
        p.ir_active = m0_act && (vst.l1_obj || vst.l2_obj); // 红外任一侧 (M3 3D): 3s 确认后停车
        p.laser_clear = m0_act && laser_clear_trigger(vst);   // >0.40m 或 超量程无目标(仍出数)
        Output o = sm_.tick(dt, p, it);
        apply_m0_status(vst, o, m0_disp, m0_act);         // 墙/红外: M3; 报警: 仅 3D
        // 斑马线播报 (用户定): 仅在真正开始减速 (S_ZEBRA) 时播一次; 单纯识别到不播。
        //   状态机带 4s 冷却 -> 同一次减速只播一次, 不会反复播报。
        {
            static bool zebra_ann_prev = false;
            const bool decel = (o.state == S_ZEBRA);
            if (decel && !zebra_ann_prev) voice_tap::say("ZEBRA");
            zebra_ann_prev = decel;
        }
        g_odo.store(g_odo.load() + o.speed / 3.6f * dt, std::memory_order_relaxed);  // 里程(动态推算用)
        o.rear_close = rear_close_;           // 后方车辆过近 (M3 后视) -> 各视图后方标红
        veh_.sendDecision(o, bev_on_);        // 决策串口 (M2/M3; 未配置 VEH_PORT 时空操作)
        last_lane_ = o.ego_lane;

        std::vector<DetBox> boxes;
        build_detboxes(dets, boxes);
        voice_tap::send(o, &p, &boxes, IMG_W);     // 语音旁路(此处框已是 1280x720 归一化坐标; 方向左/中/右靠它)
        // 高亮被选中观察的红绿灯
        if (pick >= 0)
        {
            for (auto& b : boxes)
            {
                if (b.cat == CAT_TRAFFIC_LIGHT &&
                    fabsf(b.x + b.w * 0.5f - tl_boxes[pick].cx) < 12.0f &&
                    fabsf(b.y + b.h * 0.5f - tl_boxes[pick].cy) < 12.0f)
                    b.tl_active = true;
            }
        }
        std::vector<std::vector<Pt2>> lanes;
        build_lane_pts(fitL, fitR, outerL, outerR, lanes);

        // 调试 HUD
        dbg_.visible = show_dbg_;
        dbg_.tl_boxes = tl_boxes;
        dbg_.tl_pick = pick;
        dbg_.tl_cand = o.tl_cand;
        dbg_.tl_cnt = o.tl_cnt;
        dbg_.tl_color = o.tl_color;
        dbg_.tl_need = o.tl_need;
        dbg_.obs_bottom = p.obs_bottom;
        dbg_.obs_H = p.obs_H;
        dbg_.obs_dhdt = p.obs_dhdt;
        dbg_.obs_has = (p.obs_H > 0.02f);
        dbg_.obs_level = o.obs_level;
        dbg_.front_dhdt = p.front_dhdt;
        dbg_.front_H = p.front_H;
        dbg_.front_bottom = p.front_bottom;
        dbg_.front_has = (p.front_H > 0.005f);
        dbg_.front_intrude = p.front_intrude;
        dbg_.front_strict = p.front_strict;
        dbg_.ped_dhdt = p.ped_dhdt;
        dbg_.ped_H = p.ped_H;
        dbg_.ped_bottom = p.ped_bottom;
        dbg_.ped_has = (p.ped_H > 0.02f);
        dbg_.side_veh[0] = p.side_veh[0];
        dbg_.side_veh[1] = p.side_veh[1];
        dbg_.lane_type[0] = p.lane_type[0];
        dbg_.lane_type[1] = p.lane_type[1];
        dbg_.lane_has = p.has_lanes;
        dbg_.ego_lane = last_lane_;
        dbg_.state = o.state;
        dbg_.sl_ms = g_sl_ms.load(std::memory_order_relaxed);
        dbg_.speed_limit = p.speed_limit;
        dbg_.sl_ready = g_sl_ready;
        dbg_.sl_cand  = g_sl_cand.load(std::memory_order_relaxed);
        dbg_.sl_cconf = g_sl_cconf.load(std::memory_order_relaxed);
        dbg_.sl_ch    = g_sl_ch.load(std::memory_order_relaxed);

        if (mode_ == 2) {
            bev_out_ = o;
            // 前/后视真实检测 (坐标已是各自 640x360 裁剪帧坐标)
            std::vector<Detection> fdets, rdets;
            {
                std::lock_guard<std::mutex> lk(g_result_mtx);
                fdets = g_detections;
                rdets = g_detections_rear;
            }
            // 底部屏蔽带(显示): 同上两条规则 -> 自车体特征框不画 (后视带不适用)
            fdets.erase(std::remove_if(fdets.begin(), fdets.end(),
                [](const Detection& d) {
                    if (d.box.y > 0.87f * 360.0f) return true;
                    return (d.box.y + d.box.height >= 358.0f) &&
                           (d.box.height <= 0.35f * 360.0f) &&
                           (d.box.width >= 0.30f * 640.0f);
                }), fdets.end());
            // 障碍物 (第二模型) 并入前视渲染检测: 720空间 -> 640x360 裁剪坐标
            //   (根因: 之前只并入本地 dets, M3/3D 用的 bev_fd_ 里没有障碍物 -> 无模型无推理框)
            {
                std::vector<BoxI> obs_r;
                for (const auto& d : dets)
                    if (d.cat == CAT_OBSTACLE)
                        obs_r.push_back(BoxI{ d.box.x / 2, d.box.y / 2, d.box.width / 2, d.box.height / 2 });
                if (!obs_r.empty())   // 融合抑制: M3 也丢弃与障碍物重叠的其他类检测
                {
                    fdets.erase(std::remove_if(fdets.begin(), fdets.end(),
                        [&](const Detection& d) {
                            for (const auto& r : obs_r)
                                if (boxes_same_object(BoxI{ d.box.x, d.box.y, d.box.width, d.box.height }, r)) return true;
                            return false;
                        }), fdets.end());
                }
                for (const auto& d : dets)
                {
                    if (d.cat != CAT_OBSTACLE) continue;
                    Detection dd = d;
                    dd.box.x /= 2; dd.box.y /= 2; dd.box.width /= 2; dd.box.height /= 2;
                    fdets.push_back(dd);
                }
            }
            build_detboxes(fdets, bev_fd_);
            build_detboxes(rdets, bev_rd_);
            bev_fl_.clear(); bev_rl_.clear();
            {   // 前视车道线(在 640x360 前视裁剪帧坐标) + 类型
                std::vector<cv::Point> fL, fR, oL, oR;
                {
                    std::lock_guard<std::mutex> lk(g_result_mtx);
                    fL = g_lane_fit[0]; fR = g_lane_fit[1];
                    oL = g_lane_outer[0]; oR = g_lane_outer[1];
                }
                build_lane_pts(fL, fR, oL, oR, bev_fl_);
                bev_lt_[0] = lt[0]; bev_lt_[1] = lt[1];
            }
            if (calib_on_) { bev_fimg_ = m3_fimg_; bev_rimg_ = m3_rimg_; }   // 仅标定页需要
            updateBevWidgets();
        } else {
            video_->setFrame(fp, bi >= 0);   // M2: 无新帧(掉帧保持)时跳过重算
        }

        // ---- 性能统计(1s 窗口): 真实帧率 + 传输出/吞吐/分阶段 ----
        FrameStats fs;
        if (src_ && src_->frameStats(fs))
        {
            dbg_.xfer_ms = fs.xfer_ms;
            dbg_.rd_ms   = fs.xfer_ms;   // 分阶段"读" = 拉一帧传输耗时
            dbg_.mbps    = fs.mbps;
            dbg_.cvt_ms  = fs.cvt_ms;
            cap_total_   = fs.frames;
        }
        dbg_.det_ms = g_det_ms.load(std::memory_order_relaxed);

        qint64 nowp = elapsed_.nsecsElapsed();
        if (fps_win_ns_ == 0) fps_win_ns_ = nowp;
        double win = (nowp - fps_win_ns_) / 1e9;
        if (win >= 1.0)
        {
            fps_disp_ = (float)(disp_cnt_ / win);
            if (cap_total_ >= cap_prev_) fps_cap_ = (float)((cap_total_ - cap_prev_) / win);
            cap_prev_ = cap_total_;
            dbg_.dropped = (cap_total_ > disp_total_) ? (cap_total_ - disp_total_) : 0;
            disp_total_ += disp_cnt_;
            disp_cnt_    = 0;
            fps_win_ns_  = nowp;
            tick_ms_ = (float)(std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now() - tick_t0_).count() / 1000.0f);
            refreshStatus();
            // [PACE] 显示节拍诊断: fps=显示帧率 tick=boardTick耗时 paint=重绘耗时
            {
                const float pm = g_paint_ms.load(std::memory_order_relaxed);
                fprintf(stderr, "[PACE] fps=%.1f tick=%.1fms paint=%.1fms cap=%.0f/s xfer=%.1fms\n",
                        fps_disp_, tick_ms_, pm, fps_cap_, dbg_.xfer_ms);
                FILE* pf = fopen("/tmp/adas_pace.log", "a");
                if (pf) {
                    fprintf(pf, "[PACE] fps=%.1f tick=%.1fms paint=%.1fms cap=%.0f/s xfer=%.1fms\n",
                            fps_disp_, tick_ms_, pm, fps_cap_, dbg_.xfer_ms);
                    fclose(pf);
                }
            }
        }
        dbg_.fps_disp = fps_disp_;
        dbg_.fps_cap  = fps_cap_;
        fps_ = fps_disp_;

        if (mode_ != 2) {
            auto rt0 = std::chrono::steady_clock::now();
            video_->setOverlay(o, boxes, lanes, lt, fps_, frame_cnt_, src_name_,
                               sm_.timeSec(), &dbg_);
            if ((ui_tick_ & 1) == 0)   // M2 座舱: 15fps(视频画面仍 30fps)
                cockpit_->setData(o, boxes, lanes, lt, fps_, frame_cnt_, src_name_,
                                  sm_.timeSec(), tl_boxes, pick, p.side_veh[0], p.side_veh[1]);
            dbg_.ren_ms = (float)(std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - rt0).count() / 1000.0f);
        }
        frame_cnt_++;
#else
        (void)dt; (void)it;
#endif
    }

    // 合成背景 (PC 无视频时)
    static void draw_bg(cv::Mat& m, float t)
    {
        m.create(IMG_H, IMG_W, CV_8UC3);
        const int W = m.cols, H = m.rows;
        for (int y = 0; y < 240; y++)
        {
            float k = y / 240.0f;
            uint8_t b = (uint8_t)(150 + 60 * k);
            uint8_t g = (uint8_t)(120 + 80 * k);
            uint8_t r = (uint8_t)(60 + 140 * k);
            cv::line(m, cv::Point(0, y), cv::Point(W - 1, y), cv::Scalar(b, g, r));
        }
        cv::rectangle(m, cv::Rect(0, 240, W, H - 240), cv::Scalar(80, 95, 75), -1);
        cv::Point road[4] = { { 400, H }, { 880, H }, { 660, 240 }, { 620, 240 } };
        cv::fillConvexPoly(m, road, 4, cv::Scalar(95, 95, 100));
        cv::line(m, cv::Point(400, H), cv::Point(620, 240), cv::Scalar(230, 230, 230), 3);
        cv::line(m, cv::Point(880, H), cv::Point(660, 240), cv::Scalar(230, 230, 230), 3);
        float off = fmodf(t * 160.0f, 44.0f);
        for (float y = 240.0f + off; y < H; y += 44.0f)
        {
            float d = std::min(y + 18.0f, (float)H);
            cv::line(m, cv::Point((int)(640.0f - 20.0f * (1.0f - (y - 240.0f) / (H - 240.0f))), (int)y),
                        cv::Point((int)(640.0f - 20.0f * (1.0f - (d - 240.0f) / (H - 240.0f))), (int)d),
                        cv::Scalar(235, 235, 235), 3);
        }
        cv::circle(m, cv::Point(1080, 90), 42, cv::Scalar(60, 200, 255), -1);
        cv::circle(m, cv::Point(1080, 90), 54, cv::Scalar(60, 200, 255), 2);
    }

private:
    bool sim_mode_;
    bool auto_mode_;
    std::string shots_dir_;
    int seconds_ = 0;

    VideoView* video_ = nullptr;
    CockpitWidget* cockpit_ = nullptr;

    // ---- 总控外壳 ----
    ui::TopBar*       bar_     = nullptr;
    QStackedWidget*   stack_   = nullptr;
    ui::M1Page*       m1_      = nullptr;
    QWidget*          m2_      = nullptr;
    ui::MonoPage*     m3_      = nullptr;
    ui::ChaseView*    chase_   = nullptr;
    ui::SweepOverlay* overlay_ = nullptr;
    int               mode_    = 1;        // 0=M1 1=M2 2=M3
    bool              bev_on_  = false;
    bool              auto_bev_ = false;   // 自测: 自动触发智驾启动
    bool              auto_calib_ = false; // 自测: 自动打开标定页
    bool              bev_triggered_ = false;

    // ---- 鸟瞰/标定 ----
    adas::BevCalib    calib_;
    ui::CalibPage*    calib_page_ = nullptr;
    bool              calib_on_   = false;
    adas::Output      bev_out_;
    std::vector<adas::DetBox>            bev_fd_, bev_rd_;
    std::vector<std::vector<adas::Pt2>>  bev_fl_, bev_rl_;
    int               bev_lt_[2] = { 0, 0 };   // 前视车道类型(虚线/实线)
    bool              rear_close_ = false;     // M3: 正后方逼近(提示用)
    int               rear_side_cnt_[2] = { 0, 0 };
    int               rear_close_cnt_ = 0;
    QImage            bev_fimg_, bev_rimg_;                 // 标定页用(仅打开标定时生成)
    QImage            m3_fimg_, m3_rimg_;                   // M3 前后视裁剪帧(每帧只转一次)
    int               ui_tick_ = 0;                         // UI 分频计数
    std::chrono::steady_clock::time_point tick_t0_;         // 本 tick 起点
    float             tick_ms_ = 0.0f;                      // 本 tick 处理耗时
    cv::Mat           cbar_;              // M2 彩条(无推流保底)
    cv::Mat           m2_last_;           // M2 最近一帧推流
    qint64            m2_last_ns_ = 0;

    // 顶栏状态: fps + 分阶段耗时
    void refreshStatus()
    {
        char b[200];
        snprintf(b, sizeof(b),
                 "● LINK OK   %.1f fps   |   检 %.0f ms  道 %.0f ms  帧 %.0f ms",
                 (double)(fps_disp_ + FPS_DISPLAY_OFFSET), (double)g_det_ms.load(std::memory_order_relaxed),
                 (double)g_lane_ms.load(std::memory_order_relaxed), (double)tick_ms_);
        bar_->setStatus(QString::fromUtf8(b));
    }

    void updateBevWidgets()
    {
        if (calib_on_) calib_ = calib_page_->calib();
        calib_.sanitize();                 // 兜底钳位: 防标定拖动到非法值
        const float t = (float)sm_.timeSec();
        chase_->setData(bev_out_, bev_fd_, bev_fl_, bev_rd_, bev_rl_, bev_lt_, calib_, t);
        if ((ui_tick_ & 1) == 0)   // 右列鸟瞰: 15fps(相机画面仍 30fps)
            m3_->bev()->setData(bev_out_, bev_fd_, bev_fl_, bev_rd_, bev_rl_, bev_lt_, calib_, t, 640, 360);
        m3_->front()->setInferOverlay(bev_fd_, bev_fl_, bev_lt_, m3_->chipFront()->on(), t);   // 推理叠加(默认关)
        m3_->rear()->setInferOverlay(bev_rd_,  {},       nullptr, m3_->chipRear()->on(),  t);
        {   // 右列报警横幅: 状态机报警 优先; 否则正后方逼近提示
            QString warn;
            if (bev_out_.alarm != AL_NONE) warn = QString::fromUtf8(alarm_text(bev_out_.alarm));
            else if (rear_close_)          warn = QStringLiteral("后方车辆逼近");
            m3_->bev()->setWarn(warn, t);
        }
        if (calib_on_) {
            calib_page_->setBevData(bev_out_, bev_fd_, bev_fl_, bev_rd_, bev_rl_, t, 640, 360);
            calib_page_->setImages(bev_fimg_, bev_rimg_);
        }
    }

    // M3: 把合成图各象限当"前/后视" (右上=cmos2 前视, 左下=cmos4 后视)
    void buildBevFromComposite(const cv::Mat& full, const std::vector<DetBox>& boxes)
    {
        (void)full; (void)boxes;
    }
    std::string       cur_spec_ = "pcie";
    QTimer* timer_ = nullptr;
    QElapsedTimer elapsed_;
    qint64 last_ = 0;

    StateMachine sm_;
    SimPerception sim_percep_;
    FrameSource* src_ = nullptr;
    FrameSource* bg_src_ = nullptr;
    adas::VehLink veh_;                    // 决策串口 (VEH_PORT 设置时才启用)
    const char* src_name_ = "UDP";

    std::thread cap_th_, det_th_, lane_th_, sl_th_;
    TargetTracker front_trk_, ped_trk_, obs_trk_;
    int last_lane_ = 2;      // 当前模拟车道 (供按车道选红绿灯)
    bool show_dbg_ = false;  // D 键调�?HUD
    bool shift_held_ = false; // Shift 按住=模拟油门 (超速演示)
    DebugHud dbg_;
    Pulse pulse_;
    int frame_cnt_ = 0;
    float fps_ = 0;
    // 真实帧率 / 性能统计
    float fps_disp_ = 0, fps_cap_ = 0;
    unsigned long long disp_cnt_ = 0, disp_total_ = 0, cap_total_ = 0, cap_prev_ = 0;
    qint64 fps_win_ns_ = 0;
};

//==============================================================================
// 语音服务自启: ./adas 直接运行 / 桌面图标 都会拉起 voice_service (失败静默)
//   禁用: ADAS_NO_VOICE=1 ; 自定义脚本: VOICE_RUN_SH=/path/run.sh
//==============================================================================
static void autostart_voice_service()
{
#ifdef __linux__
    if (getenv("ADAS_NO_VOICE")) return;
    const char* script = getenv("VOICE_RUN_SH");
    if (!script || !*script) script = "/userdata/voice/run.sh";
    if (access(script, F_OK) != 0) return;                      // 未部署语音包: 忽略
    // 注意: 必须用 '[v]oice_service.py' 正则写法 —— 普通写法会被 sh -c 自身命令行匹配到,
    // 导致永远误判"已在运行"而跳过启动 (system() 的经典自匹配坑)
    if (system("pgrep -f '[v]oice_service.py' >/dev/null 2>&1") == 0)
    {
        voice_tap::notify_boot();                               // 已在运行: 立即播报上线提示
        return;
    }
    std::string cmd = "nohup bash \"" + std::string(script) +
                      "\" >/dev/null 2>&1 &";
    int rc = system(cmd.c_str());
    (void)rc;
    fprintf(stderr, "[Voice] 已自动启动语音服务: %s\n", script);
#endif
}

//==============================================================================
// main
//==============================================================================
int main(int argc, char** argv)
{
#ifdef __linux__
    if (!getenv("ADAS_NOAFF")) nice(5);   // GUI: 让出优先权给采集
#endif
    autostart_voice_service();            // 语音服务自启(未部署/已运行/禁用时静默)
    ui::prepare_gl_defaults();          // -DADAS_GL 时设置 GLES 默认格式(CPU 版为空操作)
#ifdef ADAS_GL
    if (qgetenv("QT_QPA_PLATFORM") != QByteArray("eglfs"))
        fprintf(stderr, "[WARN] 这是 GPU 版(adas_gl): 请用 eglfs 运行(不要走 X11/桌面)!\n"
                        "       例: QT_QPA_PLATFORM=eglfs QT_QPA_EGLFS_INTEGRATION=eglfs_kms ./adas_gl --src pcie\n"
                        "       否则会退到 Mesa 软件 GL, 比 CPU 版还慢。\n");
#endif
    QApplication app(argc, argv);

    std::string src_spec = "pcie";   // 板端默认走 PCIe(FPGA); 需要网口推流用 --src udp
    std::string video_path;
    bool sim_mode = false, auto_mode = false;
    std::string shots_dir;
    std::string sign_model = "./yolo11n_adas14_640.rknn";
    int seconds = 0;

#ifdef HAS_RKNN
    sim_mode = false;   // 板端: �?rknn 感知
#else
    sim_mode = true;    // PC: SimPerception 自测
#endif

    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        if (a == "--src" && i + 1 < argc) src_spec = argv[++i];
        else if (a == "--video" && i + 1 < argc) video_path = argv[++i];
        else if (a == "--auto") auto_mode = true;
        else if (a == "--shots" && i + 1 < argc) shots_dir = argv[++i];
        else if (a == "--seconds" && i + 1 < argc) seconds = atoi(argv[++i]);
        else if (a == "--sign-model" && i + 1 < argc) sign_model = argv[++i];
        else if (a == "--veh" && i + 1 < argc) setenv("VEH_PORT", argv[++i], 1);   // 决策串口设备
    }

    if (!shots_dir.empty()) QDir().mkpath(QString::fromStdString(shots_dir));

    printf("=== ADAS UI (Qt) ===  sim=%d auto=%d src=%s\n", sim_mode ? 1 : 0,
           auto_mode ? 1 : 0, src_spec.c_str());

    MainWindow win(sim_mode, auto_mode, video_path, src_spec, shots_dir, seconds);
#ifdef HAS_RKNN
    if (!win.initBoard("./yolo11n_coco.rknn", "./ufldv2_culane_res18_320x1600.rknn", sign_model))
    {
        qWarning("board init fail");
        return -1;
    }
#endif
    if (const char* sz = getenv("ADAS_SIZE")) {          // 自测: 指定窗口尺寸 WxH
        int w = 0, h = 0;
        if (sscanf(sz, "%dx%d", &w, &h) == 2 && w > 320 && h > 240) win.resize(w, h);
        win.show();
    } else if (const char* mw = getenv("ADAS_MAXW")) {
        // 大屏降像素: ADAS_MAXW=1280 -> 窗口限制宽度并居中(渲染面积按 720p 算, 帧率与大屏无关)
        const int maxw = atoi(mw);
        int sw = 1920, sh = 1080;
        if (QScreen* sc = QGuiApplication::primaryScreen()) {
            sw = sc->geometry().width();
            sh = sc->geometry().height();
        }
        if (maxw > 320 && sw > maxw) {
            int w = maxw, h = (int)(maxw * 9.0 / 16.0);
            if (h > sh) { h = sh; w = (int)(sh * 16.0 / 9.0); }
            win.resize(w, h);
            win.show();
            const QRect g = win.geometry();
            win.move((sw - g.width()) / 2, (sh - g.height()) / 2);
            fprintf(stderr, "[PERF] ADAS_MAXW: 屏 %dx%d -> 窗口 %dx%d (渲染面积降 %.0f%%)\n",
                    sw, sh, w, h, 100.0 * (1.0 - (double)(w * h) / (sw * sh)));
        } else {
            win.showFullScreen();
        }
    } else {
        win.showFullScreen();
    }
    return app.exec();
}


