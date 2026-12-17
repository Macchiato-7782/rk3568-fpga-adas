//==============================================================================
// veh_link.h : 决策串口链路 (RK3568 -> MSPM0G3507 小车控制板)
//------------------------------------------------------------------------------
// 帧格式 (12 字节固定, v1.9):
//   [0] 0xAA  [1] 0x55          同步头
//   [2] SEQ                     序号 0..255 循环
//   [3] CMD   0x01              决策帧
//   [4] LEN   6                 负载长度
//   [5] state                   状态机状态 (DrvState); S_STOP(11) 线上发 10 (M0 暂停/续行)
//   [6] arrow                   行为箭头 (Arrow)
//   [7] light                   灯控位: b0 左转 b1 右转 b2 刹车
//   [8] alarm                   报警 (Alarm)
//   [9] lane                    自车车道 1..3
//   [10] flags                  b0 智驾使能 (1=可跑, 0=只亮灯); b1~b7 预留
//   [11] CRC8                   多项式 0x07, 覆盖字节 2..10
//
// 约定:
//   - "转向灯闪烁"由 M0 端产生 (1.5Hz); 本帧只发稳态命令 (左/右 为常 1)
//   - 智驾使能: M3 点"智驾启动"进 3D -> b0=1 (车可跑); 退出 3D -> b0=0 (停车)
//     其余模式(M1/M2/普通M3)恒为 0 -> 只做灯联动
//   - 50Hz 心跳 (20ms); 状态不变也持续发; 停车期间每帧 state=10 -> M0 暂停本次变道,
//     改发 1 后 300ms 续行, 完成发 0x82 事件
//   - 上行: 0x81 状态 (14B, 20Hz) + 0x82 事件 (14B, 变道/路口完成, 3 连发)
//   - 打开失败自动禁用 (仅打印一行警告), 不影响主程序任何功能
//   - 只在 M2/M3 模式调用 (M1 纯显示不发)
//==============================================================================
#ifndef ADAS_VEH_LINK_H
#define ADAS_VEH_LINK_H

#include "adas_state.h"
#include <cstdint>
#include <chrono>

namespace adas {

class VehLink {
public:
    ~VehLink();

    // 打开串口 (例: "/dev/ttyS3"); 失败返回 false 并禁用
    bool open(const char* dev, int baud = 115200);
    void close();
    bool ok() const { return fd_ >= 0; }

    // 每帧调用: 内部按 50Hz 节流, 灯/状态/使能变化立即补发 (仅 GUI 线程调用)
    //   autodrive = "智驾启动"已激活 (进 3D 视图)
    void sendDecision(const Output& o, bool autodrive = false);

    // 组帧 (静态, 便于自测/调试) -> 返回帧长(=12)
    static int buildFrame(uint8_t seq, const Output& o, bool autodrive, uint8_t* out);
    // CRC8 (poly 0x07, init 0x00)
    static uint8_t crc8(const uint8_t* d, int n);

    // ---- M0 上行状态帧 (CMD=0x81, 14 字节, 20Hz) ----
    //   dist(mm) + DIST_VALID + L1/L2 开关量红外 + LASER_HOLD/STREAMING
    struct Status {
        bool  valid = false;       // 500ms 内有有效上行帧 (否则 M0 掉线)
        int   dist_mm = -1;        // 激光测距 mm (-1=无效; 对应 DIST_VALID=0/0xFFFF)
        bool  l1_obj = false;      // 左开关量红外 (已 20ms 消抖)
        bool  l2_obj = false;      // 右开关量红外
        bool  laser_hold = false;  // M0 因激光保护正在停车 (dist<350mm 持续400ms)
        bool  streaming = false;   // 测距模块在出数
        int   adas_state = 0;      // M0 回显的 ADAS state
        unsigned uptime_s = 0;
        int   lose = 0;            // 累计丢帧 (SEQ 缺口)
        long long last_rx_ms = 0;
    };
    // 单帧解析 (静态, 供单测): f 指向 14 字节帧; 返回是否有效
    static bool parseFrame(const uint8_t* f, Status& out);
    // 非阻塞读空串口缓冲并解析/判超时; 返回最新状态快照
    Status pollStatus();

    // ---- M0 上行事件帧 (CMD=0x82, 14 字节, 事件触发连发 3 帧) ----
    //   event(1变道/2路口) dir(1左/2右) result(0 DONE/1 CAPPED/2 CANCEL/3 LINKLOSS)
    //   lane_after(1..3; 0未知) dur_ms
    struct Event {
        bool     valid = false;
        uint8_t  seq = 0;        // 事件序号 (独立于 0x81 的 SEQ), 同一事件 3 帧相同
        uint8_t  event = 0;      // 1=变道结束 2=路口转弯结束
        uint8_t  dir = 0;        // 1=左 2=右
        uint8_t  result = 0;     // 0 DONE / 1 CAPPED / 2 CANCEL / 3 LINKLOSS
        uint8_t  lane_after = 0; // 1..3; 0=未知 (路口/取消)
        uint16_t dur_ms = 0;
    };
    // 单帧解析 (静态, 供单测): f 指向 14 字节 0x82 帧
    static bool parseEvent(const uint8_t* f, Event& out);
    // 取最近一次未处理事件 (3 连发按 SEQ 去重); 无新事件时 valid=false
    Event pollEvent();

private:
    int fd_ = -1;
    uint8_t seq_ = 0;
    std::chrono::steady_clock::time_point last_tx_{};
    bool last_tx_valid_ = false;
    int last_light_ = -1, last_state_ = -1, last_arrow_ = -1, last_alarm_ = -1, last_lane_ = -1;
    int last_flags_ = -1;
    bool printed_first_ = false;   // 首帧打印(便于确认"确实发出去了")
    // 上行接收
    uint8_t rx_[128] = { 0 };
    int rx_n_ = 0;
    uint8_t last_seq_ = 0;
    bool has_last_seq_ = false;
    Status status_;
    // 事件接收 (0x82)
    Event   ev_;
    bool    ev_new_ = false;
    uint8_t last_ev_seq_ = 0;
    bool    has_ev_seq_ = false;
};

// 激光兜底触发: 有效且 <=0.40m -> 视觉障碍物通道 (报警/刹车)
inline bool laser_obs_trigger(const VehLink::Status& s)
{
    return s.valid && s.dist_mm > 0 && s.dist_mm <= 400;
}

// 变道窗口: 0.25m < d <= 0.40m; d <= 0.25m 只停车不变道
inline bool laser_evade_trigger(const VehLink::Status& s)
{
    return s.valid && s.dist_mm > 250 && s.dist_mm <= 400;
}

// 激光“已移开”: 有效 >0.40m; 或模块仍在出数(STREAMING)但测距无效(超量程/无目标)
//   (否则障碍物拿走、背景超出 4m 量程时 dist=0xFFFF, 会一直卡在停车)
inline bool laser_clear_trigger(const VehLink::Status& s)
{
    return s.valid && (s.dist_mm > 400 || (s.dist_mm < 0 && s.streaming));
}

} // namespace adas

#endif // ADAS_VEH_LINK_H
