//==============================================================================
// adas_cockpit.h : 视频 HUD 叠加 + 虚拟座舱渲染 (纯绘制逻辑, 依赖 Canvas 抽象)
//==============================================================================
#ifndef ADAS_COCKPIT_H
#define ADAS_COCKPIT_H

#include "adas_canvas.h"
#include "adas_state.h"
#include <string>
#include <vector>

namespace adas {

// 屏幕显示 FPS 统一偏移(仅影响显示值; 内部统计/PACE 日志保持真实)
static constexpr float FPS_DISPLAY_OFFSET = 10.0f;

struct DetBox {
    float x = 0, y = 0, w = 0, h = 0;   // 视频坐标 (像素)
    int cat = 7;                        // 0机动 1非机动 2行人 3动物 4红绿灯 5停牌 6障碍 7其他
    int tl_state = 0;                   // 红绿灯: 0未知 1红 2绿 3黄
    float conf = 0.0f;
    bool tl_active = false;             // 是否被选中的"观察灯" (高亮指示系统在看哪个)
    int coco = -1;                      // COCO 类号 (板端才有; -1=模拟/未知) 供3D形体细分
    bool danger = false;                // 障碍物预警: 在自车道内且过近 (各视图标红用)
    std::string label;                  // 显示标签 (调用方按语言填好)
};

struct HudCfg {
    bool chinese = true;   // false -> 英文标签 (Cv 画布不支持中文)
};

// 调试 HUD 数据 (D 键开关, 现场定位用)
struct DebugHud {
    bool visible = false;
    std::vector<TlBox> tl_boxes;   // 每灯 HSV 计数
    int  tl_pick = -1;             // 被选中观察的灯
    int  tl_cand = 0;              // 多帧确认: 候选色
    int  tl_cnt = 0;               // 多帧确认: 候选已连续命中帧数
    int  tl_color = 0;             // 已确认色 (HUD 徽标同源)
    int  tl_need = 31;             // 确认所需帧数 (时间制换算)
    // 障碍物 (锥桶/水马) 链路: 与前车/行人同款显示
    float obs_bottom = 0, obs_H = 0, obs_dhdt = 0;
    bool  obs_has = false;
    int   obs_level = 0;           // 0=远 1=点刹 2=报警
    int   sl_obs_n = 0;            // SL 模型本帧检出框数 (锥桶/水马)
    int   sl_obs_conf = 0;         // SL 最高置信度 x100
    float front_dhdt = 0, front_H = 0, front_bottom = 0;
    float ped_dhdt = 0, ped_H = 0, ped_bottom = 0;
    bool front_has = false, ped_has = false;
    bool front_intrude = false;                    // 侵占自车道 (>=20% 框宽)
    bool front_strict = false;                     // 框中心在严格本车道内
    bool side_veh[2] = { false, false };   // 左/右邻车道有车
    int  lane_type[2] = { LT_UNKNOWN, LT_UNKNOWN };
    bool lane_has = false;
    int  band_src = 1;          // 0=车道带 1=中央兜底 (危险判定用)
    int  ego_lane = 2;
    DrvState state = S_DRIVE;

    // ---- 性能/传输出 (D 面板显示) ----
    float fps_disp = 0;        // 显示帧率(真正刷新的新帧/秒)
    float fps_cap  = 0;        // 采集帧率(从FPGA读到/秒)
    float xfer_ms  = 0;        // 传输一帧耗时(ms)
    float mbps     = 0;        // 链路吞吐(MB/s)
    float rd_ms    = 0;        // 分阶段: PCIe读
    float cvt_ms   = 0;        // 分阶段: 色彩转换
    float det_ms   = 0;        // 分阶段: YOLO+车道
    float ren_ms   = 0;        // 分阶段: Qt渲染
    unsigned long long dropped = 0;   // 丢帧数
    float sl_ms    = 0;        // 限速牌模型推理耗时(ms)
    int   speed_limit = 0;     // 限速锁存值 (0=无)
    bool  sl_ready = false;    // 限速牌模型是否加载成功
    int   sl_cand  = 0;        // 本次候选限速值 (0=无检出/太小)
    int   sl_cconf = 0;        // 候选置信度 ×100
    int   sl_ch    = 0;        // 候选框高 (1280 输入下的像素)
};

// 类别颜色 (与板端 CAT_COLORS 一致)
Color cat_color(int cat);
// 状态颜色
Color state_color(DrvState s);

// 限速牌图标 (视频HUD/座舱/鸟瞰/3D 共用): 白底圆 + 红环 + 黑数字
//   overspeed=true 时红环爆闪 + 外圈光晕脉冲 (tsec 为闪烁相位)
void draw_speed_sign(Canvas& c, float cx, float cy, float r, int limit,
                     bool overspeed, float tsec);

// 停车牌徽标 (视频HUD/座舱/鸟瞰/3D 共用): 红八边形 + 白边 + 白色 "STOP"
void draw_stop_sign(Canvas& c, float cx, float cy, float r);

// 视频区 HUD 叠加 (画布 = 视频尺寸); dbg 非空且 visible 时画调试面板
void render_video_hud(Canvas& c, const Output& o,
                      const std::vector<DetBox>& dets,
                      const std::vector<std::vector<Pt2>>& lanes,
                      int lane_type[2], float fps, int fc,
                      const char* source, const HudCfg& cfg, float tsec,
                      const DebugHud* dbg = nullptr);

// 虚拟座舱面板 (画布建议 1280x200)
// tsec: 时间(闪烁/动画); tl_boxes+tl_pick: 红绿灯进俯视地图
void render_cockpit(Canvas& c, const Output& o,
                    const std::vector<DetBox>& dets,
                    const std::vector<std::vector<Pt2>>& lanes,
                    int lane_type[2], float fps, int fc,
                    const char* source, const HudCfg& cfg, float tsec,
                    const std::vector<TlBox>& tl_boxes = {},
                    int tl_pick = -1,
                    bool side_l = false, bool side_r = false);

// 车道编号 1..3 -> 俯视小地图中心 x (y 处, 地图几何固定)
float lane_center_x(float y, int lane);

//------------------------------------------------------------------------------
// 红绿灯/斑马线活跃判定 (M3 右列 + 3D 车道线虚实共用):
//   已确认颜色 (o.tl_color, 自带 5s 锁存) 或 本帧检出红绿灯框
//   或 斑马线"真正开始减速"(S_ZEBRA) -> 车道线画实线; 否则默认虚线。
//   (用户定: 斑马线仅识别到不算, 必须实际减速才变实线)
//------------------------------------------------------------------------------
inline bool tl_active_of(const Output& o, const std::vector<DetBox>& dets)
{
    if (o.tl_color != TL_UNKNOWN) return true;
    if (o.state == S_ZEBRA) return true;              // 斑马线: 真正减速中 -> 实线
    for (const auto& d : dets)
        if (d.cat == 4) return true;
    return false;
}

} // namespace adas

#endif // ADAS_COCKPIT_H
