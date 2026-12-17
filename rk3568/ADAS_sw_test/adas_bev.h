//==============================================================================
// adas_bev.h : 全景鸟瞰(BEV)渲染 + 前后视相机标定参数
//------------------------------------------------------------------------------
// 坐标系: 车体地面系. X 向右, Y 向前, 原点=自车中心。
// 透视梯形模型(每相机一套独立参数, 便于手动把后视对到与前方一致):
//   图像行 v -> 深度 d(0=地平线远端,1=图像底/最近):
//       d = clamp((v - horizon*ih) / ((1-horizon)*ih))
//   "车辆中心线"的列 C(d) 随深度线性倾斜(修 yaw):  C(d)=cx + slope*(1-d)
//   横向偏移  lat = (u - C)  (前视)  /  (C - u)  (后视, 图像左右反向)
//   画布位置:  e=1-d (0=自车,1=最远)
//       y = 前:  gcy - e*front_h*front_reach     后: gcy + e*rear_h*rear_reach
//       x = gcx + lat * kx0 * (1+(far_k-1)*e)     (远处横向压缩)
//
// 后视(cmos4)偏左安装 -> rear_cx 通常 > 图宽/2; 标定页手动拖线对齐即可。
//==============================================================================
#ifndef ADAS_BEV_H
#define ADAS_BEV_H

#include "adas_canvas.h"
#include "adas_cockpit.h"     // DetBox
#include "adas_state.h"       // Output, Pt2
#include <vector>
#include <string>

namespace adas {

struct BevCalib {
    // 相机图统一到 640x360 的坐标。cx=图像底(最近处)"车辆中心线"列
    float front_cx      = 320.0f;   // 前视 cmos2 中心列
    float front_slope   = 0.0f;     // 前视中心线倾斜(像素, 正=远端向右)
    float front_scale   = 1.0f;     // 前视横向比例
    float front_horizon = 0.42f;    // 前视地平线(占图高比例) -> 俯仰
    float front_reach   = 1.0f;     // 前视纵向拉伸(远近比例)

    float rear_cx       = 400.0f;   // 后视 cmos4 中心列(偏左安装 -> 偏右)
    float rear_slope    = 0.0f;
    float rear_scale    = 1.0f;
    float rear_horizon  = 0.42f;
    float rear_reach    = 1.0f;

    // 距离尺度 (现场可调, 标定页/ini/环境变量均可改):
    //   距离 = dist_k * 画面高 / (框底行 - 地平线行)   <- 针孔模型
    //   真车记录仪 ~1.05 (约 1.2m 相机高); 遥控小车/沙盘也先用 1.05
    //   (沙盘会被当成 1:8 左右的等比模型显示, 与目标形体尺寸自洽; 觉得远近不对就调)
    //   dist_range: 俯视图/雾化显示的最远距离(米); 线性映射, 范围内目标均匀拉开
    //   默认 25 (沙盘按实际调 5~15, 大场景可调到 60)
    float dist_k        = 1.05f;
    float dist_range    = 25.0f;

    bool load(const std::string& path);
    bool save(const std::string& path) const;
    void sanitize();                 // 参数钳位(防除零/发散)
};

// 深度 d(0..1) 处的中心线列 (渲染与标定页画线共用)
float bev_center_u(const BevCalib& cal, bool rear, float d, float img_w);

// 全屏鸟瞰渲染 (Canvas=全屏; 传入视频像素坐标; 前后视各自 640x360 坐标系)
void render_bev(Canvas& c,
                const Output& o,
                const std::vector<DetBox>& front_dets,
                const std::vector<std::vector<Pt2>>& front_lanes,
                const std::vector<DetBox>& rear_dets,
                const std::vector<std::vector<Pt2>>& rear_lanes,
                const BevCalib& cal,
                float tsec,
                int img_w, int img_h);

// 前方透视迷你地图 + 自车下方"后方带" (M3 右列用; 独立实现, 不影响 M2 座舱小地图)
//   逻辑同 M2 座舱小地图: 固定 3 车道梯形 + 按"车道分区"放目标 + 顶部红绿灯
void render_map_fwd(Canvas& c,
                    const Output& o,
                    const std::vector<DetBox>& front_dets,
                    const std::vector<std::vector<Pt2>>& front_lanes,
                    const int lane_type[2],
                    const std::vector<DetBox>& rear_dets,
                    const BevCalib& cal,
                    float tsec,
                    int img_w, int img_h);

} // namespace adas

#endif // ADAS_BEV_H
