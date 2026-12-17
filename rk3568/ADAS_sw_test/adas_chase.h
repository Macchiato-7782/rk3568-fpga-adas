//==============================================================================
// adas_chase.h : 第三人称"感知视图"(特斯拉式) —— 软件 3D, QPainter 手绘
//------------------------------------------------------------------------------
// 坐标: 车体地面系 X右正 / Y前正 / Z上, 单位米; 自车在原点。
// 投影: 相机在自车后上方(camH, 后 Y0 米), 朝前看:
//   yy = Y + Y0                       (距相机平面的纵深)
//   sx = cx + f*X/yy
//   sy = hz*H + f*camH/yy
// 目标: 每类一组"积木"盒(车身/座舱/轮/头...), 画家算法 + 平面着色 + 地面阴影。
// appear: 0..1 出场进度(自远而近落位, 逐物体延迟), 用于过渡收尾。
//==============================================================================
#ifndef ADAS_CHASE_H
#define ADAS_CHASE_H

#include "adas_canvas.h"
#include "adas_cockpit.h"
#include "adas_state.h"
#include "adas_bev.h"
#include <vector>

namespace adas {

void render_chase(Canvas& c,
                  const Output& o,
                  const std::vector<DetBox>& front_dets,
                  const std::vector<std::vector<Pt2>>& front_lanes,
                  const std::vector<DetBox>& rear_dets,
                  const std::vector<std::vector<Pt2>>& rear_lanes,
                  const int lane_type[2],      // 内左/内右车道线类型(虚线/实线)
                  const BevCalib& cal,
                  float tsec,
                  float appear,          // 0=未出场 1=完全落位
                  int img_w, int img_h);

} // namespace adas

#endif // ADAS_CHASE_H
