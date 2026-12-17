//==============================================================================
// adas_bev.cpp : 全景鸟瞰渲染实现 (前后视 + 透视梯形地面模型)
//==============================================================================
#include "adas_bev.h"
#include "adas_cockpit.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>

namespace adas {

//------------------------------------------------------------------------------
// 标定参数持久化 (简单 key=value 文本)
//------------------------------------------------------------------------------
bool BevCalib::load(const std::string& path)
{
    FILE* f = fopen(path.c_str(), "r");
    if (!f) return false;
    char key[64];
    float val;
    while (fscanf(f, "%63[^=]=%f\n", key, &val) == 2) {
        if      (!strcmp(key, "front_cx"))      front_cx = val;
        else if (!strcmp(key, "front_slope"))   front_slope = val;
        else if (!strcmp(key, "front_scale"))   front_scale = val;
        else if (!strcmp(key, "front_horizon")) front_horizon = val;
        else if (!strcmp(key, "front_reach"))   front_reach = val;
        else if (!strcmp(key, "rear_cx"))       rear_cx = val;
        else if (!strcmp(key, "rear_slope"))    rear_slope = val;
        else if (!strcmp(key, "rear_scale"))    rear_scale = val;
        else if (!strcmp(key, "rear_horizon"))  rear_horizon = val;
        else if (!strcmp(key, "rear_reach"))    rear_reach = val;
        else if (!strcmp(key, "dist_k"))        dist_k = val;
        else if (!strcmp(key, "dist_range"))    dist_range = val;
        else if (!strcmp(key, "horizon")) { front_horizon = val; rear_horizon = val; }  // 兼容旧键
    }
    fclose(f);
    // 环境变量覆盖 (PC 自测 / 现场快速改): ADAS_DIST_K / ADAS_DIST_RANGE
    if (const char* e = getenv("ADAS_DIST_K"))     dist_k = (float)atof(e);
    if (const char* e = getenv("ADAS_DIST_RANGE")) dist_range = (float)atof(e);
    sanitize();
    return true;
}

// 参数钳位: 防除零/发散 (标定页可随意拖动, 这里兜底)
void BevCalib::sanitize()
{
    auto cl = [](float& v, float lo, float hi) { if (v < lo) v = lo; else if (v > hi) v = hi; };
    cl(front_cx, 0.0f, 4096.0f);
    cl(rear_cx,  0.0f, 4096.0f);
    cl(front_slope, -2000.0f, 2000.0f);
    cl(rear_slope,  -2000.0f, 2000.0f);
    cl(front_scale,  0.1f,  10.0f);
    cl(rear_scale,   0.1f,  10.0f);
    cl(front_horizon, 0.05f, 0.90f);
    cl(rear_horizon,  0.05f, 0.90f);
    cl(front_reach,   0.20f, 4.0f);
    cl(rear_reach,    0.20f, 4.0f);
    cl(dist_k,        0.02f, 8.0f);      // 距离增益 (沙盘可小, 真车 ~1)
    cl(dist_range,    2.0f, 300.0f);     // 显示最远距离 m
}

bool BevCalib::save(const std::string& path) const
{
    FILE* f = fopen(path.c_str(), "w");
    if (!f) return false;
    fprintf(f, "front_cx=%.2f\n",      front_cx);
    fprintf(f, "front_slope=%.2f\n",   front_slope);
    fprintf(f, "front_scale=%.3f\n",   front_scale);
    fprintf(f, "front_horizon=%.3f\n", front_horizon);
    fprintf(f, "front_reach=%.3f\n",   front_reach);
    fprintf(f, "rear_cx=%.2f\n",       rear_cx);
    fprintf(f, "rear_slope=%.2f\n",    rear_slope);
    fprintf(f, "rear_scale=%.3f\n",    rear_scale);
    fprintf(f, "rear_horizon=%.3f\n",  rear_horizon);
    fprintf(f, "rear_reach=%.3f\n",    rear_reach);
    fprintf(f, "dist_k=%.3f\n",        dist_k);
    fprintf(f, "dist_range=%.1f\n",    dist_range);
    fclose(f);
    return true;
}

//------------------------------------------------------------------------------
// 深度 d(0=远/地平线, 1=近/图像底) 处的"车辆中心线"图像列
//------------------------------------------------------------------------------
float bev_center_u(const BevCalib& cal, bool rear, float d, float /*img_w*/)
{
    const float cx    = rear ? cal.rear_cx    : cal.front_cx;
    const float slope = rear ? cal.rear_slope : cal.front_slope;
    return cx + slope * (1.0f - d);
}

//------------------------------------------------------------------------------
namespace {

struct M2 { float x, y; };

// 图像点 -> 鸟瞰画布点
M2 bev_map(float u, float v,
           float cx_img, float slope, float scale, bool rear,
           float gcx, float gcy, float front_h, float rear_h,
           float horizon, float reach, int ih, float kx0, float far_k)
{
    if (ih < 8) ih = 360;
    if (horizon < 0.05f) horizon = 0.05f;
    else if (horizon > 0.90f) horizon = 0.90f;
    if (scale < 0.1f) scale = 0.1f;
    float d = (v - horizon * (float)ih) / ((1.0f - horizon) * (float)ih);
    if (d < 0) d = 0; else if (d > 1) d = 1;
    const float C = cx_img + slope * (1.0f - d);
    const float lat = (rear ? (C - u) : (u - C)) * scale;
    const float e = 1.0f - d;                       // 0=最近(自车) 1=最远
    const float kx = kx0 * (1.0f + (far_k - 1.0f) * e);
    M2 m;
    m.x = gcx + lat * kx;
    m.y = rear ? (gcy + e * rear_h * reach) : (gcy - e * front_h * reach);
    return m;
}

inline Color C_(int r, int g, int b, int a = 255) {
    return Color((uint8_t)r, (uint8_t)g, (uint8_t)b, (uint8_t)a);
}

} // namespace

//------------------------------------------------------------------------------
// 全屏鸟瞰渲染
//------------------------------------------------------------------------------
void render_bev(Canvas& c, const Output& o,
                const std::vector<DetBox>& front_dets,
                const std::vector<std::vector<Pt2>>& front_lanes,
                const std::vector<DetBox>& rear_dets,
                const std::vector<std::vector<Pt2>>& rear_lanes,
                const BevCalib& cal, float tsec, int img_w, int img_h)
{
    const int W = c.width(), H = c.height();
    const float gcx = W * 0.5f;
    const float gcy = H * 0.52f;                       // 自车位置
    const float front_h = gcy - H * 0.05f;             // 前半区高度
    const float rear_h  = H * 0.95f - gcy;             // 后半区高度
    const float kx0 = (W * 0.46f) / ((float)img_w * 0.5f);
    const float far_k = 0.34f;

    // ---- 背景 + 网格 ----
    c.fillRect(0, 0, (float)W, (float)H, C_(8, 13, 21));
    for (float x = 0; x <= W; x += 44) c.line(x, 0, x, (float)H, C_(24, 36, 52), 1);
    for (float y = 0; y <= H; y += 44) c.line(0, y, (float)W, y, C_(24, 36, 52), 1);

    // ---- 路面(前后两个透视梯形) ----
    const float nearHalf = W * 0.28f, farHalf = W * 0.28f * far_k;
    {
        std::vector<Pt2> road;
        road.push_back(Pt2(gcx - nearHalf, gcy));
        road.push_back(Pt2(gcx + nearHalf, gcy));
        road.push_back(Pt2(gcx + farHalf,  gcy - front_h));
        road.push_back(Pt2(gcx - farHalf,  gcy - front_h));
        c.fillPoly(road, C_(23, 34, 50, 210));
        // 路缘
        c.line(gcx - nearHalf, gcy, gcx - farHalf, gcy - front_h, C_(139, 152, 169, 160), 3);
        c.line(gcx + nearHalf, gcy, gcx + farHalf, gcy - front_h, C_(139, 152, 169, 160), 3);
    }
    {
        std::vector<Pt2> road;
        road.push_back(Pt2(gcx - nearHalf, gcy));
        road.push_back(Pt2(gcx + nearHalf, gcy));
        road.push_back(Pt2(gcx + farHalf,  gcy + rear_h));
        road.push_back(Pt2(gcx - farHalf,  gcy + rear_h));
        c.fillPoly(road, C_(21, 31, 46, 210));
        c.line(gcx - nearHalf, gcy, gcx - farHalf, gcy + rear_h, C_(139, 152, 169, 160), 3);
        c.line(gcx + nearHalf, gcy, gcx + farHalf, gcy + rear_h, C_(139, 152, 169, 160), 3);
    }

    // ---- 距离环 (0/10/20/30m 刻度环) ----
    for (int i = 1; i <= 3; ++i) {
        const float e = (float)i / 3.0f;
        Color rc = C_(34, 211, 238, (int)(52 - 12 * i));
        float yy = gcy - e * front_h;
        c.line(gcx - farHalf * (1.0f - 0.5f * e), yy, gcx + farHalf * (1.0f - 0.5f * e), yy, rc, 1);
        yy = gcy + e * rear_h;
        c.line(gcx - farHalf * (1.0f - 0.5f * e), yy, gcx + farHalf * (1.0f - 0.5f * e), yy, rc, 1);
    }

    // ---- 车道线 ----
    auto draw_lanes = [&](const std::vector<std::vector<Pt2>>& lanes, bool rear, Color col) {
        for (const auto& ln : lanes) {
            for (size_t i = 1; i < ln.size(); ++i) {
                M2 a = bev_map(ln[i - 1].x, ln[i - 1].y,
                               (rear ? cal.rear_cx : cal.front_cx),
                               (rear ? cal.rear_slope : cal.front_slope),
                               (rear ? cal.rear_scale : cal.front_scale), rear,
                               gcx, gcy, front_h, rear_h,
                               (rear ? cal.rear_horizon : cal.front_horizon),
                               (rear ? cal.rear_reach : cal.front_reach),
                               img_h, kx0, far_k);
                M2 b = bev_map(ln[i].x, ln[i].y,
                               (rear ? cal.rear_cx : cal.front_cx),
                               (rear ? cal.rear_slope : cal.front_slope),
                               (rear ? cal.rear_scale : cal.front_scale), rear,
                               gcx, gcy, front_h, rear_h,
                               (rear ? cal.rear_horizon : cal.front_horizon),
                               (rear ? cal.rear_reach : cal.front_reach),
                               img_h, kx0, far_k);
                c.line(a.x, a.y, b.x, b.y, col, 3);
            }
        }
    };
    draw_lanes(front_lanes, false, C_(52, 211, 153, 230));
    draw_lanes(rear_lanes,  true,  C_(56, 189, 248, 210));

    // ---- 斑马线 (随行驶距离逼近, 通过后消失; 近大远小) ----
    {
        static float s_za = 0.0f, s_zt = -1.0f;
        const float zdt = (s_zt >= 0.0f && tsec > s_zt) ? (tsec - s_zt) : (1.0f / 30.0f);
        s_zt = tsec;
        const float zdc = (zdt > 0.1f) ? 0.1f : zdt;
        const bool  zon = o.zebra && o.zebra_dist > -1.0f;
        s_za += ((zon ? 1.0f : 0.0f) - s_za) * (1.0f - expf(-zdc / 0.25f));
        if (zon && s_za > 0.02f) {
            const float dz  = std::max(o.zebra_dist, 0.5f);
            const float tzo = 1.0f - expf(-dz / (cal.dist_range * 0.22f));
            const float ez  = 0.06f + 0.94f * tzo;                 // 0=自车 1=最远
            const float yz  = gcy - ez * front_h * cal.front_reach;
            const float yz2 = yz + 20.0f;                          // 深度方向(近端)
            float ez2 = ez - 0.06f; if (ez2 < 0.0f) ez2 = 0.0f;    // 近端稍宽
            const float half  = nearHalf * (1.0f + (far_k - 1.0f) * ez);
            const float half2 = nearHalf * (1.0f + (far_k - 1.0f) * ez2);
            float fade = s_za;
            if (o.zebra_dist < 2.0f) fade *= std::max(0.0f, o.zebra_dist / 2.0f);
            for (int i = 0; i < 7; ++i) {
                const float t0 = (float)i / 7.0f, t1 = (float)(i + 1) / 7.0f;
                const float f0 = t0 + (t1 - t0) * 0.20f, f1 = t1 - (t1 - t0) * 0.20f;
                Color cc = C_(238, 243, 250);
                cc.a = (uint8_t)(225.0f * fade);
                std::vector<Pt2> q;
                q.push_back(Pt2(gcx + (f0 - 0.5f) * 2.0f * half,  yz));
                q.push_back(Pt2(gcx + (f1 - 0.5f) * 2.0f * half,  yz));
                q.push_back(Pt2(gcx + (f1 - 0.5f) * 2.0f * half2, yz2));
                q.push_back(Pt2(gcx + (f0 - 0.5f) * 2.0f * half2, yz2));
                c.fillPoly(q, cc);
            }
        }
    }

    // ---- 目标 (前=暖色 后=冷色; 危险/预警标红规则与 M2 一致) ----
    const bool flash = sinf(6.28318f * 2.0f * tsec) > 0.0f;
    const DangerMark dm = danger_mark_of(o.alarm, o.state, o.side_l, o.side_r, o.rear_close);
    auto pick_danger = [&](const std::vector<DetBox>& ds, int cat, bool inlane, int side) -> const DetBox* {
        const DetBox* best = nullptr; float bb = -1.0f;
        for (const auto& d : ds) {
            if (d.cat == 4) continue;
            if (cat >= 0 && d.cat != cat) continue;
            if (side != 0 && d.cat == 2) continue;
            const float u = d.x + d.w * 0.5f;
            if (inlane && fabsf(u - (float)img_w * 0.5f) > 0.23f * (float)img_w) continue;
            if (side == 1 && u > (float)img_w * 0.5f) continue;
            if (side == 2 && u < (float)img_w * 0.5f) continue;
            const float bot = d.y + d.h;
            if (bot > bb) { bb = bot; best = &d; }
        }
        return best;
    };
    const DetBox* mk_front = (dm.cat >= 0) ? pick_danger(front_dets, dm.cat, dm.inlane_only, 0) : nullptr;
    const DetBox* mk_sideL = dm.side_l ? pick_danger(front_dets, -1, false, 1) : nullptr;
    const DetBox* mk_sideR = dm.side_r ? pick_danger(front_dets, -1, false, 2) : nullptr;
    const DetBox* mk_rear  = dm.rear ? pick_danger(rear_dets, 0, false, 0) : nullptr;

    auto draw_dets = [&](const std::vector<DetBox>& ds, bool rear) {
        for (const auto& d : ds) {
            if (d.cat == 4 || d.cat == 3) continue;         // 灯/动物不画(简化)
            const float v = d.y + d.h;                       // 框底 = 接地点
            const float u = d.x + d.w * 0.5f;
            M2 m = bev_map(u, v, rear ? cal.rear_cx : cal.front_cx,
                           rear ? cal.rear_slope : cal.front_slope,
                           rear ? cal.rear_scale : cal.front_scale, rear,
                           gcx, gcy, front_h, rear_h,
                           (rear ? cal.rear_horizon : cal.front_horizon),
                           (rear ? cal.rear_reach : cal.front_reach),
                           img_h, kx0, far_k);
            // 纵向改用针孔距离 (与 M3 右列/3D 一致; 标定页调 dist_k 立刻生效)
            {
                const float hzo = rear ? cal.rear_horizon : cal.front_horizon;
                const float dyo = v - hzo * (float)img_h;
                float disto = (dyo > 0.5f) ? (cal.dist_k * (float)img_h) / dyo : cal.dist_range;
                if (disto < 0.3f) disto = 0.3f; else if (disto > cal.dist_range) disto = cal.dist_range;
                float tzo = disto / cal.dist_range;            // 线性: 范围内均匀展开
                if (tzo > 1.0f) tzo = 1.0f;
                m.y = rear ? (gcy + (0.06f + 0.94f * tzo) * rear_h * cal.rear_reach)
                           : (gcy - (0.06f + 0.94f * tzo) * front_h * cal.front_reach);
            }
            float sz = 0.6f + (d.h / (float)img_h) * 3.0f;
            if (sz < 0.6f) sz = 0.6f; else if (sz > 2.6f) sz = 2.6f;
            // 高亮: 障碍物预警闪红 / 报警级闪红 / 点刹&侧方常亮 / 后方过近闪红
            Color fill = rear ? C_(56, 189, 248) : C_(249, 115, 22);
            if (d.cat == 6 && d.coco == 11)      fill = C_(236, 122, 42);   // 锥桶橙
            else if (d.cat == 6 && d.coco == 12) fill = C_(206, 66, 58);    // 水马红
            if (d.danger)             fill = (o.alarm == AL_OBS) ? (flash ? C_(239, 68, 68) : C_(150, 30, 30))
                                                                   : C_(239, 68, 68);   // 点刹级: 常亮红
            else if (&d == mk_front)  fill = (dm.level == 2) ? (flash ? C_(239, 68, 68) : C_(153, 27, 27))
                                                             : C_(239, 68, 68);
            else if (&d == mk_sideL || &d == mk_sideR) fill = C_(239, 68, 68);
            else if (&d == mk_rear)   fill = flash ? C_(239, 68, 68) : C_(153, 27, 27);
            if (d.cat == 2) {                                // 行人: 圆
                c.fillCircle(m.x, m.y, 5.0f * sz, fill);
            } else if (d.cat == 6 && d.coco == 11) {         // 锥桶: 三角 + 反光带
                std::vector<Pt2> tri;
                tri.push_back(Pt2(m.x - 6 * sz, m.y + 1 * sz));
                tri.push_back(Pt2(m.x + 6 * sz, m.y + 1 * sz));
                tri.push_back(Pt2(m.x, m.y - 12 * sz));
                c.fillPoly(tri, fill);
                c.fillRRect(m.x - 3.4f * sz, m.y - 7.5f * sz, 6.8f * sz, 2.6f * sz, 1.0f, C_(240, 244, 248));
            } else if (d.cat == 6 && d.coco == 12) {         // 水马: 长条 + 白纹
                c.fillRRect(m.x - 8 * sz, m.y - 9 * sz, 16 * sz, 9 * sz, 2.0f, fill);
                c.fillRRect(m.x - 5.4f * sz, m.y - 8 * sz, 3.0f * sz, 5.6f * sz, 1.0f, C_(240, 244, 248));
                c.fillRRect(m.x + 2.4f * sz, m.y - 8 * sz, 3.0f * sz, 5.6f * sz, 1.0f, C_(240, 244, 248));
            } else {                                         // 车/障碍: 圆角块
                c.fillRRect(m.x - 6 * sz, m.y - 11 * sz, 12 * sz, 22 * sz, 3, fill);
            }
        }
    };
    draw_dets(front_dets, false);
    draw_dets(rear_dets,  true);

    // ---- 自车 ----
    c.fillCircle(gcx, gcy + 6, 30, C_(34, 211, 238, 34));
    c.fillRRect(gcx - 15, gcy - 26, 30, 52, 8, C_(232, 237, 244));
    c.fillRRect(gcx - 11, gcy - 18, 22, 14, 4, C_(15, 23, 42));
    c.fillRRect(gcx - 11, gcy + 4,  22, 14, 4, C_(15, 23, 42));

    // ---- 转向灯(自车左右) ----
    if (o.turn_sig[0]) c.fillCircle(gcx - 24, gcy - 22, 7, C_(255, 176, 32));
    if (o.turn_sig[1]) c.fillCircle(gcx + 24, gcy - 22, 7, C_(255, 176, 32));
    // 刹车灯(车尾=后侧)
    if (o.brake_light) c.fillRRect(gcx - 12, gcy + 22, 24, 5, 2, C_(255, 59, 48));

    // ---- 行为箭头(自车前方) ----
    if (o.arrow != AR_NONE) {
        float ax = gcx, ay = gcy - 46;
        std::vector<Pt2> tri;
        if (o.arrow == AR_STRAIGHT) {
            c.fillRRect(ax - 5, ay - 6, 10, 34, 3, C_(52, 211, 153));
            tri.push_back(Pt2(ax, ay - 20)); tri.push_back(Pt2(ax - 13, ay - 4)); tri.push_back(Pt2(ax + 13, ay - 4));
        } else if (o.arrow == AR_LEFT) {
            c.fillRRect(ax - 16, ay + 2, 30, 9, 3, C_(52, 211, 153));
            tri.push_back(Pt2(ax - 30, ay + 6)); tri.push_back(Pt2(ax - 14, ay - 6)); tri.push_back(Pt2(ax - 14, ay + 18));
        } else {
            c.fillRRect(ax - 14, ay + 2, 30, 9, 3, C_(52, 211, 153));
            tri.push_back(Pt2(ax + 30, ay + 6)); tri.push_back(Pt2(ax + 14, ay - 6)); tri.push_back(Pt2(ax + 14, ay + 18));
        }
        c.fillPoly(tri, C_(52, 211, 153));
    }

    // ---- 文案 ----
    c.textCenter(0, 10, (float)W, 30, "鸟瞰感知 · BIRD'S-EYE", 19.0f, C_(140, 244, 255), true);
    c.textCenter(0, (float)H * 0.052f, (float)W, 20, "前方 FRONT · cmos2", 12.0f, C_(112, 130, 152));
    c.textCenter(0, (float)H * 0.905f, (float)W, 20, "后方 REAR · cmos4", 12.0f, C_(112, 130, 152));

    // 状态/告警
    {
        const char* st = state_name(o.state);
        c.textCenter(0, (float)H * 0.935f, (float)W, 28, st, 20.0f,
                     o.state == S_DRIVE ? C_(52, 211, 153) : C_(245, 158, 11), true);
        if (o.alarm != AL_NONE)
            c.textCenter(0, (float)H * 0.968f, (float)W, 24, alarm_text(o.alarm), 17.0f, C_(239, 68, 68), true);
    }

    // ---- HUD 四角 ----
    const float L = 34, m = 8;
    Color hc = C_(34, 211, 238, 200);
    c.line(m, m, m + L, m, hc, 2);           c.line(m, m, m, m + L, hc, 2);
    c.line(W - m, m, W - m - L, m, hc, 2);   c.line(W - m, m, W - m, m + L, hc, 2);
    c.line(m, H - m, m + L, H - m, hc, 2);   c.line(m, H - m, m, H - m - L, hc, 2);
    c.line(W - m, H - m, W - m - L, H - m, hc, 2); c.line(W - m, H - m, W - m, H - m - L, hc, 2);
}

//------------------------------------------------------------------------------
// M3 右列: 前方透视迷你地图 + 自车下方"后方带" (单幅, 非两个梯形)
//   视角/观感参照 M2 座舱小地图(底宽顶窄透视), 但本函数独立实现, 不影响 M2
//------------------------------------------------------------------------------
namespace {
struct FM { float x, y; };

FM fmap(float u, float v, bool rear, const BevCalib& cal,
        float gcx, float egoY, float fH, float rH,
        int ih, float kx0, float farK)
{
    if (ih < 8) ih = 360;
    float hz = rear ? cal.rear_horizon : cal.front_horizon;
    if (hz < 0.05f) hz = 0.05f; else if (hz > 0.90f) hz = 0.90f;
    float d = (v - hz * (float)ih) / ((1.0f - hz) * (float)ih);
    if (d < 0) d = 0; else if (d > 1) d = 1;
    const float C = (rear ? cal.rear_cx : cal.front_cx) +
                    (rear ? cal.rear_slope : cal.front_slope) * (1.0f - d);
    const float lat = (rear ? (C - u) : (u - C)) *
                      (rear ? cal.rear_scale : cal.front_scale);
    const float e = 1.0f - d;                        // 0=自车处 1=最远
    const float kx = kx0 * (1.0f + (farK - 1.0f) * e);
    FM m;
    m.x = gcx + lat * kx;
    m.y = rear ? (egoY + e * rH) : (egoY - e * fH);
    return m;
}
} // namespace

void render_map_fwd(Canvas& c, const Output& o,
                    const std::vector<DetBox>& front_dets,
                    const std::vector<std::vector<Pt2>>& front_lanes,
                    const int lane_type[2],
                    const std::vector<DetBox>& rear_dets,
                    const BevCalib& cal, float tsec, int img_w, int img_h)
{
    if (img_w < 8) img_w = 640;
    if (img_h < 8) img_h = 360;
    const float W = (float)c.width(), H = (float)c.height();
    const float cx    = W * 0.5f;
    const float mapTY = H * 0.055f;                  // 最远端(顶)
    const float botY  = H * 0.985f;                  // 最近端(底)
    const float egoY  = H * 0.62f;                   // 自车: 中偏上
    const float mapH  = egoY - mapTY;                // 前方区高度
    const float rH    = botY - egoY;                 // 后方带高度
    const float nhw   = W * 0.40f;                   // 自车处半宽
    const float fhw   = W * 0.075f;                  // 最远处半宽
    const float bhw   = W * 0.50f;                   // 最近处半宽

    // 全幅线性透视: 整条路是"一个连续梯形"(底宽顶窄) -> 无折角/无接缝
    auto LX = [&](float y, float xb, float xt) {
        float k = (botY - y) / (botY - mapTY);
        if (k < 0) k = 0; else if (k > 1) k = 1;
        return xb + (xt - xb) * k;
    };
    // 3 车道: 4 条线(外左/内左/内右/外右)
    const float XLb = cx - bhw,          XLt = cx - fhw;
    const float ILb = cx - bhw * 0.34f,  ILt = cx - fhw * 0.32f;
    const float IRb = cx + bhw * 0.34f,  IRt = cx + fhw * 0.32f;
    const float XRb = cx + bhw,          XRt = cx + fhw;

    // 车道分区判定(用真实车道线; 检不到则回退中央带)
    auto zone_of = [&](float ux, float vy, float* tt) -> int {
        float vx[4];
        for (int i = 0; i < 4; ++i) {
            vx[i] = -1.0f;
            if (i < (int)front_lanes.size()) {
                const auto& pts = front_lanes[i];
                if (pts.size() >= 2) {
                    if (vy <= pts.front().y) vx[i] = pts.front().x;
                    else if (vy >= pts.back().y) vx[i] = pts.back().x;
                    else {
                        for (size_t j = 1; j < pts.size(); ++j)
                            if (vy <= pts[j].y) {
                                float dy = pts[j].y - pts[j - 1].y;
                                vx[i] = (dy <= 0.5f) ? pts[j].x
                                      : pts[j - 1].x + (pts[j].x - pts[j - 1].x) * (vy - pts[j - 1].y) / dy;
                                break;
                            }
                    }
                }
            }
        }
        return lane_zone_of(vx, ux, (float)img_w, tt);
    };
    auto mapx_zone = [&](int zone, float t, float y) {
        if (t < 0) t = 0; else if (t > 1) t = 1;
        const float el = LX(y, XLb, XLt), il = LX(y, ILb, ILt);
        const float ir = LX(y, IRb, IRt), er = LX(y, XRb, XRt);
        if (zone <= 0) return el - nhw * 0.09f;
        if (zone == 1) return el + (il - el) * t;
        if (zone == 2) return il + (ir - il) * t;
        if (zone == 3) return ir + (er - ir) * t;
        return er + nhw * 0.09f;
    };

    // ---- 背景 ----
    c.fillRect(0, 0, W, H, C_(8, 13, 21));
    for (float x = 0; x <= W; x += 34) c.line(x, 0, x, H, C_(22, 34, 50, 55), 1);
    for (float y = 0; y <= H; y += 34) c.line(0, y, W, y, C_(22, 34, 50, 55), 1);

    // ---- 视角居中 (以自车为主视角): 地图整体横移, 自车恒在画面中心 ----
    //   自车动画 x (与自车绘制同源): 0.18s 时间常数收敛到目标车道中心
    static float s_ex = -1.0f, s_lane_t = -1.0f;
    const float ego_tgt = (o.ego_lane <= 1) ? (LX(egoY, XLb, XLt) + LX(egoY, ILb, ILt)) * 0.5f
                         : (o.ego_lane >= 3) ? (LX(egoY, IRb, IRt) + LX(egoY, XRb, XRt)) * 0.5f
                                             : (LX(egoY, ILb, ILt) + LX(egoY, IRb, IRt)) * 0.5f;
    float ego_ldt = (s_lane_t >= 0.0f && tsec > s_lane_t) ? (tsec - s_lane_t) : (1.0f / 30.0f);
    if (ego_ldt > 0.1f) ego_ldt = 0.1f;
    s_lane_t = tsec;
    if (s_ex < 0.0f) s_ex = ego_tgt;
    else             s_ex += (ego_tgt - s_ex) * (1.0f - expf(-ego_ldt / 0.18f));   // 按时间收敛(与帧率无关)
    const float ego_x = s_ex;
    // ★ 目标/灯位"自车相对"定位 (修"设定1车道, 正前方物体画到中间车道"):
    //   摄像头装在车上 -> 画面中心 = 自车正前方, 物体横向应以自车所在车道为基准
    const float hw_ego    = (LX(egoY, XRb, XRt) - LX(egoY, XLb, XLt)) * 0.5f;
    const float ego_ratio = (hw_ego > 1.0f) ? (ego_x - cx) / hw_ego : 0.0f;
    c.push();
    c.translate(-(ego_x - cx), 0.0f);   // 自车恒居中: 地图反向平移

    // ---- 整条 3 车道路面(一个连续梯形) ----
    {
        std::vector<Pt2> road;
        road.push_back(Pt2(LX(botY, XLb, XLt), botY));
        road.push_back(Pt2(LX(botY, XRb, XRt), botY));
        road.push_back(Pt2(LX(mapTY, XRb, XRt), mapTY));
        road.push_back(Pt2(LX(mapTY, XLb, XLt), mapTY));
        c.fillPoly(road, C_(23, 34, 50, 220));
    }
    // ---- 车道线(外灰; 内线: 默认虚线绿, 检测到红绿灯 -> 实线红并锁存 5s) —— 贯穿全程 ----
    const bool tl_solid = tl_active_of(o, front_dets);
    {
        auto lane_line = [&](float xb, float xt, bool dashed, Color col) {
            Pt2 prev;
            for (int i = 0; i <= 26; ++i) {
                const float k = (float)i / 26.0f;
                const float y = botY - k * (botY - mapTY);
                Pt2 p(LX(y, xb, xt), y);
                if (i > 0 && !(dashed && (i % 2 == 0))) {
                    Color cc = col;
                    cc.a = (uint8_t)(col.a * (0.55f + 0.45f * (1.0f - k)));
                    c.line(prev.x, prev.y, p.x, p.y, cc, dashed ? 2.2f : 2.6f);
                }
                prev = p;
            }
        };
        lane_line(XLb, XLt, false, C_(120, 145, 170, 200));
        lane_line(XRb, XRt, false, C_(120, 145, 170, 200));
        const Color inner = tl_solid ? C_(239, 99, 99, 230) : C_(52, 211, 153, 230);
        lane_line(ILb, ILt, !tl_solid, inner);
        lane_line(IRb, IRt, !tl_solid, inner);
    }
    // ---- 距离刻度 ----
    for (int i = 1; i <= 3; ++i) {
        const float e = (float)i / 3.6f;
        const float yy = egoY - e * mapH;
        const float hw = LX(yy, XLb, XLt) - cx;
        c.line(cx - hw, yy, cx + hw, yy, C_(34, 211, 238, (int)(40 - 8 * i)), 1);
    }

    // ---- 激光/红外感知墙 (M3 右列简化版; 有墙无波, 左右墙固定在自车两侧) ----
    {
        const bool lOk   = o.laser_ok && o.laser_dist >= 0.0f;
        const bool fWall = lOk && o.laser_dist <= 1.2f;
        const bool irL   = o.ir_side[0], irR = o.ir_side[1];
        if (fWall || irL || irR)
        {
            if (fWall)
            {
                const float u  = std::min(1.0f, std::max(0.0f, o.laser_dist) / 1.2f);
                const float yw = egoY - (0.08f + 0.52f * u) * mapH;      // 近 -> 远 (远端仍可见)
                const float hw = std::max(12.0f,
                    (LX(yw, IRb, IRt) - LX(yw, ILb, ILt)) * 0.5f);       // 自车道半宽 (最小可见)
                const Color wc = (o.laser_dist <= 0.20f) ? C_(239, 68, 68, 225)
                               : (o.laser_dist <= 0.40f) ? C_(250, 204, 21, 225)
                               : C_(120, 220, 255, 180);
                const float zw = hw * 0.55f;                             // 中间墙: 窄于整条路
                std::vector<Pt2> zq;
                zq.push_back(Pt2(ego_x - zw, yw));
                zq.push_back(Pt2(ego_x + zw, yw));
                zq.push_back(Pt2(ego_x + zw, egoY - 20.0f));
                zq.push_back(Pt2(ego_x - zw, egoY - 20.0f));
                Color zc = wc; zc.a = 26;                                // 危险带淡填充
                c.fillPoly(zq, zc);
                c.fillRRect(ego_x - zw, yw - 3.0f, zw * 2.0f, 6.0f, 2.0f, wc);
            }
            const float laneHalfPx = (LX(egoY, IRb, IRt) - LX(egoY, ILb, ILt)) * 0.5f;
            const float sidePx = laneHalfPx / 1.75f;                     // 1m -> px (自车处)
            const float y0 = egoY - 18.0f, y1 = egoY + 20.0f;
            for (int sgn = -1; sgn <= 1; sgn += 2)
            {
                const bool ir = (sgn < 0) ? irL : irR;
                if (!ir) continue;                                   // 只有红外触发才画那侧
                const float x = ego_x + (float)sgn * 1.72f * sidePx;
                c.fillRRect(x - 1.5f, y0, 3.0f, y1 - y0, 1.0f, C_(239, 68, 68, 225));
            }
        }
    }

    // ---- 斑马线 (随行驶距离逼近, 通过后消失) ----
    {
        static float s_za = 0.0f, s_zt = -1.0f;
        const float zdt = (s_zt >= 0.0f && tsec > s_zt) ? (tsec - s_zt) : (1.0f / 30.0f);
        s_zt = tsec;
        const float zdc = (zdt > 0.1f) ? 0.1f : zdt;
        const bool  zon = o.zebra && o.zebra_dist > -1.0f;
        s_za += ((zon ? 1.0f : 0.0f) - s_za) * (1.0f - expf(-zdc / 0.25f));
        if (zon && s_za > 0.02f) {
            const float dz  = std::max(o.zebra_dist, 0.5f);
            const float tz  = 1.0f - expf(-dz / (cal.dist_range * 0.22f));   // 0=最近 1=最远
            const float yz  = mapTY + mapH * (0.92f - 0.88f * tz);
            const float yz2 = yz + 24.0f;                                    // 深度方向(沿行驶方向)
            float fade = s_za;
            if (o.zebra_dist < 2.0f) fade *= std::max(0.0f, o.zebra_dist / 2.0f);
            const float l1 = LX(yz,  XLb, XLt), r1 = LX(yz,  XRb, XRt);
            const float l2 = LX(yz2, XLb, XLt), r2 = LX(yz2, XRb, XRt);
            const int NB = 7;
            for (int i = 0; i < NB; ++i) {
                const float t0 = (float)i / NB, t1 = (float)(i + 1) / NB;
                const float f0 = t0 + (t1 - t0) * 0.22f, f1 = t1 - (t1 - t0) * 0.22f;
                Color cc = C_(238, 243, 250);
                cc.a = (uint8_t)(235.0f * fade);
                std::vector<Pt2> q;
                q.push_back(Pt2(l1 + f0 * (r1 - l1), yz));
                q.push_back(Pt2(l1 + f1 * (r1 - l1), yz));
                q.push_back(Pt2(l2 + f1 * (r2 - l2), yz2));
                q.push_back(Pt2(l2 + f0 * (r2 - l2), yz2));
                c.fillPoly(q, cc);
            }
        }
    }

    // ---- 目标: 用标定参数定位(改 C 里的参数立刻生效); 标红规则与 M2 一致 ----
    const bool flash = sinf(6.28318f * 2.0f * tsec) > 0.0f;
    const DangerMark dm = danger_mark_of(o.alarm, o.state, o.side_l, o.side_r, o.rear_close);
    auto pick_f = [&](const std::vector<DetBox>& ds, int cat, bool inlane, int side) -> const DetBox* {
        const DetBox* best = nullptr; float bb = -1.0f;
        for (const auto& d : ds) {
            if (d.cat == 4) continue;
            if (cat >= 0 && d.cat != cat) continue;
            if (side != 0 && d.cat == 2) continue;
            const float u = d.x + d.w * 0.5f;
            if (inlane && fabsf(u - (float)img_w * 0.5f) > 0.23f * (float)img_w) continue;
            if (side == 1 && u > (float)img_w * 0.5f) continue;
            if (side == 2 && u < (float)img_w * 0.5f) continue;
            const float bot = d.y + d.h;
            if (bot > bb) { bb = bot; best = &d; }
        }
        return best;
    };
    const DetBox* mk_front = (dm.cat >= 0) ? pick_f(front_dets, dm.cat, dm.inlane_only, 0) : nullptr;
    const DetBox* mk_sideL = dm.side_l ? pick_f(front_dets, -1, false, 1) : nullptr;
    const DetBox* mk_sideR = dm.side_r ? pick_f(front_dets, -1, false, 2) : nullptr;
    const DetBox* mk_rear  = dm.rear ? pick_f(rear_dets, 0, false, 0) : nullptr;
    auto mark_col = [&](const DetBox* d, const Color& normal) -> Color {
        if (d == mk_front)
            return (dm.level == 2) ? (flash ? C_(239, 68, 68) : C_(150, 30, 30)) : C_(239, 68, 68);
        if (d == mk_sideL || d == mk_sideR) return C_(239, 68, 68);
        if (d == mk_rear)  return flash ? C_(239, 68, 68) : C_(150, 30, 30);
        return normal;
    };
    for (const auto& d : front_dets) {
        if (d.cat == 4) continue;                       // 红绿灯另画(顶部)
        const float ux = d.x + d.w * 0.5f;
        const float vy = d.y + d.h;
        float hzf = cal.front_horizon;
        if (hzf < 0.05f) hzf = 0.05f; else if (hzf > 0.90f) hzf = 0.90f;
        float dd = (vy - hzf * img_h) / ((1.0f - hzf) * (float)img_h);
        if (dd < 0) dd = 0; else if (dd > 1) dd = 1;
        const float Cc  = cal.front_cx + cal.front_slope * (1.0f - dd);
        const float lat = (ux - Cc) * cal.front_scale;
        const float latn = lat / ((float)img_w * 0.5f);          // -1..1
        // 纵向: 针孔距离 -> 透视曲线(与斑马线同一原理: 近处拉开/远处压缩; dist_k/dist_range 现场可调)
        const float dyv = vy - hzf * (float)img_h;
        float dist = (dyv > 0.5f) ? (cal.dist_k * (float)img_h) / dyv : cal.dist_range;
        if (dist < 0.3f) dist = 0.3f; else if (dist > cal.dist_range) dist = cal.dist_range;
        float tz = 1.0f - expf(-dist / (cal.dist_range * 0.22f));   // 透视: 0=最近 1=最远
        if (tz > 1.0f) tz = 1.0f;
        float my = mapTY + mapH * (0.92f - 0.88f * tz);
        // 视觉-激光融合: 自车道中心的目标 + 激光有物 (<=1.5m) -> 贴在感知墙前 (同一 y)
        if (o.laser_ok && o.laser_dist > 0.0f && o.laser_dist <= 1.2f &&
            fabsf(ux - (float)img_w * 0.5f) < 0.12f * (float)img_w)
        {
            const float uu = std::min(1.0f, std::max(0.0f, o.laser_dist) / 1.2f);
            my = egoY - (0.08f + 0.52f * uu) * mapH;
        }
        const float hw = (LX(my, XRb, XRt) - LX(my, XLb, XLt)) * 0.5f;   // 该深度路面半宽(正)
        const float mx = cx + (ego_ratio + latn) * hw;                   // 自车相对: 正前方(latn=0)落在自车车道
        float sz = 1.9f - 1.35f * tz;                            // 图标大小随距离(近大远小)
        if (sz < 0.55f) sz = 0.55f; else if (sz > 2.0f) sz = 2.0f;
        Color base = (d.cat == 5) ? C_(214, 78, 70)
                   : (d.cat == 2) ? C_(60, 214, 170)
                   : (d.cat == 1) ? C_(245, 176, 40)
                   : (d.cat == 6 && d.coco == 11) ? C_(236, 122, 42)    // 锥桶橙
                   : (d.cat == 6 && d.coco == 12) ? C_(206, 66, 58)     // 水马红
                   : C_(232, 150, 60);
        Color col = mark_col(&d, base);
        if (d.danger) col = (o.alarm == AL_OBS) ? (flash ? C_(239, 68, 68) : C_(150, 30, 30))
                                                : C_(239, 68, 68);   // 点刹级: 常亮红
        if (d.cat == 5) {
            c.fillRRect(mx - 5 * sz, my - 11 * sz, 10 * sz, 10 * sz, 2, col);
        } else if (d.cat == 2) {
            c.fillCircle(mx, my - 4 * sz, 4.5f * sz, col);
        } else if (d.cat == 1) {
            c.fillRRect(mx - 2.2f * sz, my - 9 * sz, 4.4f * sz, 9 * sz, 2, col);
        } else if (d.cat == 6 && d.coco == 11) {              // 锥桶: 底座 + 梯形锥身 + 双反光带
            const float sz2 = (sz < 0.95f) ? 0.95f : sz;      // 最小尺寸(远处也看得清)
            const float bw = 12.5f * sz2, bh = 18.0f * sz2;
            c.fillRRect(mx - bw * 0.62f, my + 0.3f * sz, bw * 1.24f, 1.6f * sz, 1.0f, C_(52, 58, 70));
            std::vector<Pt2> tri;
            tri.push_back(Pt2(mx - bw * 0.52f, my + 0.5f * sz));
            tri.push_back(Pt2(mx + bw * 0.52f, my + 0.5f * sz));
            tri.push_back(Pt2(mx + bw * 0.10f, my - bh * 0.86f));
            tri.push_back(Pt2(mx - bw * 0.10f, my - bh * 0.86f));
            c.fillPoly(tri, col);
            for (int b = 0; b < 2; ++b) {
                const float t0 = 0.30f + b * 0.26f, t1 = t0 + 0.14f;
                const float w0 = bw * (1.0f - t0) * 0.52f, w1 = bw * (1.0f - t1) * 0.52f;
                std::vector<Pt2> bd;
                bd.push_back(Pt2(mx - w0, my + 0.5f * sz - bh * t0));
                bd.push_back(Pt2(mx + w0, my + 0.5f * sz - bh * t0));
                bd.push_back(Pt2(mx + w1, my + 0.5f * sz - bh * t1));
                bd.push_back(Pt2(mx - w1, my + 0.5f * sz - bh * t1));
                c.fillPoly(bd, C_(242, 246, 250));
            }
            c.fillRRect(mx - bw * 0.10f, my - bh * 0.88f, bw * 0.20f, 1.0f * sz, 0.6f, C_(242, 246, 250));
        } else if (d.cat == 6 && d.coco == 12) {              // 水马: 顶部高光 + 白纹 + 脚座
            const float sz2 = (sz < 0.95f) ? 0.95f : sz;      // 最小尺寸
            const float bw = 23.0f * sz2, bh = 12.0f * sz2;
            c.fillRRect(mx - bw * 0.5f, my - bh, bw, bh, 1.6f, col);
            c.fillRRect(mx - bw * 0.5f, my - bh, bw, 1.3f * sz, 1.0f, C_(245, 248, 252));
            c.fillRRect(mx - bw * 0.34f, my - bh * 0.86f, bw * 0.16f, bh * 0.62f, 0.8f, C_(242, 246, 250));
            c.fillRRect(mx + bw * 0.18f, my - bh * 0.86f, bw * 0.16f, bh * 0.62f, 0.8f, C_(242, 246, 250));
            c.fillRRect(mx - bw * 0.60f, my - 1.0f * sz, bw * 0.22f, 1.1f * sz, 0.6f, C_(52, 58, 70));
            c.fillRRect(mx + bw * 0.38f, my - 1.0f * sz, bw * 0.22f, 1.1f * sz, 0.6f, C_(52, 58, 70));
        } else {
            c.fillRRect(mx - 6 * sz, my - 15 * sz, 12 * sz, 15 * sz, 3, col);
        }
    }
    // ---- 后方带目标(同样用标定: rear_cx/slope/scale/horizon) ----
    for (const auto& d : rear_dets) {
        const float u = d.x + d.w * 0.5f;
        const float v = d.y + d.h;
        float hzr = cal.rear_horizon;
        if (hzr < 0.05f) hzr = 0.05f; else if (hzr > 0.90f) hzr = 0.90f;
        float dd = (v - hzr * img_h) / ((1.0f - hzr) * (float)img_h);
        if (dd < 0) dd = 0; else if (dd > 1) dd = 1;
        const float Cc   = cal.rear_cx + cal.rear_slope * (1.0f - dd);
        const float lat  = (Cc - u) * cal.rear_scale;            // 后视: 图像左右反向
        const float latn = lat / ((float)img_w * 0.5f);
        const float mx = ego_x + latn * nhw * 1.02f;             // 自车相对: 正后方(latn=0)落在自车车道
        // 后方: 针孔距离 -> 透视曲线(与斑马线同一原理); 近的贴自车下方, 远的往底
        const float dyv = v - hzr * (float)img_h;
        float dist = (dyv > 0.5f) ? (cal.dist_k * (float)img_h) / dyv : cal.dist_range;
        if (dist < 0.3f) dist = 0.3f; else if (dist > cal.dist_range) dist = cal.dist_range;
        float tz = 1.0f - expf(-dist / (cal.dist_range * 0.22f));   // 透视: 0=最近 1=最远
        if (tz > 1.0f) tz = 1.0f;
        const float my = egoY + rH * (0.12f + 0.88f * tz);
        float sz = 0.5f + (d.h / (float)img_h) * 2.0f;           // 大小保持按框高 (后区不做大小透视)
        if (sz < 0.5f) sz = 0.5f; else if (sz > 1.8f) sz = 1.8f;
        Color fc = mark_col(&d, (d.cat == 2) ? C_(60, 214, 170) : C_(96, 170, 220));
        if (d.cat == 2) c.fillCircle(mx, my - 4 * sz, 4.0f * sz, fc);
        else            c.fillRRect(mx - 5.5f * sz, my - 13 * sz, 11 * sz, 13 * sz, 3, fc);
    }

    // ---- 自车(按车道; 变道平滑横移; 尾灯条/刹车/急刹爆闪; 转向灯只在车尾两角) ----
    {
        const float ex = ego_x;    // x 已在上方统一平滑计算 (同时用作视角平移量, 车恒居中)
        c.fillCircle(ex, egoY - 2, 20, C_(34, 211, 238, 32));
        c.fillRRect(ex - 12, egoY - 22, 24, 44, 7, C_(232, 237, 244));
        c.fillRRect(ex - 9, egoY - 15, 18, 11, 3, C_(15, 23, 42));
        c.fillRRect(ex - 9, egoY + 3,  18, 11, 3, C_(15, 23, 42));
        // 尾部灯条(常亮暗红) -> 刹车变亮 -> 急刹爆闪
        c.fillRRect(ex - 8, egoY + 17, 16, 3, 1.5f, C_(120, 34, 32));
        const bool hard = (o.state == S_PED_BRAKE || o.state == S_FCW_BRAKE);
        const bool strobe = hard ? (fmodf(tsec, 0.20f) < 0.10f) : true;
        if (o.brake_light && strobe)
            c.fillRRect(ex - 9, egoY + 15, 18, 5, 2, hard ? C_(255, 60, 48) : C_(255, 96, 78));
        // 转向灯: 只保留车尾两角(闪烁由状态机给出, 这里不再自己闪)
        if (o.turn_sig[0]) c.fillCircle(ex - 13, egoY + 18, 4.5f, C_(255, 176, 32));
        if (o.turn_sig[1]) c.fillCircle(ex + 13, egoY + 18, 4.5f, C_(255, 176, 32));
        if (o.arrow != AR_NONE) {
            std::vector<Pt2> tri;
            const float ax = ex, ay = egoY - 38;
            if (o.arrow == AR_STRAIGHT) {
                c.fillRRect(ax - 4, ay - 2, 8, 24, 2, C_(52, 211, 153));
                tri.push_back(Pt2(ax, ay - 16)); tri.push_back(Pt2(ax - 10, ay - 1)); tri.push_back(Pt2(ax + 10, ay - 1));
            } else if (o.arrow == AR_LEFT) {
                c.fillRRect(ax - 13, ay + 4, 24, 7, 2, C_(52, 211, 153));
                tri.push_back(Pt2(ax - 24, ay + 7)); tri.push_back(Pt2(ax - 11, ay - 2)); tri.push_back(Pt2(ax - 11, ay + 16));
            } else {
                c.fillRRect(ax - 11, ay + 4, 24, 7, 2, C_(52, 211, 153));
                tri.push_back(Pt2(ax + 24, ay + 7)); tri.push_back(Pt2(ax + 11, ay - 2)); tri.push_back(Pt2(ax + 11, ay + 16));
            }
            c.fillPoly(tri, C_(52, 211, 153));
        }
    }
    // ---- 红绿灯: 顶部路口灯位 (逐框; 检测中=闪烁框 / 锁存期=暗框, 锁存 5s; 最多 3 个) ----
    {
        struct TLK { float cx; float mx; int st; };
        static std::vector<TLK> s_keep;
        static float s_keep_t = -1e9f;
        const float xL = (LX(mapTY, XLb, XLt) + LX(mapTY, ILb, ILt)) * 0.5f;
        const float xR = (LX(mapTY, IRb, IRt) + LX(mapTY, XRb, XRt)) * 0.5f;
        // ★ 灯位以自车为基准: 画面中心(0.5)对应自车所在车道的顶部中心 (原为道路中心)
        const float ego_top = xL + (o.ego_lane - 1) * 0.5f * (xR - xL);
        {
            std::vector<const DetBox*> cur;
            for (const auto& d : front_dets) if (d.cat == 4) cur.push_back(&d);
            if (!cur.empty()) {
                std::sort(cur.begin(), cur.end(), [](const DetBox* a, const DetBox* b) {
                    return a->w * a->h > b->w * b->h; });
                if (cur.size() > 3) cur.resize(3);
                s_keep.clear();
                for (const DetBox* d : cur) {
                    const float cx = d->x + d->w * 0.5f;
                    s_keep.push_back(TLK{ cx, ego_top + (cx / (float)img_w - 0.5f) * (xR - xL), d->tl_state });
                }
                s_keep_t = tsec;
            }
        }
        const float age = tsec - s_keep_t;
        if (!s_keep.empty() && age < 5.0f) {
            const bool fresh = (age < 0.30f);
            const bool blink = fmodf(tsec, 0.5f) < 0.30f;
            std::vector<TLK> lamps = s_keep;
            std::sort(lamps.begin(), lamps.end(), [](const TLK& a, const TLK& b) { return a.mx < b.mx; });
            for (size_t k = 1; k < lamps.size(); ++k)
                if (lamps[k].mx - lamps[k - 1].mx < 16.0f) lamps[k].mx = lamps[k - 1].mx + 16.0f;
            for (size_t k = 0; k < lamps.size(); ++k) {
                const float sx = lamps[k].mx, sy = mapTY + 2.0f;
                c.fillRRect(sx - 6, sy, 12, 30, 3, C_(18, 24, 34, fresh ? 235 : 160));
                const int litk = (lamps[k].st == 1) ? 0 : (lamps[k].st == 2) ? 2 : (lamps[k].st == 3) ? 1 : -1;
                for (int kk = 0; kk < 3; ++kk) {
                    Color lc = (kk == 0) ? C_(240, 70, 70) : (kk == 1) ? C_(245, 200, 60) : C_(70, 230, 120);
                    c.fillCircle(sx, sy + 8 + kk * 8, 3.4f, (kk == litk) ? lc : C_(55, 65, 82));
                }
                if (fresh) {
                    if (blink) c.strokeRect(sx - 9, sy - 3, 18, 36, C_(52, 211, 153, 235), 2.0f);
                } else {
                    c.strokeRect(sx - 9, sy - 3, 18, 36, C_(120, 145, 170, 120), 1.5f);
                }
            }
        }
    }
    c.pop();   // 结束"视角居中"平移 (下面文案/徽标固定位置)

    // ---- 文案 ----
    c.text(10, 8, "前方 FRONT · 3 LANE", 11.0f, C_(112, 130, 152));
    c.text(10, egoY + 40.0f, "后方 REAR", 11.0f, C_(112, 130, 152));
    {
        const char* st = state_name(o.state);
        c.textCenter(0, H - 26, W, 22, st, 15.0f,
                     o.state == S_DRIVE ? C_(52, 211, 153) : C_(245, 158, 11), true);
        if (o.alarm != AL_NONE)
            c.textCenter(0, H - 48, W, 20, alarm_text(o.alarm), 13.0f, C_(239, 68, 68), true);
    }

    // ---- 限速牌 (右上角常驻; 超速爆闪) ----
    //   固定尺寸 (同本视图红绿灯槽做法)
    draw_speed_sign(c, W - 60.0f, H * 0.10f, 28.0f, o.speed_limit,
                    o.alarm == AL_OVERTAKE, tsec);
    // ---- 停车牌徽标 (限速牌正下方) ----
    if (o.stop_ui)
        draw_stop_sign(c, W - 60.0f, H * 0.10f + 74.0f, 28.0f);
}

} // namespace adas
