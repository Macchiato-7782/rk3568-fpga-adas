//==============================================================================
// adas_chase.cpp : 第三人称"感知视图" —— 极简可辨认模型 + 起伏地形
//------------------------------------------------------------------------------
// 画风: 简洁 / 干净 / 小圆角保留棱角; 车道外循环起伏地形;
//       自车带尾灯/刹车灯/转向灯(后角琥珀闪)/地面行为箭头。
// 投影: 相机在自车后 CAM_Y0 米、高 CAM_H 米朝前看
//   yy = Y + CAM_Y0 ;  sx = cx + f*X/yy ;  sy = hz + f*camH/yy
//==============================================================================
#include "adas_chase.h"
#include "adas_cockpit.h"
#include <cmath>
#include <cstdio>
#include <algorithm>

namespace adas {
namespace {

const float HZ_FRAC = 0.34f;
const float FK_FRAC = 0.72f;
const float CAM_H   = 3.0f;    // 相机高 3.0m (拉近+降低 -> 距离梯度更明显)
const float CAM_Y0  = 4.5f;    // 相机在自车后 4.5m
const float ROAD_HW = 7.0f;

// 感知墙显示距离: 近处≈真实, 远处拉伸到画面道路尽头 (1.2m -> ~24m)
float wall_disp_y(float d)
{
    const float u = std::min(1.0f, std::max(0.0f, d) / 1.2f);
    return d + 23.0f * std::pow(u, 2.2f);
}

struct V { float x, y; };

struct Proj {
    float cx, hz, f;
    float camX = 0.0f;                 // 相机横向位置(跟随自车 -> 自车恒居中)
    V g(float X, float Y) const {
        float yy = Y + CAM_Y0; if (yy < 0.8f) yy = 0.8f;
        V v; v.x = cx + f * (X - camX) / yy; v.y = hz + f * CAM_H / yy; return v;
    }
    V gz(float X, float Y, float z) const {
        float yy = Y + CAM_Y0; if (yy < 0.8f) yy = 0.8f;
        V v; v.x = cx + f * (X - camX) / yy; v.y = hz + f * CAM_H / yy - f * z / yy; return v;
    }
    float k(float Y) const { float yy = Y + CAM_Y0; if (yy < 0.8f) yy = 0.8f; return f / yy; }
};

inline Color C3(int r, int g, int b, int a = 255) {
    return Color((uint8_t)r, (uint8_t)g, (uint8_t)b, (uint8_t)a);
}
inline Color mix(const Color& a, const Color& b, float k) {
    if (k < 0) k = 0; else if (k > 1) k = 1;
    return Color((uint8_t)(a.r + (b.r - a.r) * k), (uint8_t)(a.g + (b.g - a.g) * k),
                 (uint8_t)(a.b + (b.b - a.b) * k), (uint8_t)(a.a + (b.a - a.a) * k));
}
inline Color fogc(const Color& c, float dist, float range) {
    float k = dist / range; if (k > 0.88f) k = 0.88f; else if (k < 0) k = 0;
    return mix(c, C3(13, 19, 29), k);
}
void rrect(std::vector<Pt2>& out, float x, float y, float w, float h, float r, int seg = 4)
{
    out.clear();
    if (w < 0.6f) w = 0.6f;
    if (h < 0.6f) h = 0.6f;
    if (r > w * 0.5f) r = w * 0.5f;
    if (r > h * 0.5f) r = h * 0.5f;
    if (r < 0.4f) r = 0.4f;
    const float cxp[4] = { x + w - r, x + w - r, x + r,     x + r     };
    const float cyp[4] = { y + r,     y + h - r, y + h - r, y + r     };
    const float a0[4]  = { -1.5708f,  0.0f,      1.5708f,   3.1416f   };
    for (int c = 0; c < 4; ++c)
        for (int i = 0; i <= seg; ++i) {
            const float a = a0[c] + (float)i / seg * 1.5708f;
            out.push_back(Pt2(cxp[c] + std::cos(a) * r, cyp[c] + std::sin(a) * r));
        }
}
void redge(Canvas& c, const std::vector<Pt2>& q, const Color& col, float t = 1.0f)
{
    for (size_t i = 0; i < q.size(); ++i) {
        const Pt2& a = q[i]; const Pt2& b = q[(i + 1) % q.size()];
        c.line(a.x, a.y, b.x, b.y, col, t);
    }
}
void epoly(std::vector<Pt2>& out, float cx, float cy, float rx, float ry, int N = 16)
{
    out.clear();
    for (int i = 0; i < N; ++i) {
        const float a = 6.28318f * i / N;
        out.push_back(Pt2(cx + std::cos(a) * rx, cy + std::sin(a) * ry));
    }
}

//------------------------------------------------------------------------------
// 后视公共零件 (自行车/摩托车): 跨骑的腿 / 车把端头+双臂 / 后视镜
//   注意: 追车视图从后往前看, 车把只露两侧端头, 不横穿胸口; 腿要夹住轮子
//------------------------------------------------------------------------------
void legs_r(Canvas& c, float sx, float sy, float w, float h,
            float hipY, float footY, float spread, const Color& col, const Color& dk, bool shoe)
{
    std::vector<Pt2> q;
    const float lw = w * 0.10f;
    for (int s = -1; s <= 1; s += 2)
    {
        rrect(q, sx + s * spread - lw * 0.5f, sy - hipY, lw, hipY - footY, std::max(1.0f, lw * 0.45f));
        c.fillPoly(q, col);
        if (shoe)
        {
            rrect(q, sx + s * spread - lw * 0.62f, sy - footY - h * 0.035f, lw * 1.24f, h * 0.055f,
                  std::max(1.0f, lw * 0.4f));
            c.fillPoly(q, dk);
        }
    }
}
void bars_arms_r(Canvas& c, float sx, float sy, float w, float h,
                 float barY, float gripX, const Color& base, const Color& lo, const Color& dk)
{
    std::vector<Pt2> q;
    for (int s = -1; s <= 1; s += 2)
    {
        rrect(q, sx + (s > 0 ? w * 0.14f : -w * 0.30f), sy - barY, w * 0.16f, h * 0.045f,
              std::max(1.0f, h * 0.02f));
        c.fillPoly(q, lo);
        rrect(q, sx + (s > 0 ? w * gripX : -w * gripX - w * 0.05f), sy - barY - h * 0.012f,
              w * 0.05f, h * 0.07f, std::max(1.0f, w * 0.02f));
        c.fillPoly(q, dk);
    }
    c.line(sx - w * 0.15f, sy - h * 0.70f, sx - w * gripX, sy - barY + h * 0.03f, base,
           std::max(1.0f, w * 0.05f));
    c.line(sx + w * 0.15f, sy - h * 0.70f, sx + w * gripX, sy - barY + h * 0.03f, base,
           std::max(1.0f, w * 0.05f));
}
void mirrors_r(Canvas& c, float sx, float sy, float w, float h, const Color& dk)
{
    std::vector<Pt2> q;
    for (int s = -1; s <= 1; s += 2)
    {
        c.line(sx + s * w * 0.29f, sy - h * 0.66f, sx + s * w * 0.37f, sy - h * 0.80f, dk,
               std::max(1.0f, w * 0.035f));
        epoly(q, sx + s * w * 0.38f, sy - h * 0.82f, w * 0.055f, h * 0.045f, 10);
        c.fillPoly(q, dk);
    }
}

// 检测框 -> 地面(米)
//   距离用针孔模型: dist = dist_k * 画面高 / (框底行 - 地平线行)  (与 M3 右列/标定页同一组参数)
//   dist_k / dist_range 在 bev_calib.ini 或标定页里现场调
bool det_meters(const DetBox& d, bool rear, const BevCalib& cal,
                int img_w, int img_h, float& X, float& Y)
{
    if (img_w < 8) img_w = 640;
    if (img_h < 8) img_h = 360;
    float hz = rear ? cal.rear_horizon : cal.front_horizon;
    if (hz < 0.05f) hz = 0.05f; else if (hz > 0.90f) hz = 0.90f;
    float sc = rear ? cal.rear_scale : cal.front_scale;
    if (sc < 0.1f) sc = 0.1f;
    const float u = d.x + d.w * 0.5f, v = d.y + d.h;
    float dd = (v - hz * img_h) / ((1.0f - hz) * (float)img_h);
    if (dd < 0) dd = 0; else if (dd > 1) dd = 1;
    const float Cc = (rear ? cal.rear_cx : cal.front_cx) +
                     (rear ? cal.rear_slope : cal.front_slope) * (1.0f - dd);
    const float lat = (rear ? (Cc - u) : (u - Cc)) * sc;
    const float dy = v - hz * (float)img_h;          // 框底到地平线的像素差
    float dist = (dy > 0.5f) ? (cal.dist_k * (float)img_h) / dy : cal.dist_range;
    if (dist < 0.3f) dist = 0.3f;
    else if (dist > cal.dist_range) dist = cal.dist_range;
    X = lat * dist / ((float)img_w * 0.866f);
    Y = rear ? -dist : dist;
    if (X >  14.0f) X =  14.0f; else if (X < -14.0f) X = -14.0f;
    return true;
}

// ---- 极简可辨认形体(小圆角, 保留棱角) ----
void sprite(Canvas& c, float sx, float sy, float wpx, float hpx, int kind,
            const Color& base, bool rear_view)
{
    const Color dark = C3(32, 40, 52);
    const Color edge = C3(10, 14, 20, 150);
    std::vector<Pt2> q, sh;
    epoly(sh, sx, sy, wpx * 0.58f, std::max(1.4f, wpx * 0.15f));
    c.fillPoly(sh, C3(0, 0, 0, 70));
    epoly(sh, sx, sy, wpx * 0.36f, std::max(1.0f, wpx * 0.09f));
    c.fillPoly(sh, C3(0, 0, 0, 55));

    const float rr = std::max(1.0f, wpx * 0.07f);
    const Color hi = mix(base, C3(255, 255, 255), 0.20f);
    const Color lo = mix(base, C3(0, 0, 0), 0.20f);

    if (kind == 0) {                                    // 轿车(后视)
        const float bh = hpx * 0.56f, ch = hpx * 0.44f;
        rrect(q, sx - wpx * 0.54f, sy - hpx * 0.22f, wpx * 0.15f, hpx * 0.22f, rr * 0.5f);
        c.fillPoly(q, dark);
        rrect(q, sx + wpx * 0.39f, sy - hpx * 0.22f, wpx * 0.15f, hpx * 0.22f, rr * 0.5f);
        c.fillPoly(q, dark);
        rrect(q, sx - wpx * 0.33f, sy - bh - ch + hpx * 0.04f, wpx * 0.66f, ch, rr);
        c.fillPoly(q, hi); redge(c, q, edge, 1.0f);
        rrect(q, sx - wpx * 0.26f, sy - bh - ch + hpx * 0.10f, wpx * 0.52f, ch * 0.56f, rr * 0.7f);
        c.fillPoly(q, C3(28, 38, 54));
        rrect(q, sx - wpx * 0.5f, sy - bh, wpx, bh, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.1f);
        rrect(q, sx - wpx * 0.44f, sy - bh + hpx * 0.035f, wpx * 0.88f, hpx * 0.06f, rr * 0.4f);
        c.fillPoly(q, hi);
        const float tw = wpx * 0.17f, th = std::max(1.6f, hpx * 0.11f);
        rrect(q, sx - wpx * 0.46f, sy - bh * 0.60f, tw, th, rr * 0.4f);
        c.fillPoly(q, C3(158, 46, 42));
        rrect(q, sx + wpx * 0.29f, sy - bh * 0.60f, tw, th, rr * 0.4f);
        c.fillPoly(q, C3(158, 46, 42));
    } else if (kind == 1) {                             // 公交/卡车: 长方形
        rrect(q, sx - wpx * 0.5f, sy - hpx, wpx, hpx, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.2f);
        rrect(q, sx - wpx * 0.44f, sy - hpx * 0.74f, wpx * 0.88f, hpx * 0.20f, rr * 0.4f);
        c.fillPoly(q, C3(34, 48, 66));
        rrect(q, sx - wpx * 0.44f, sy - hpx * 0.30f, wpx * 0.88f, std::max(1.5f, hpx * 0.05f), 1.0f);
        c.fillPoly(q, lo);
        rrect(q, sx - wpx * 0.50f, sy - hpx * 0.15f, wpx * 0.16f, hpx * 0.15f, rr * 0.4f);
        c.fillPoly(q, dark);
        rrect(q, sx + wpx * 0.34f, sy - hpx * 0.15f, wpx * 0.16f, hpx * 0.15f, rr * 0.4f);
        c.fillPoly(q, dark);
    } else if (kind == 2) {                             // 自行车 (后视 A 款): 后轮+挡泥板+跨骑腿+背影+两侧车把
        epoly(q, sx, sy - hpx * 0.16f, wpx * 0.115f, hpx * 0.16f, 14); c.fillPoly(q, dark);   // 后轮
        epoly(q, sx, sy - hpx * 0.16f, wpx * 0.055f, hpx * 0.095f, 12); c.fillPoly(q, hi);    // 轮毂
        rrect(q, sx - wpx * 0.16f, sy - hpx * 0.315f, wpx * 0.32f, hpx * 0.045f, rr * 0.5f);
        c.fillPoly(q, lo);                                                                    // 挡泥板/货架
        legs_r(c, sx, sy, wpx, hpx, 0.47f, 0.12f, wpx * 0.13f, lo, dark, true);               // 跨骑腿
        rrect(q, sx - wpx * 0.11f, sy - hpx * 0.49f, wpx * 0.22f, hpx * 0.05f, rr * 0.6f);
        c.fillPoly(q, dark);                                                                  // 座
        rrect(q, sx - wpx * 0.18f, sy - hpx * 0.75f, wpx * 0.36f, hpx * 0.28f, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.0f);                                         // 背影
        epoly(q, sx, sy - hpx * 0.82f, wpx * 0.115f, hpx * 0.085f, 12);
        c.fillPoly(q, hi); redge(c, q, edge, 0.8f);                                           // 头
        bars_arms_r(c, sx, sy, wpx, hpx, 0.58f, 0.27f, base, lo, dark);                       // 车把端头+双臂
    } else if (kind == 5) {                             // 摩托车 (后视 A 款): 宽胎+尾部/尾灯+跨骑腿+背影+后视镜
        epoly(q, sx, sy - hpx * 0.17f, wpx * 0.155f, hpx * 0.17f, 14); c.fillPoly(q, dark);   // 宽后胎
        epoly(q, sx, sy - hpx * 0.17f, wpx * 0.075f, hpx * 0.095f, 12); c.fillPoly(q, hi);
        rrect(q, sx - wpx * 0.22f, sy - hpx * 0.44f, wpx * 0.44f, hpx * 0.20f, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.1f);                                         // 尾部
        rrect(q, sx - wpx * 0.11f, sy - hpx * 0.355f, wpx * 0.22f, hpx * 0.05f, rr * 0.4f);
        c.fillPoly(q, C3(198, 44, 38));                                                       // 尾灯
        legs_r(c, sx, sy, wpx, hpx, 0.48f, 0.13f, wpx * 0.185f, lo, dark, true);              // 跨骑腿
        rrect(q, sx - wpx * 0.20f, sy - hpx * 0.82f, wpx * 0.40f, hpx * 0.30f, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.0f);                                         // 背影
        epoly(q, sx, sy - hpx * 0.89f, wpx * 0.115f, hpx * 0.085f, 12);
        c.fillPoly(q, hi); redge(c, q, edge, 0.8f);                                           // 头
        bars_arms_r(c, sx, sy, wpx, hpx, 0.64f, 0.30f, base, lo, dark);
        mirrors_r(c, sx, sy, wpx, hpx, dark);                                                 // 后视镜
    } else if (kind == 3) {                             // 行人: 头 + 身 + 腿
        const float hw = std::max(1.8f, wpx * 0.32f);
        epoly(q, sx, sy - hpx * 0.86f, hw, hw * 0.95f, 14);
        c.fillPoly(q, mix(base, C3(255, 255, 255), 0.28f)); redge(c, q, edge, 0.8f);
        rrect(q, sx - wpx * 0.38f, sy - hpx * 0.74f, wpx * 0.76f, hpx * 0.40f, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.0f);
        rrect(q, sx - wpx * 0.28f, sy - hpx * 0.36f, wpx * 0.20f, hpx * 0.36f, rr * 0.4f);
        c.fillPoly(q, lo);
        rrect(q, sx + wpx * 0.08f, sy - hpx * 0.36f, wpx * 0.20f, hpx * 0.36f, rr * 0.4f);
        c.fillPoly(q, lo);
    } else if (kind == 6) {                             // 锥桶: 三角 + 白色反光带
        const float bw = wpx * 0.62f, bh = hpx;
        std::vector<Pt2> tri;
        tri.push_back(Pt2(sx - bw * 0.5f, sy));
        tri.push_back(Pt2(sx + bw * 0.5f, sy));
        tri.push_back(Pt2(sx, sy - bh));
        c.fillPoly(tri, base); redge(c, tri, edge, 1.0f);
        for (int i = 0; i < 2; ++i) {                   // 两条反光带(随锥身收窄)
            const float t0 = 0.30f + i * 0.24f;
            const float t1 = t0 + 0.13f;
            const float w0 = bw * (1.0f - t0) * 0.5f;
            const float w1 = bw * (1.0f - t1) * 0.5f;
            std::vector<Pt2> band;
            band.push_back(Pt2(sx - w0, sy - bh * t0));
            band.push_back(Pt2(sx + w0, sy - bh * t0));
            band.push_back(Pt2(sx + w1, sy - bh * t1));
            band.push_back(Pt2(sx - w1, sy - bh * t1));
            c.fillPoly(band, C3(236, 240, 245));
        }
        const float bbh = std::max(1.2f, hpx * 0.06f);
        rrect(q, sx - bw * 0.60f, sy - bbh, bw * 1.20f, bbh, 1.0f);
        c.fillPoly(q, lo);
    } else if (kind == 7) {                             // 水马: 圆角长条 + 白条纹 + 脚座
        const float bh = hpx * 0.84f;
        rrect(q, sx - wpx * 0.5f, sy - bh, wpx, bh, rr);
        c.fillPoly(q, base); redge(c, q, edge, 1.1f);
        for (int i = 0; i < 2; ++i) {                   // 白条纹
            const float bx = sx - wpx * 0.27f + i * wpx * 0.36f;
            rrect(q, bx, sy - bh * 0.80f, wpx * 0.13f, bh * 0.52f, rr * 0.5f);
            c.fillPoly(q, C3(237, 241, 245));
        }
        rrect(q, sx - wpx * 0.5f, sy - bh, wpx, bh * 0.15f, rr * 0.8f);
        c.fillPoly(q, hi);                              // 顶部圆角盖
        rrect(q, sx - wpx * 0.56f, sy - bh * 0.10f, wpx * 0.16f, bh * 0.10f, 1.0f);
        c.fillPoly(q, lo);                              // 脚座
        rrect(q, sx + wpx * 0.40f, sy - bh * 0.10f, wpx * 0.16f, bh * 0.10f, 1.0f);
        c.fillPoly(q, lo);
    } else {                                            // 指示牌: 杆 + 牌
        c.line(sx, sy, sx, sy - hpx * 0.70f, C3(120, 130, 145), 2.0f);
        rrect(q, sx - wpx * 0.5f, sy - hpx, wpx, hpx * 0.32f, rr * 0.5f);
        c.fillPoly(q, base); redge(c, q, edge, 1.0f);
    }
    (void)rear_view;
}

} // namespace

//------------------------------------------------------------------------------
void render_chase(Canvas& c, const Output& o,
                  const std::vector<DetBox>& front_dets,
                  const std::vector<std::vector<Pt2>>& front_lanes,
                  const std::vector<DetBox>& rear_dets,
                  const std::vector<std::vector<Pt2>>& rear_lanes,
                  const int lane_type[2],
                  const BevCalib& cal, float tsec, float appear,
                  int img_w, int img_h)
{
    (void)front_lanes; (void)rear_lanes;      // 3D 用固定 3 车道模型, 不再叠加检测线(避免乱飘)
    if (img_w < 8) img_w = 640;
    if (img_h < 8) img_h = 360;
    const float W = (float)c.width(), H = (float)c.height();
    Proj P;
    P.cx = W * 0.5f; P.hz = H * HZ_FRAC; P.f = H * FK_FRAC;

    // ---- 相机横向跟随 (以自车为主视角): 自车恒在画面中心, 变道时整场景平移 ----
    //   自车 x 平滑 (与自车绘制同源): 0.18s 时间常数收敛到车道中心(±3.5m)
    static float s_ego_x = -999.0f, s_lane_t = -1.0f;
    {
        const float tgt = (o.ego_lane <= 1) ? -3.5f : (o.ego_lane >= 3) ? 3.5f : 0.0f;
        float ldt = (s_lane_t >= 0.0f && tsec > s_lane_t) ? (tsec - s_lane_t) : (1.0f / 30.0f);
        if (ldt > 0.1f) ldt = 0.1f;
        s_lane_t = tsec;
        const float lk = 1.0f - expf(-ldt / 0.18f);   // 按时间收敛(与帧率无关, ~0.9s 到位)
        if (s_ego_x < -900.0f) s_ego_x = tgt;
        else                   s_ego_x += (tgt - s_ego_x) * lk;
    }
    P.camX = s_ego_x;   // 相机横向 = 自车 x -> 自车居中

    const Color bgTop = C3(9, 14, 24), bgBot = C3(16, 24, 38);
    const Color groundFar = C3(17, 24, 36), groundNear = C3(11, 16, 25);

    // 天空渐变
    for (int i = 0; i < 24; ++i) {
        const float k = (float)i / 23.0f;
        c.fillRect(0, P.hz * k, W, P.hz / 23.0f + 1.0f, mix(bgTop, bgBot, k));
    }
    // 地平线雾光
    for (int i = 0; i < 8; ++i) {
        const float k = (float)i / 8.0f;
        c.fillRect(0, P.hz - 26.0f + k * 26.0f, W, 4.0f, C3(60, 120, 150, (int)(26 * (1.0f - k))));
    }
    // 地面渐变
    const float groundH = H - P.hz;
    for (int i = 0; i < 18; ++i) {
        const float k = (float)i / 17.0f;
        c.fillRect(0, P.hz + groundH * k, W, groundH / 17.0f + 1.0f, mix(groundFar, groundNear, k));
    }
    // 车道外起伏地形(循环, 3 层)
    {
        const float ph = tsec * 0.55f;
        for (int layer = 0; layer < 3; ++layer) {
            const float depthY = (layer == 0) ? 24.0f : (layer == 1) ? 12.0f : 5.0f;
            const Color col = (layer == 0) ? C3(25, 35, 51, 205)
                            : (layer == 1) ? C3(21, 30, 45, 225) : C3(18, 26, 39, 240);
            const float amp = (layer == 0) ? 2.6f : (layer == 1) ? 2.0f : 1.4f;
            std::vector<Pt2> q;
            for (float X = -70.0f; X <= 70.0f; X += 2.5f) {
                float z = amp * (std::sin(X * 0.22f + ph) * 0.6f + std::sin(X * 0.09f - ph * 0.7f) * 0.4f);
                const float ax = std::fabs(X);
                if (ax < ROAD_HW + 1.5f) z = 0.0f;
                else if (ax < ROAD_HW + 5.0f) z *= (ax - ROAD_HW - 1.5f) / 3.5f;
                V v = P.gz(X, depthY, z);
                q.push_back(Pt2(v.x, v.y));
            }
            V bl = P.g(-70.0f, depthY), br = P.g(70.0f, depthY);
            q.push_back(Pt2(br.x, br.y));
            q.push_back(Pt2(bl.x, bl.y));
            c.fillPoly(q, col);
        }
    }
    // 路面
    {
        V a = P.g(-ROAD_HW, -14.0f), b = P.g(ROAD_HW, -14.0f);
        V d = P.g(ROAD_HW, 62.0f),   e = P.g(-ROAD_HW, 62.0f);
        std::vector<Pt2> road;
        road.push_back(Pt2(a.x, a.y)); road.push_back(Pt2(b.x, b.y));
        road.push_back(Pt2(d.x, d.y)); road.push_back(Pt2(e.x, e.y));
        c.fillPoly(road, C3(23, 31, 44, 190));
    }
    // 车道线(中性色; 内线默认虚线, 检测到红绿灯 -> 实线(5s 锁存); 外两条实线)
    const bool tl_seen3 = tl_active_of(o, front_dets);
    auto lane = [&](float X0, bool dashed) {
        const Color col = dashed ? C3(226, 234, 244, 150) : C3(176, 194, 214, 150);
        for (float Y = -12.0f; Y <= 58.0f; Y += 0.5f) {
            if (dashed && (((int)((Y + 60.0f) / 3.0f)) & 1)) continue;
            const float Y2 = Y + (dashed ? 0.5f : 1.5f);
            V p0 = P.g(X0, Y), p1 = P.g(X0, Y2);
            const float k = P.k(Y);
            Color cc = fogc(col, Y, 60.0f);
            cc.a = (uint8_t)(col.a * (0.35f + 0.65f * (1.0f - std::min(1.0f, Y / 55.0f))));
            c.line(p0.x, p0.y, p1.x, p1.y, cc, std::max(1.0f, k * 0.10f));
        }
    };
    lane(-1.75f, !tl_seen3);
    lane( 1.75f, !tl_seen3);
    lane(-5.25f, false);
    lane( 5.25f, false);

    // ---- 斑马线 (随行驶距离逼近, 通过后消失; 透视自然近大远小) ----
    {
        static float s_za = 0.0f, s_zt = -1.0f;
        const float zdt = (s_zt >= 0.0f && tsec > s_zt) ? (tsec - s_zt) : (1.0f / 30.0f);
        s_zt = tsec;
        const float zdc = (zdt > 0.1f) ? 0.1f : zdt;
        const bool  zon = o.zebra && o.zebra_dist > -1.0f;
        s_za += ((zon ? 1.0f : 0.0f) - s_za) * (1.0f - expf(-zdc / 0.25f));
        if (zon && s_za > 0.02f) {
            const float Y0 = std::max(o.zebra_dist, -0.5f), BAND = 4.2f;
            float fade = s_za;
            if (Y0 < 2.0f) fade *= std::max(0.0f, Y0 / 2.0f);   // 通过前淡出
            if (fade > 0.02f) {
                const int   NB = 9;
                const float span = 2.0f * (ROAD_HW - 0.7f);
                const float sw = span / (NB * 2.0f - 1.0f);
                for (int i = 0; i < NB; ++i) {
                    const float x0 = -ROAD_HW + 0.7f + i * 2.0f * sw;
                    V a = P.g(x0, Y0), b = P.g(x0 + sw, Y0);
                    V d2 = P.g(x0 + sw, Y0 + BAND), e2 = P.g(x0, Y0 + BAND);
                    Color cc = fogc(C3(232, 238, 246), Y0 + BAND * 0.5f, 60.0f);
                    cc.a = (uint8_t)(cc.a * fade);
                    std::vector<Pt2> quad;
                    quad.push_back(Pt2(a.x, a.y)); quad.push_back(Pt2(b.x, b.y));
                    quad.push_back(Pt2(d2.x, d2.y)); quad.push_back(Pt2(e2.x, e2.y));
                    c.fillPoly(quad, cc);
                }
            }
        }
    }

    // ---- 感知圈 (常驻) + 三面墙 (激光/红外触发; 用户定) ----
    //   正常行驶: 只有半圆感知圈 + 扫描/波纹动画, 无墙;
    //   障碍物: 前墙(窄) + 左右墙(贴车道线内侧, 从自车向前); 前墙激光<=0.2m 快速变红;
    //   左右墙由红外触发变红; 太远(>=2.5m)不显示墙
    {
        const bool laserOk = o.laser_ok && o.laser_dist >= 0.0f;
        const float laser = laserOk ? o.laser_dist : -1.0f;
        const bool frontWall = laserOk && laser <= 1.2f;    // 最远 1.2m (用户定)
        const bool closeRed = laserOk && laser <= 0.20f;      // <=200mm: 红
        const bool closeYellow = laserOk && laser <= 0.40f;   // <=400mm: 黄
        const bool irL = o.ir_side[0], irR = o.ir_side[1];
        const bool wallsOn = frontWall || irL || irR;
        const float pulse = 0.78f + 0.22f * std::sin(12.566f * tsec);

        if (!wallsOn)
        {
        // ---- 扫描模式 (无墙): 感知圈/扩散波/扫描线 整体离自车远一点 (Y_OFF) ----
        const float Y_OFF = 1.0f;
        const float R = laserOk ? std::max(2.5f, std::min(6.0f, laser)) : 4.0f;   // 最小 2.5m, 保证扫描可见
        const Color ringC = C3(52, 211, 153);
        {
            std::vector<Pt2> poly;
            { V c0 = P.g(s_ego_x, Y_OFF); poly.push_back(Pt2(c0.x, c0.y)); }
            const int N = 56;
            for (int i = 0; i <= N; ++i) {
                const float a = -1.5708f + 3.1416f * (float)i / (float)N;
                V v = P.g(s_ego_x + R * std::sin(a), Y_OFF + R * std::cos(a));
                poly.push_back(Pt2(v.x, v.y));
            }
            c.fillPoly(poly, Color(ringC.r, ringC.g, ringC.b, 18));
            V prev = P.g(s_ego_x - R, Y_OFF);              // 圆弧起点 (最左端, 不从正前起笔)
            for (int i = 1; i <= N; ++i) {
                const float a = -1.5708f + 3.1416f * (float)i / (float)N;
                const V p = P.g(s_ego_x + R * std::sin(a), Y_OFF + R * std::cos(a));
                c.line(prev.x, prev.y, p.x, p.y, Color(ringC.r, ringC.g, ringC.b, 120), 1.6f);
                prev = p;
            }
        }
        // 扩散波纹 (简单动画)
        for (int w = 0; w < 2; ++w) {
            const float ph = std::fmod(tsec * 0.45f + (float)w * 0.5f, 1.0f);
            const float r = 0.5f + (R - 0.5f) * ph;
            V prev = P.g(s_ego_x - r, Y_OFF);              // 圆弧起点 (最左端)
            for (int i = 1; i <= 42; ++i) {
                const float a = -1.5708f + 3.1416f * (float)i / 42.0f;
                const V p = P.g(s_ego_x + r * std::sin(a), Y_OFF + r * std::cos(a));
                c.line(prev.x, prev.y, p.x, p.y,
                       C3(140, 244, 255, (int)(55.0f * (1.0f - ph))), 1.5f);
                prev = p;
            }
        }
        }

        else
        {
            const float D = frontWall ? std::max(0.05f, laser) : 0.55f;
            // 显示距离 (用户定): 近处≈真实, 远处拉到画面道路尽头 (1.2m -> ~24m)
            const float Yv = wall_disp_y(D);
            // 中间墙: 跟随激光距离 (近大远小, 3m -> 道路尽头)
            const float halfW = std::max(0.45f,  7.0f * (Yv + CAM_Y0) / P.f);
            float wallH = CAM_H - 0.10f * (float)H * (Yv + CAM_Y0) / P.f;
            wallH = std::max(wallH, 1.35f);
            wallH = std::max(wallH, 24.0f * (Yv + CAM_Y0) / P.f);
            wallH *= 0.90f;                                              // 三面墙整体等比小一点
            // 左右墙: 红外开关量, 固定在车两侧 (不随激光距离变化), 略斜
            const float sideYN = 0.85f;                                  // 外沿 (近)
            const float sideYF = 1.05f;                                  // 内沿 (远)
            const float sideIn = 1.35f;
            const float sideOut = 2.05f;
            const float sideH = wallH;                                   // 与中间墙同高

            auto sideWall = [&](float sgn) {
                const float X0 = s_ego_x + sgn * sideOut;
                const float X1 = s_ego_x + sgn * sideIn;
                const Color col = C3(239, 68, 68, 175);                  // 红外触发: 直接红
                const V a0 = P.gz(X0, sideYN, 0.0f),   a1 = P.gz(X1, sideYF, 0.0f);
                const V a2 = P.gz(X1, sideYF, sideH),  a3 = P.gz(X0, sideYN, sideH);
                std::vector<Pt2> q;
                q.push_back(Pt2(a0.x, a0.y)); q.push_back(Pt2(a1.x, a1.y));
                q.push_back(Pt2(a2.x, a2.y)); q.push_back(Pt2(a3.x, a3.y));
                c.fillPoly(q, col);
                c.line(a3.x, a3.y, a2.x, a2.y, Color(col.r, col.g, col.b, 200), 2.2f);
            };
            if (irL) sideWall(-1.0f);                                    // 只有红外触发才画
            if (irR) sideWall( 1.0f);

            // 前墙: 正前, 随激光距离远近 + 透视放大; <=0.4m 黄, <=0.2m 红; 0.2~0.4m 变道, <=0.2m 停车 (都报警)
            if (frontWall)
            {
                const Color col = closeRed ? C3(239, 68, 68, (int)(130 * pulse))
                                 : closeYellow ? C3(250, 204, 21, (int)(130 * pulse))
                                 : C3(120, 220, 255, 80);
                const V a0 = P.gz(s_ego_x - halfW, Yv, 0.0f),  a1 = P.gz(s_ego_x + halfW, Yv, 0.0f);
                const float topW = halfW * 0.94f;              // 顶边略窄 -> 透视
                const V a2 = P.gz(s_ego_x + topW, Yv, wallH),  a3 = P.gz(s_ego_x - topW, Yv, wallH);
                std::vector<Pt2> q;
                q.push_back(Pt2(a0.x, a0.y)); q.push_back(Pt2(a1.x, a1.y));
                q.push_back(Pt2(a2.x, a2.y)); q.push_back(Pt2(a3.x, a3.y));
                c.fillPoly(q, col);
                c.line(a3.x, a3.y, a2.x, a2.y, Color(col.r, col.g, col.b, 220), 2.6f);
                c.line(a0.x, a0.y, a3.x, a3.y, Color(col.r, col.g, col.b, 200), 2.2f);
                c.line(a1.x, a1.y, a2.x, a2.y, Color(col.r, col.g, col.b, 200), 2.2f);
            }
        }
    }

    // ---- 目标 ----
    //   标红规则与 M2 座舱地图一致: 报警级闪红 / 点刹级常亮 / 侧方常亮 / 后方过近闪红
    struct Obj { float X, Y, dist; int cls; int cat; bool front; bool danger; };
    std::vector<Obj> objs;
    auto add = [&](const std::vector<DetBox>& ds, bool rear) {
        for (const auto& d : ds) {
            const int kind = sprite_kind_of(d.coco, d.cat, d.w, (float)img_w);
            if (kind < 0) continue;                    // 不画的类别 (红绿灯/停车牌)
            float X, Y;
            det_meters(d, rear, cal, img_w, img_h, X, Y);
            X += s_ego_x;                              // ★ 自车相对: 摄像头在车上, 图像中心=自车正前方
            // ★ 视觉-激光融合 (用户定): 视觉认定在自车道中心 + 激光也识别到物体 ->
            //   物体后沿紧靠感知墙 (墙的显示距离); 车/行人/锥桶同理; 激光丢失 -> 保持视觉测距
            if (!rear && o.laser_ok && o.laser_dist > 0.0f)
            {
                const float cx = d.x + d.w * 0.5f;
                if (std::fabs(cx - (float)img_w * 0.5f) < 0.12f * (float)img_w &&
                    std::fabs(X - s_ego_x) < 1.2f)
                {
                    if (o.laser_dist <= 1.2f)
                        Y = wall_disp_y(std::max(0.05f, o.laser_dist));   // 后沿贴墙
                    else if (o.laser_dist < 3.0f)
                        Y = std::max(0.4f, o.laser_dist - 0.2f);          // 无墙: 真实激光距离
                }
            }
            if (Y + CAM_Y0 < 1.2f) continue;           // 追车相机之外的后方目标: 不画
            Obj ob;
            ob.X = X; ob.Y = Y; ob.dist = std::fabs(Y);
            ob.cls = kind; ob.cat = d.cat; ob.front = !rear; ob.danger = d.danger;
            objs.push_back(ob);
        }
    };
    add(front_dets, false);
    add(rear_dets,  true);
    std::sort(objs.begin(), objs.end(), [](const Obj& a, const Obj& b) { return a.dist > b.dist; });

    // 危险高亮判定 (四处视图同一规则); 在排序后按下标标记
    const DangerMark dm = danger_mark_of(o.alarm, o.state, o.side_l, o.side_r, o.rear_close);
    const auto pick_min = [&](bool want_front, int cat, bool inlane, int side) -> int {
        int best = -1; float bd = 1e9f;
        for (size_t i = 0; i < objs.size(); i++) {
            const Obj& ob = objs[i];
            if (ob.front != want_front) continue;
            if (cat >= 0 && ob.cat != cat) continue;
            if (side != 0 && ob.cat == 2) continue;             // 侧方只标车辆(与感知层一致)
            if (inlane && std::fabs(ob.X - s_ego_x) > 1.75f) continue;   // 点刹级: 仅自车道内 (自车相对)
            if (side == 1 && ob.X - s_ego_x > -1.0f) continue;           // 左侧
            if (side == 2 && ob.X - s_ego_x <  1.0f) continue;           // 右侧
            if (ob.dist < bd) { bd = ob.dist; best = (int)i; }
        }
        return best;
    };
    const int mark_front  = (dm.cat >= 0) ? pick_min(true, dm.cat, dm.inlane_only, 0) : -1;
    const int mark_side_l = dm.side_l ? pick_min(true, -1, false, 1) : -1;
    const int mark_side_r = dm.side_r ? pick_min(true, -1, false, 2) : -1;
    const int mark_rear   = dm.rear ? pick_min(false, 0, false, 0) : -1;

    const bool flash = sinf(6.28318f * 2.0f * tsec) > 0.0f;
    const size_t n = objs.size();
    for (size_t i = 0; i < n; ++i) {
        const Obj& ob = objs[i];
        float ap = appear; if (ap < 0) ap = 0; if (ap > 1) ap = 1;
        const float dly = 0.55f * (float)i / (float)std::max<size_t>(1, n);
        float k = (ap - dly) / 0.45f;
        if (k <= 0.0f) continue; if (k > 1.0f) k = 1.0f;
        const float ek = 1.0f - (1.0f - k) * (1.0f - k);
        const float Yv = ob.Y + (ob.Y >= 0 ? 3.0f : -3.0f) * (1.0f - ek);
        const float kpx = P.k(Yv);
        float wm = 1.9f, hm = 1.5f;
        switch (ob.cls) {
            case 1: wm = 2.5f; hm = 3.2f; break;   // 公交/卡车
            case 2: wm = 0.9f; hm = 1.5f; break;   // 自行车
            case 3: wm = 0.6f; hm = 1.7f; break;   // 行人
            case 4: wm = 0.8f; hm = 1.0f; break;   // 障碍/牌
            case 5: wm = 1.0f; hm = 1.6f; break;   // 摩托车
            case 6: wm = 0.75f; hm = 1.05f; break; // 锥桶 (画大一点)
            case 7: wm = 1.9f;  hm = 0.95f; break; // 水马
            default: break;                        // 轿车
        }
        V gv = P.g(ob.X, Yv);
        Color base = (ob.cls == 2 || ob.cls == 3) ? C3(72, 214, 176)   // 自行车=与行人同色(靠形状区分)
                   : (ob.cls == 6) ? C3(236, 122, 42)                  // 锥桶=橙
                   : (ob.cls == 7) ? C3(206, 66, 58)                   // 水马=红
                   : (ob.cls == 4) ? C3(206, 84, 78)
                   : (ob.Y >= 0)   ? C3(206, 216, 230) : C3(126, 176, 214);
        // 危险/预警高亮 (与 M2 一致): 障碍物预警闪红 / 报警闪红 / 点刹常亮 / 侧方常亮 / 后方过近闪红
        if (ob.danger)                                  base = (o.alarm == AL_OBS) ? (flash ? C3(238, 74, 74) : C3(196, 44, 40))
                                                                                     : C3(238, 74, 74);   // 点刹级: 常亮红
        else if ((int)i == mark_front && dm.level == 2) base = flash ? C3(238, 74, 74) : C3(150, 36, 36);
        else if ((int)i == mark_front)                  base = C3(239, 68, 68);
        else if ((int)i == mark_side_l || (int)i == mark_side_r) base = C3(239, 68, 68);
        else if ((int)i == mark_rear)                   base = flash ? C3(238, 74, 74) : C3(150, 36, 36);
        const float kk = 1.0f - std::min(1.0f, ob.dist / cal.dist_range);
        base = fogc(base, ob.dist, cal.dist_range);
        base.a = (uint8_t)(255 * (0.45f + 0.55f * kk));
        sprite(c, gv.x, gv.y, wm * kpx, hm * kpx, ob.cls, base, ob.Y < 0);
    }

    // ---- 加速气流 (左右两侧背景白色流线; 快起慢落, 不加速/减速逐渐消失) ----
    {
        static float s_flow = 0.0f, s_ft = -1.0f;
        const float fdt = (s_ft >= 0.0f && tsec > s_ft) ? (tsec - s_ft) : (1.0f / 30.0f);
        s_ft = tsec;
        const float fdc = (fdt > 0.1f) ? 0.1f : fdt;
        const float kt = (o.accel > 1.5f) ? std::min(1.0f, (o.accel - 1.5f) / 10.0f) : 0.0f;
        s_flow += (kt - s_flow) * (1.0f - expf(-fdc / ((kt > s_flow) ? 0.15f : 0.55f)));
        if (s_flow > 0.02f) {
            const float span = 34.0f;                                   // 世界纵向跨度(米)
            const float ph = fmodf(tsec * (o.speed / 3.6f + 2.0f), span);
            for (int side = -1; side <= 1; side += 2) {
                for (int i = 0; i < 9; ++i) {
                    const float X = side * (ROAD_HW + 1.6f + (float)(i % 3) * 1.9f);
                    const float Y = span - fmodf(ph + (float)i * (span / 9.0f), span) - 2.0f;
                    if (Y < -3.0f || Y > 58.0f) continue;
                    V p0 = P.g(X, Y), p1 = P.g(X, Y + 2.6f);
                    Color cc = C3(235, 245, 255);
                    const float far = std::min(1.0f, Y / 45.0f);
                    cc.a = (uint8_t)(210.0f * s_flow * (1.0f - far * 0.75f));
                    c.line(p0.x, p0.y, p1.x, p1.y, cc, std::max(1.0f, P.k(Y) * 0.045f));
                }
            }
        }
    }

    // ---- 自车(后视轿车 + 尾灯条/刹车/转向) ----
    {
        const float kpx = P.k(0.0f);
        // 变道横移/相机跟随基准 x 已在函数开头统一计算 (s_ego_x -> P.camX, 自车恒居中)
        V b = P.g(s_ego_x, 0.0f);
        const float wpx = 2.0f * kpx, hpx = 1.6f * kpx;
        sprite(c, b.x, b.y, wpx, hpx, 0, C3(236, 241, 248), false);
        std::vector<Pt2> q;
        const float bh  = hpx * 0.56f;
        const float ly  = b.y - bh * 0.62f;
        const float lh  = std::max(2.0f, hpx * 0.11f);
        const float lx  = wpx * 0.375f;
        // 尾部常亮灯条(暗红)
        rrect(q, b.x - wpx * 0.30f, ly - lh * 0.35f, wpx * 0.60f, lh * 0.7f, lh * 0.3f);
        c.fillPoly(q, C3(120, 34, 32));
        // 急刹(行人/前车危险) -> 爆闪; 普通刹车 -> 常亮
        const bool hard = (o.state == S_PED_BRAKE || o.state == S_FCW_BRAKE);
        const bool strobe = hard ? (fmodf(tsec, 0.20f) < 0.10f) : true;
        if (o.brake_light) {
            if (strobe) {
                rrect(q, b.x - wpx * 0.30f, ly - lh * 0.55f, wpx * 0.60f, lh * 1.1f, lh * 0.35f);
                c.fillPoly(q, hard ? C3(255, 60, 48) : C3(255, 92, 74));
            }
            if (hard) {   // 爆闪光晕
                c.fillCircle(b.x, ly, lh * 3.2f, C3(255, 60, 48, strobe ? 70 : 20));
            }
        }
        // 转向灯: 只保留"后方两角"(闪烁由状态机给出, 这里不再自己闪, 避免双重闪烁)
        if (o.turn_sig[0]) {
            c.fillCircle(b.x - lx, ly, lh * 1.8f, C3(255, 176, 32, 65));
            rrect(q, b.x - lx - wpx * 0.085f, ly - lh * 1.1f, wpx * 0.17f, lh * 2.2f, lh * 0.45f);
            c.fillPoly(q, C3(255, 186, 44));
        }
        if (o.turn_sig[1]) {
            c.fillCircle(b.x + lx, ly, lh * 1.8f, C3(255, 176, 32, 65));
            rrect(q, b.x + lx - wpx * 0.085f, ly - lh * 1.1f, wpx * 0.17f, lh * 2.2f, lh * 0.45f);
            c.fillPoly(q, C3(255, 186, 44));
        }
    }

    // ---- 行为箭头(车前地面, 发光): ★ 钉在自车所在车道 (原钉世界中心, 换道后不跟随) ----
    if (o.arrow != AR_NONE) {
        float ax = s_ego_x, ay = 4.2f;
        if (o.arrow == AR_LEFT)  ax = s_ego_x - 1.2f;
        if (o.arrow == AR_RIGHT) ax = s_ego_x + 1.2f;
        V v = P.g(ax, ay);
        const float kpx = P.k(ay);
        const float s = std::max(0.6f, kpx * 0.055f);
        std::vector<Pt2> tri;
        if (o.arrow == AR_STRAIGHT) {
            tri.push_back(Pt2(v.x, v.y - 26 * s)); tri.push_back(Pt2(v.x - 15 * s, v.y));
            tri.push_back(Pt2(v.x - 6 * s, v.y));  tri.push_back(Pt2(v.x - 6 * s, v.y + 16 * s));
            tri.push_back(Pt2(v.x + 6 * s, v.y + 16 * s)); tri.push_back(Pt2(v.x + 6 * s, v.y));
            tri.push_back(Pt2(v.x + 15 * s, v.y));
        } else if (o.arrow == AR_LEFT) {
            tri.push_back(Pt2(v.x - 24 * s, v.y)); tri.push_back(Pt2(v.x - 6 * s, v.y - 14 * s));
            tri.push_back(Pt2(v.x - 6 * s, v.y - 5 * s)); tri.push_back(Pt2(v.x + 18 * s, v.y - 5 * s));
            tri.push_back(Pt2(v.x + 18 * s, v.y + 5 * s)); tri.push_back(Pt2(v.x - 6 * s, v.y + 5 * s));
            tri.push_back(Pt2(v.x - 6 * s, v.y + 14 * s));
        } else {
            tri.push_back(Pt2(v.x + 24 * s, v.y)); tri.push_back(Pt2(v.x + 6 * s, v.y - 14 * s));
            tri.push_back(Pt2(v.x + 6 * s, v.y - 5 * s)); tri.push_back(Pt2(v.x - 18 * s, v.y - 5 * s));
            tri.push_back(Pt2(v.x - 18 * s, v.y + 5 * s)); tri.push_back(Pt2(v.x + 6 * s, v.y + 5 * s));
            tri.push_back(Pt2(v.x + 6 * s, v.y + 14 * s));
        }
        c.fillPoly(tri, C3(52, 211, 153, 55));
        c.fillPoly(tri, C3(52, 211, 153, 190));
    }

    // ---- HUD: 状态/报警/速度 ----
    c.textCenter(0, 10, W, 24, "AUTONOMOUS · 感知视图", 15.0f, C3(140, 244, 255), true);
    // 红绿灯: 顶部灯位 + 状态徽标 (逐框; 检测中=闪烁框 / 锁存期=暗色, 锁存 5s; 最多 3 个)
    {
        struct TLK { float cx; float mx; int st; };
        static std::vector<TLK> s_keep;
        static float s_keep_t = -1e9f;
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
                    s_keep.push_back(TLK{ cx, W * 0.5f + (cx / (float)img_w - 0.5f) * 152.0f, d->tl_state });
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
                if (lamps[k].mx - lamps[k - 1].mx < 34.0f) lamps[k].mx = lamps[k - 1].mx + 34.0f;
            const float y0 = 44.0f;
            for (size_t k = 0; k < lamps.size(); ++k) {
                const float x = lamps[k].mx;
                c.fillRRect(x - 12, y0, 24, 58, 6, C3(16, 22, 32, fresh ? 225 : 150));
                const int litk = (lamps[k].st == 1) ? 0 : (lamps[k].st == 2) ? 2 : (lamps[k].st == 3) ? 1 : -1;
                for (int kk = 0; kk < 3; ++kk) {
                    Color lc = (kk == 0) ? C3(240, 70, 70) : (kk == 1) ? C3(245, 200, 60) : C3(70, 230, 120);
                    c.fillCircle(x, y0 + 14 + kk * 17, 6.2f, (kk == litk) ? lc : C3(52, 62, 78));
                }
                if (fresh) {   // 检测中: 闪烁框 (2Hz)
                    if (blink) c.strokeRect(x - 16, y0 - 4, 32, 66, C3(52, 211, 153, 235), 2.5f);
                } else {       // 锁存期: 暗框
                    c.strokeRect(x - 16, y0 - 4, 32, 66, C3(120, 145, 170, 120), 1.5f);
                }
            }
            // 状态徽标: 取中间那盏
            const int pick = lamps[lamps.size() / 2].st;
            const char* tx = (pick == 1) ? "红灯" : (pick == 2) ? "绿灯"
                           : (pick == 3) ? "黄灯" : "未知";
            Color bg = (pick == 1) ? C3(184, 46, 46, 220)
                     : (pick == 2) ? C3(40, 150, 90, 220) : C3(60, 70, 88, 220);
            const float tw = c.textWidth(tx, 14.0f) + 26;
            c.fillRRect(W * 0.5f - tw * 0.5f, y0 + 64, tw, 26, 6, bg);
            c.textCenter(W * 0.5f - tw * 0.5f, y0 + 64, tw, 26, tx, 14.0f, C3(255, 255, 255), true);
        }
    }
    {
        const char* st = state_name(o.state);
        c.textCenter(0, H - 34, W, 24, st, 16.0f,
                     o.state == S_DRIVE ? C3(52, 211, 153) : C3(245, 158, 11), true);
        if (o.alarm != AL_NONE) {
            const char* at = alarm_text(o.alarm);
            const float tw = c.textWidth(at, 17.0f) + 40;
            c.fillRRect((W - tw) * 0.5f, 140, tw, 34, 8,
                        flash ? C3(198, 44, 44, 225) : C3(120, 30, 30, 225));
            c.textCenter((W - tw) * 0.5f, 140, tw, 34, at, 17.0f, C3(255, 255, 255), true);
        }
        char b2[64];
        snprintf(b2, sizeof(b2), "%.0f km/h", o.speed);
        c.text(24, H - 34, b2, 15.0f, C3(150, 165, 185));
    }

    // ---- 限速牌 (右上角常驻; 超速爆闪) ----
    //   固定尺寸 (同本视图红绿灯灯位做法)
    draw_speed_sign(c, W - 70.0f, 100.0f, 50.0f, o.speed_limit,
                    o.alarm == AL_OVERTAKE, tsec);
    // ---- 停车牌徽标 (限速牌正下方) ----
    if (o.stop_ui)
        draw_stop_sign(c, W - 70.0f, 208.0f, 50.0f);
}

} // namespace adas
