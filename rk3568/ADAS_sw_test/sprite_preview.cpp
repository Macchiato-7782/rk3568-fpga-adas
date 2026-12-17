//==============================================================================
// sprite_preview.cpp : 自行车/摩托车 3D 形体候选图 (输出 PNG 供挑选)
//------------------------------------------------------------------------------
// 追车视图是"从后往前"看, 所有形体必须是【后视】:
//   自行车后视 = 竖窄后轮 + 挡泥板/货架 + 跨骑的腿 + 骑者背影 + 两侧车把端头
//   摩托车后视 = 宽后胎 + 尾部/尾灯 + 跨骑的腿 + 骑者背影 + 后视镜(两侧上翘)
//   后筐/尾箱在骑者"身后"(离相机更近) -> 画在躯干之上(遮挡正确)
// 编译: bash build (见文件尾注释)
//==============================================================================
#include "adas_canvas_cv.h"

#include <opencv2/opencv.hpp>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace adas;

static Color C3(int r, int g, int b, int a = 255)
{
    return Color((uint8_t)r, (uint8_t)g, (uint8_t)b, (uint8_t)a);
}
static Color mixc(const Color& a, const Color& b, float k)
{
    if (k < 0) k = 0; else if (k > 1) k = 1;
    return Color((uint8_t)(a.r + (b.r - a.r) * k), (uint8_t)(a.g + (b.g - a.g) * k),
                 (uint8_t)(a.b + (b.b - a.b) * k), (uint8_t)(a.a + (b.a - a.a) * k));
}
static void rrect(std::vector<Pt2>& out, float x, float y, float w, float h, float r, int seg = 4)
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
static void epoly(std::vector<Pt2>& out, float cx, float cy, float rx, float ry, int N = 16)
{
    out.clear();
    for (int i = 0; i < N; ++i) {
        const float a = 6.28318f * i / N;
        out.push_back(Pt2(cx + std::cos(a) * rx, cy + std::sin(a) * ry));
    }
}
static void redge(Canvas& c, const std::vector<Pt2>& q, const Color& col, float t = 1.0f)
{
    for (size_t i = 0; i < q.size(); ++i) {
        const Pt2& a = q[i]; const Pt2& b = q[(i + 1) % q.size()];
        c.line(a.x, a.y, b.x, b.y, col, t);
    }
}
struct Pal { Color base, hi, lo, dark, edge; };
static Pal pal_of(const Color& base)
{
    Pal p;
    p.base = base;
    p.hi   = mixc(base, C3(255, 255, 255), 0.22f);
    p.lo   = mixc(base, C3(0, 0, 0), 0.24f);
    p.dark = C3(30, 38, 50);
    p.edge = C3(10, 14, 20, 150);
    return p;
}
static void shadow(Canvas& c, float sx, float sy, float w)
{
    std::vector<Pt2> q;
    epoly(q, sx, sy + w * 0.02f, w * 0.58f, std::max(1.4f, w * 0.15f));
    c.fillPoly(q, C3(0, 0, 0, 70));
    epoly(q, sx, sy + w * 0.02f, w * 0.36f, std::max(1.0f, w * 0.09f));
    c.fillPoly(q, C3(0, 0, 0, 55));
}

//==============================================================================
// 参考: 现有 轿车 / 公交 / 行人 (与 adas_chase.cpp 一致)
//==============================================================================
static void ref_car(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    const float bh = h * 0.56f, ch = h * 0.44f;
    rrect(q, sx - w * 0.54f, sy - h * 0.22f, w * 0.15f, h * 0.22f, rr * 0.5f); c.fillPoly(q, P.dark);
    rrect(q, sx + w * 0.39f, sy - h * 0.22f, w * 0.15f, h * 0.22f, rr * 0.5f); c.fillPoly(q, P.dark);
    rrect(q, sx - w * 0.33f, sy - bh - ch + h * 0.04f, w * 0.66f, ch, rr);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 1.0f);
    rrect(q, sx - w * 0.26f, sy - bh - ch + h * 0.10f, w * 0.52f, ch * 0.56f, rr * 0.7f);
    c.fillPoly(q, C3(28, 38, 54));
    rrect(q, sx - w * 0.5f, sy - bh, w, bh, rr);
    c.fillPoly(q, P.base); redge(c, q, P.edge, 1.1f);
    rrect(q, sx - w * 0.44f, sy - bh + h * 0.035f, w * 0.88f, h * 0.06f, rr * 0.4f);
    c.fillPoly(q, P.hi);
    const float tw = w * 0.17f, th = std::max(1.6f, h * 0.11f);
    rrect(q, sx - w * 0.46f, sy - bh * 0.60f, tw, th, rr * 0.4f); c.fillPoly(q, C3(158, 46, 42));
    rrect(q, sx + w * 0.29f, sy - bh * 0.60f, tw, th, rr * 0.4f); c.fillPoly(q, C3(158, 46, 42));
}
static void ref_bus(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    rrect(q, sx - w * 0.5f, sy - h, w, h, rr);
    c.fillPoly(q, P.base); redge(c, q, P.edge, 1.2f);
    rrect(q, sx - w * 0.44f, sy - h * 0.74f, w * 0.88f, h * 0.20f, rr * 0.4f);
    c.fillPoly(q, C3(34, 48, 66));
    rrect(q, sx - w * 0.44f, sy - h * 0.30f, w * 0.88f, std::max(1.5f, h * 0.05f), 1.0f);
    c.fillPoly(q, P.lo);
    rrect(q, sx - w * 0.50f, sy - h * 0.15f, w * 0.16f, h * 0.15f, rr * 0.4f); c.fillPoly(q, P.dark);
    rrect(q, sx + w * 0.34f, sy - h * 0.15f, w * 0.16f, h * 0.15f, rr * 0.4f); c.fillPoly(q, P.dark);
}
static void ref_person(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    const float hw = std::max(1.8f, w * 0.32f);
    epoly(q, sx, sy - h * 0.86f, hw, hw * 0.95f, 14);
    c.fillPoly(q, mixc(base, C3(255, 255, 255), 0.28f)); redge(c, q, P.edge, 0.8f);
    rrect(q, sx - w * 0.38f, sy - h * 0.74f, w * 0.76f, h * 0.40f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    rrect(q, sx - w * 0.28f, sy - h * 0.36f, w * 0.20f, h * 0.36f, rr * 0.4f); c.fillPoly(q, P.lo);
    rrect(q, sx + w * 0.08f, sy - h * 0.36f, w * 0.20f, h * 0.36f, rr * 0.4f); c.fillPoly(q, P.lo);
}

//==============================================================================
// 公共零件 (后视)
//==============================================================================
// 骑者的腿 (跨骑, 从胯到脚), 自行车/摩托共用; spread=腿外沿半宽, shoe=鞋/靴高度
static void legs(Canvas& cc, float sx, float sy, float w, float h,
                 float hipY, float footY, float spread, const Color& col, const Color& dark, bool shoe)
{
    std::vector<Pt2> q;
    const float lw = w * 0.10f;
    for (int s = -1; s <= 1; s += 2)
    {
        rrect(q, sx + s * spread - lw * 0.5f, sy - hipY, lw, hipY - footY, std::max(1.0f, lw * 0.45f));
        cc.fillPoly(q, col);
        if (shoe)
        {
            rrect(q, sx + s * spread - lw * 0.62f, sy - footY - h * 0.035f, lw * 1.24f, h * 0.055f,
                  std::max(1.0f, lw * 0.4f));
            cc.fillPoly(q, dark);
        }
    }
}
// 车把两侧端头 + 双臂 (后视: 只露两侧, 不横穿胸口)
static void bars_arms(Canvas& cc, float sx, float sy, float w, float h,
                      float barY, float gripX, const Color& base, const Color& lo, const Color& dark)
{
    std::vector<Pt2> q;
    for (int s = -1; s <= 1; s += 2)
    {
        rrect(q, sx + (s > 0 ? w * 0.14f : -w * 0.30f), sy - barY, w * 0.16f, h * 0.045f,
              std::max(1.0f, h * 0.02f));
        cc.fillPoly(q, lo);                                             // 车把端头
        rrect(q, sx + (s > 0 ? w * gripX : -w * gripX - w * 0.05f), sy - barY - h * 0.012f,
              w * 0.05f, h * 0.07f, std::max(1.0f, w * 0.02f));
        cc.fillPoly(q, dark);                                           // 握把
    }
    cc.line(sx - w * 0.15f, sy - h * 0.70f, sx - w * gripX, sy - barY + h * 0.03f, base,
            std::max(1.0f, w * 0.05f));
    cc.line(sx + w * 0.15f, sy - h * 0.70f, sx + w * gripX, sy - barY + h * 0.03f, base,
            std::max(1.0f, w * 0.05f));
}
// 后视镜 (摩托): 两侧上翘小镜
static void mirrors(Canvas& cc, float sx, float sy, float w, float h, const Color& dark)
{
    std::vector<Pt2> q;
    for (int s = -1; s <= 1; s += 2)
    {
        cc.line(sx + s * w * 0.29f, sy - h * 0.66f, sx + s * w * 0.37f, sy - h * 0.80f, dark,
                std::max(1.0f, w * 0.035f));
        epoly(q, sx + s * w * 0.38f, sy - h * 0.82f, w * 0.055f, h * 0.045f, 10);
        cc.fillPoly(q, dark);
    }
}

//==============================================================================
// 自行车候选 (后视)
//==============================================================================
// A 标准: 后轮+挡泥板货架+跨骑腿+背影+两侧车把
static void bike_a(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.16f, w * 0.115f, h * 0.16f, 14); c.fillPoly(q, P.dark);   // 后轮
    epoly(q, sx, sy - h * 0.16f, w * 0.055f, h * 0.095f, 12); c.fillPoly(q, P.hi);    // 轮毂
    rrect(q, sx - w * 0.16f, sy - h * 0.315f, w * 0.32f, h * 0.045f, rr * 0.5f);
    c.fillPoly(q, P.lo);                                                              // 挡泥板/货架
    legs(c, sx, sy, w, h, 0.47f, 0.12f, w * 0.13f, P.lo, P.dark, true);               // 腿
    rrect(q, sx - w * 0.11f, sy - h * 0.49f, w * 0.22f, h * 0.05f, rr * 0.6f);
    c.fillPoly(q, P.dark);                                                            // 座
    rrect(q, sx - w * 0.18f, sy - h * 0.75f, w * 0.36f, h * 0.28f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);                                   // 背影
    epoly(q, sx, sy - h * 0.82f, w * 0.115f, h * 0.085f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);                                   // 头
    bars_arms(c, sx, sy, w, h, 0.58f, 0.27f, base, P.lo, P.dark);
}
// B A+后车筐 (筐在骑者身后=离相机更近, 画在躯干之上)
static void bike_b(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.15f, w * 0.115f, h * 0.15f, 14); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.15f, w * 0.055f, h * 0.09f, 12); c.fillPoly(q, P.hi);
    legs(c, sx, sy, w, h, 0.45f, 0.11f, w * 0.14f, P.lo, P.dark, true);
    rrect(q, sx - w * 0.17f, sy - h * 0.76f, w * 0.34f, h * 0.28f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    epoly(q, sx, sy - h * 0.83f, w * 0.115f, h * 0.085f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);
    rrect(q, sx - w * 0.21f, sy - h * 0.60f, w * 0.42f, h * 0.20f, rr * 0.5f);
    c.fillPoly(q, P.dark); redge(c, q, P.edge, 0.9f);                                 // 后筐(遮挡骑者腰)
    c.line(sx - w * 0.21f, sy - h * 0.50f, sx + w * 0.21f, sy - h * 0.50f, P.lo, std::max(1.0f, w * 0.03f));
    bars_arms(c, sx, sy, w, h, 0.58f, 0.28f, base, P.lo, P.dark);
}
// C 公路车: 细轮 + 低伏(躯干短、头低) + 下弯把
static void bike_c(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.17f, w * 0.085f, h * 0.17f, 14); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.17f, w * 0.04f, h * 0.10f, 12); c.fillPoly(q, P.hi);
    legs(c, sx, sy, w, h, 0.44f, 0.14f, w * 0.12f, P.lo, P.dark, false);
    rrect(q, sx - w * 0.16f, sy - h * 0.68f, w * 0.32f, h * 0.24f, rr * 1.3f);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);                                   // 低伏背影
    epoly(q, sx, sy - h * 0.73f, w * 0.10f, h * 0.075f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);
    bars_arms(c, sx, sy, w, h, 0.54f, 0.29f, base, P.lo, P.dark);
    rrect(q, sx - w * 0.34f, sy - h * 0.40f, w * 0.05f, h * 0.12f, rr * 0.4f); c.fillPoly(q, P.dark);
    rrect(q, sx + w * 0.29f, sy - h * 0.40f, w * 0.05f, h * 0.12f, rr * 0.4f); c.fillPoly(q, P.dark);
}
// D 圆润简约: 大轮 + 小骑者大头盔 + 短腿
static void bike_d(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.18f, w * 0.14f, h * 0.18f, 16); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.18f, w * 0.07f, h * 0.11f, 12); c.fillPoly(q, P.hi);
    rrect(q, sx - w * 0.17f, sy - h * 0.34f, w * 0.34f, h * 0.05f, rr * 0.5f); c.fillPoly(q, P.lo);
    legs(c, sx, sy, w, h, 0.46f, 0.13f, w * 0.12f, P.lo, P.dark, true);
    rrect(q, sx - w * 0.16f, sy - h * 0.72f, w * 0.32f, h * 0.26f, rr * 1.6f);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    epoly(q, sx, sy - h * 0.80f, w * 0.145f, h * 0.115f, 16);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);                                   // 大头盔
    bars_arms(c, sx, sy, w, h, 0.56f, 0.28f, base, P.lo, P.dark);
}

//==============================================================================
// 摩托车候选 (后视)
//==============================================================================
// A 标准: 宽后胎+尾部/尾灯+跨骑腿+背影+后视镜
static void moto_a(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.17f, w * 0.155f, h * 0.17f, 14); c.fillPoly(q, P.dark);   // 宽后胎
    epoly(q, sx, sy - h * 0.17f, w * 0.075f, h * 0.095f, 12); c.fillPoly(q, P.hi);
    rrect(q, sx - w * 0.22f, sy - h * 0.44f, w * 0.44f, h * 0.20f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.1f);                                   // 尾部
    rrect(q, sx - w * 0.11f, sy - h * 0.355f, w * 0.22f, h * 0.05f, rr * 0.4f);
    c.fillPoly(q, C3(198, 44, 38));                                                   // 尾灯
    legs(c, sx, sy, w, h, 0.48f, 0.13f, w * 0.185f, P.lo, P.dark, true);              // 腿(跨骑)
    rrect(q, sx - w * 0.20f, sy - h * 0.82f, w * 0.40f, h * 0.30f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);                                   // 背影
    epoly(q, sx, sy - h * 0.89f, w * 0.115f, h * 0.085f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);                                   // 头
    bars_arms(c, sx, sy, w, h, 0.64f, 0.30f, base, P.lo, P.dark);
    mirrors(c, sx, sy, w, h, P.dark);
}
// B 踏板/外卖: 宽阔车身 + 大货箱(遮骑者背) + 骑者头 + 后视镜
static void moto_b(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.13f, w * 0.13f, h * 0.13f, 14); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.13f, w * 0.06f, h * 0.07f, 12); c.fillPoly(q, P.hi);
    rrect(q, sx - w * 0.27f, sy - h * 0.42f, w * 0.54f, h * 0.24f, rr * 1.4f);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.1f);                                   // 宽车身
    rrect(q, sx - w * 0.12f, sy - h * 0.35f, w * 0.24f, h * 0.045f, rr * 0.4f);
    c.fillPoly(q, C3(198, 44, 38));                                                   // 尾灯
    legs(c, sx, sy, w, h, 0.46f, 0.12f, w * 0.20f, P.lo, P.dark, true);
    rrect(q, sx - w * 0.19f, sy - h * 0.80f, w * 0.38f, h * 0.30f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);                                   // 背影
    epoly(q, sx, sy - h * 0.87f, w * 0.105f, h * 0.08f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);                                   // 头
    rrect(q, sx - w * 0.24f, sy - h * 0.72f, w * 0.48f, h * 0.30f, rr * 0.5f);
    c.fillPoly(q, P.dark); redge(c, q, P.edge, 0.9f);                                 // 外卖箱(遮背)
    c.line(sx - w * 0.24f, sy - h * 0.58f, sx + w * 0.24f, sy - h * 0.58f, P.lo, std::max(1.0f, w * 0.035f));
    bars_arms(c, sx, sy, w, h, 0.60f, 0.32f, base, P.lo, P.dark);
    mirrors(c, sx, sy, w, h, P.dark);
}
// C 大排量: 特宽胎 + 排气 + 跨骑腿 + 背影 + 后视镜
static void moto_c(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.18f, w * 0.185f, h * 0.18f, 14); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.18f, w * 0.09f, h * 0.10f, 12); c.fillPoly(q, P.hi);
    rrect(q, sx + w * 0.16f, sy - h * 0.32f, w * 0.22f, h * 0.08f, rr * 0.8f);
    c.fillPoly(q, P.lo);                                                              // 排气
    rrect(q, sx - w * 0.22f, sy - h * 0.48f, w * 0.44f, h * 0.22f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.1f);
    rrect(q, sx - w * 0.10f, sy - h * 0.395f, w * 0.20f, h * 0.05f, rr * 0.4f);
    c.fillPoly(q, C3(198, 44, 38));
    legs(c, sx, sy, w, h, 0.50f, 0.14f, w * 0.20f, P.lo, P.dark, true);
    rrect(q, sx - w * 0.22f, sy - h * 0.86f, w * 0.44f, h * 0.32f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    epoly(q, sx, sy - h * 0.93f, w * 0.12f, h * 0.085f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);
    bars_arms(c, sx, sy, w, h, 0.66f, 0.32f, base, P.lo, P.dark);
    mirrors(c, sx, sy, w, h, P.dark);
}
// D 极简: 胎+尾+尾灯+骑者+镜
static void moto_d(Canvas& c, float sx, float sy, float w, float h, const Color& base)
{
    Pal P = pal_of(base);
    const float rr = std::max(1.0f, w * 0.07f);
    std::vector<Pt2> q;
    shadow(c, sx, sy, w);
    epoly(q, sx, sy - h * 0.16f, w * 0.15f, h * 0.16f, 14); c.fillPoly(q, P.dark);
    epoly(q, sx, sy - h * 0.16f, w * 0.07f, h * 0.09f, 12); c.fillPoly(q, P.hi);
    rrect(q, sx - w * 0.21f, sy - h * 0.42f, w * 0.42f, h * 0.19f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    rrect(q, sx - w * 0.10f, sy - h * 0.345f, w * 0.20f, h * 0.045f, rr * 0.4f);
    c.fillPoly(q, C3(198, 44, 38));
    legs(c, sx, sy, w, h, 0.46f, 0.12f, w * 0.175f, P.lo, P.dark, true);
    rrect(q, sx - w * 0.19f, sy - h * 0.84f, w * 0.38f, h * 0.32f, rr);
    c.fillPoly(q, base); redge(c, q, P.edge, 1.0f);
    epoly(q, sx, sy - h * 0.91f, w * 0.11f, h * 0.08f, 12);
    c.fillPoly(q, P.hi); redge(c, q, P.edge, 0.8f);
    mirrors(c, sx, sy, w, h, P.dark);
}

typedef void (*DrawFn)(Canvas&, float, float, float, float, const Color&);

static void label(Canvas& c, float x, float y, const char* s, float size, const Color& col)
{
    c.text(x, y, s, size, col, true);
}
static void draw_cell(Canvas& c, float x0, float y0, float cw, float ch,
                      DrawFn fn, const char* name, const Color& base, int idx)
{
    const float Hh[4] = { 230.0f, 104.0f, 50.0f, 28.0f };
    const float xs[4] = { 0.17f, 0.42f, 0.64f, 0.82f };
    const float gy = y0 + ch - 40.0f;
    char buf[64];
    label(c, x0 + 14, y0 + 8, name, 15.0f, C3(150, 240, 255));
    for (int i = 0; i < 4; i++)
    {
        const float hh = Hh[i];
        fn(c, x0 + cw * xs[i], gy, hh * 0.60f, hh, base);
    }
    snprintf(buf, sizeof(buf), "#%d", idx);
    label(c, x0 + cw - 46, y0 + 8, buf, 15.0f, C3(110, 130, 152));
}

int main()
{
    const int W = 1800, H = 1180;
    const Color AMBER = C3(240, 178, 52);        // 自行车色
    const Color CARC  = C3(206, 216, 230);       // 摩托: 与轿车同色系

    {
        cv::Mat img(H, W, CV_8UC3, cv::Scalar(16, 20, 28));
        CvCanvas c(img);
        label(c, 24, 16, "BICYCLE CANDIDATES (REAR view) A/B/C/D + reference  (big 230 / 104 / 50 / 28 px)",
              21.0f, C3(140, 244, 255));
        const float cw = (W - 40) / 4.0f, ch = (H - 120) / 2.0f;
        draw_cell(c, 20, 56, cw, ch, ref_car, "REF car", CARC, 0);
        draw_cell(c, 20 + cw, 56, cw, ch, ref_person, "REF person", C3(72, 214, 176), 0);
        draw_cell(c, 20, 56 + ch, cw, ch, bike_a, "A standard", AMBER, 1);
        draw_cell(c, 20 + cw, 56 + ch, cw, ch, bike_b, "B +basket", AMBER, 2);
        draw_cell(c, 20 + 2 * cw, 56 + ch, cw, ch, bike_c, "C road-bike", AMBER, 3);
        draw_cell(c, 20 + 3 * cw, 56 + ch, cw, ch, bike_d, "D round", AMBER, 4);
        cv::imwrite("./sprite_candidates/01_bike_candidates.png", img);
        printf("bike image done\n");
    }
    {
        cv::Mat img(H, W, CV_8UC3, cv::Scalar(16, 20, 28));
        CvCanvas c(img);
        label(c, 24, 16, "MOTORCYCLE CANDIDATES (REAR view) A/B/C/D + reference  (big 230 / 104 / 50 / 28 px)",
              21.0f, C3(140, 244, 255));
        const float cw = (W - 40) / 4.0f, ch = (H - 120) / 2.0f;
        draw_cell(c, 20, 56, cw, ch, ref_car, "REF car", CARC, 0);
        draw_cell(c, 20 + cw, 56, cw, ch, ref_bus, "REF bus", CARC, 0);
        draw_cell(c, 20, 56 + ch, cw, ch, moto_a, "A standard", CARC, 1);
        draw_cell(c, 20 + cw, 56 + ch, cw, ch, moto_b, "B scooter+box", CARC, 2);
        draw_cell(c, 20 + 2 * cw, 56 + ch, cw, ch, moto_c, "C big-bike", CARC, 3);
        draw_cell(c, 20 + 3 * cw, 56 + ch, cw, ch, moto_d, "D minimal", CARC, 4);
        cv::imwrite("./sprite_candidates/02_moto_candidates.png", img);
        printf("moto image done\n");
    }
    return 0;
}
