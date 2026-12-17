//==============================================================================
// adas_cockpit.cpp : 座舱/HUD 渲染实现
//==============================================================================
#include "adas_cockpit.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>

namespace adas {

static const Color C_BG_DARK    { 10, 14, 20, 200 };
static const Color C_BG_PANEL   { 16, 20, 30, 255 };
static const Color C_WHITE      { 232, 237, 244, 255 };
static const Color C_GRAY       { 148, 163, 184, 255 };
static const Color C_GRAY_DIM   { 107, 118, 134, 255 };
static const Color C_GREEN      { 34, 197, 94, 255 };
static const Color C_CYAN       { 34, 211, 238, 255 };
static const Color C_AMBER      { 245, 158, 11, 255 };
static const Color C_RED        { 239, 68, 68, 255 };
static const Color C_RED_DIM    { 127, 29, 29, 255 };
static const Color C_AMBER_DIM  { 113, 63, 18, 255 };
static const Color C_GREEN_DIM  { 20, 83, 45, 255 };
static const Color C_ORANGE     { 249, 115, 22, 255 };

//------------------------------------------------------------------------------
// 颜色/名称辅助
//------------------------------------------------------------------------------
static const Color CAT_COLORS[8] = {
    { 255, 0, 0 }, { 255, 140, 0 }, { 0, 255, 0 }, { 255, 255, 0 },
    { 0, 255, 255 }, { 0, 0, 255 }, { 180, 105, 255 }, { 128, 128, 128 }
};

Color cat_color(int cat)
{
    if (cat < 0 || cat > 7) return CAT_COLORS[7];
    return CAT_COLORS[cat];
}

Color state_color(DrvState s)
{
    switch (s)
    {
        case S_DRIVE:      return C_GREEN;
        case S_DECEL:      return C_AMBER;
        case S_RED_STOP:   return C_RED;
        case S_SIGNAL_RUN: return C_RED;
        case S_TURN_L:
        case S_TURN_R:     return C_CYAN;
        case S_BLOCKED:    return C_RED;
        case S_SIDE_WARN:  return C_AMBER;
        case S_PED_BRAKE:
        case S_FCW_BRAKE:  return C_RED;
        case S_STOP:       return C_GRAY;
        case S_STOP_SIGN:  return C_AMBER;
        case S_ZEBRA:      return C_AMBER;
        default:           return C_GRAY;
    }
}

static const char* L(const HudCfg& cfg, const char* cn, const char* en)
{
    return cfg.chinese ? cn : en;
}

//------------------------------------------------------------------------------
// 限速牌图标 (视频HUD/座舱/鸟瞰/3D 共用)
//------------------------------------------------------------------------------
void draw_speed_sign(Canvas& c, float cx, float cy, float r, int limit,
                     bool overspeed, float tsec)
{
    if (limit <= 0 || r < 6.0f) return;
    const float th = std::max(2.0f, r * 0.20f);            // 红环厚度
    // 超速: 外圈红色光晕脉冲
    if (overspeed)
    {
        const float pulse = 0.5f + 0.5f * sinf(6.28318f * 2.0f * tsec);
        c.fillCircle(cx, cy, r * (1.28f + 0.10f * pulse),
                     Color(239, 68, 68, (uint8_t)(70 + 100 * pulse)));
    }
    c.fillCircle(cx, cy, r, Color(12, 16, 22, 190));                   // 底衬
    c.fillCircle(cx, cy, r - 1.5f, Color(246, 247, 249, 255));         // 白底
    Color ring = overspeed
                     ? (sinf(6.28318f * 3.0f * tsec) > 0.0f
                            ? Color(255, 64, 48, 255) : Color(150, 28, 24, 255))
                     : Color(214, 38, 32, 255);                        // 国标红
    c.strokeCircle(cx, cy, r - th * 0.5f - 1.5f, ring, th);
    // 数字
    char b[16];
    snprintf(b, sizeof(b), "%d", limit);
    const float fs  = r * (limit >= 100 ? 0.80f : 0.98f);
    const float fsx = r * (limit >= 100 ? 0.62f : 0.50f);
    c.textCenter(cx - fsx, cy - r * 0.62f, fsx * 2.0f, r * 1.24f,
                 b, fs, Color(20, 22, 26, 255), true);
}

//------------------------------------------------------------------------------
// 停车牌 STOP 徽标: 红八边形 + 白边 + 白色 "STOP"
//------------------------------------------------------------------------------
void draw_stop_sign(Canvas& c, float cx, float cy, float r)
{
    if (r < 6.0f) return;
    auto oct_at = [&](float rr) {
        std::vector<Pt2> v;
        for (int i = 0; i < 8; i++)
        {
            const float a = 3.14159f / 8.0f + i * 3.14159f / 4.0f;   // 平顶朝上
            v.push_back(Pt2(cx + rr * cosf(a), cy + rr * sinf(a)));
        }
        return v;
    };
    c.fillCircle(cx, cy, r * 1.06f, Color(8, 10, 14, 170));      // 底衬
    c.fillPoly(oct_at(r), Color(200, 30, 26, 255));              // 红底
    const std::vector<Pt2> wi = oct_at(r * 0.90f);               // 内白边
    const float wt = std::max(1.2f, r * 0.075f);
    for (size_t i = 0; i < wi.size(); i++)
    {
        const Pt2& p0 = wi[i];
        const Pt2& p1 = wi[(i + 1) % wi.size()];
        c.line(p0.x, p0.y, p1.x, p1.y, Color(246, 248, 250, 255), wt);
    }
    c.textCenter(cx - r * 0.85f, cy - r * 0.40f, r * 1.70f, r * 0.80f, "STOP",
                 r * 0.50f, Color(250, 252, 254, 255), true);
}

static const char* state_name_en(DrvState s)
{
    switch (s)
    {
        case S_INIT:       return "INIT";
        case S_DRIVE:      return "DRIVE";
        case S_DECEL:      return "DECEL";
        case S_RED_STOP:   return "RED STOP";
        case S_SIGNAL_RUN: return "RED-LIGHT RUN!";
        case S_TURN_L:     return "TURN LEFT";
        case S_TURN_R:     return "TURN RIGHT";
        case S_BLOCKED:    return "SOLID LINE";
        case S_SIDE_WARN:  return "SIDE VEHICLE";
        case S_PED_BRAKE:  return "PED BRAKE!";
        case S_FCW_BRAKE:  return "CAR CLOSE!";
        case S_STOP:       return "STOPPED";
        case S_STOP_SIGN:  return "STOP SIGN";
        case S_ZEBRA:      return "ZEBRA";
    }
    return "?";
}

static const char* alarm_text_en(int alarm)
{
    switch (alarm)
    {
        case AL_RED_LIGHT_RUN: return "RED-LIGHT RUN!";
        case AL_SOLID_LINE:    return "NO LANE CHANGE!";
        case AL_PED:           return "PEDESTRIAN!";
        case AL_FCW:           return "CAR DANGER!";
        case AL_SIDE:          return "SIDE VEHICLE!";
        case AL_OVERTAKE:      return "OVERSPEED!";
        default:               return "";
    }
}

static const char* tl_name(const HudCfg& cfg, int tl)
{
    switch (tl)
    {
        case TL_RED:    return L(cfg, "红灯", "RED");
        case TL_GREEN:  return L(cfg, "绿灯", "GREEN");
        case TL_YELLOW: return L(cfg, "黄灯", "YELLOW");
        default:        return L(cfg, "未知", "-");
    }
}

static const char* lane_type_name(const HudCfg& cfg, int t)
{
    if (t == LT_DASHED) return L(cfg, "虚线", "DASH");
    if (t == LT_SOLID)  return L(cfg, "实线", "SOLID");
    return L(cfg, "未知", "UNK");
}

//------------------------------------------------------------------------------
// 箭头多边形 (dir: 1左 2上 3右; cx,cy 中心, s 半尺寸)
//------------------------------------------------------------------------------
static void arrow_pts(int dir, float cx, float cy, float s, std::vector<Pt2>& out)
{
    out.clear();
    if (dir == AR_STRAIGHT)
    {
        out.push_back({ cx, cy - 0.62f * s });
        out.push_back({ cx - 0.42f * s, cy - 0.02f * s });
        out.push_back({ cx - 0.16f * s, cy - 0.02f * s });
        out.push_back({ cx - 0.16f * s, cy + 0.62f * s });
        out.push_back({ cx + 0.16f * s, cy + 0.62f * s });
        out.push_back({ cx + 0.16f * s, cy - 0.02f * s });
        out.push_back({ cx + 0.42f * s, cy - 0.02f * s });
    }
    else if (dir == AR_LEFT)
    {
        out.push_back({ cx - 0.62f * s, cy });
        out.push_back({ cx + 0.02f * s, cy - 0.42f * s });
        out.push_back({ cx + 0.02f * s, cy - 0.16f * s });
        out.push_back({ cx + 0.62f * s, cy - 0.16f * s });
        out.push_back({ cx + 0.62f * s, cy + 0.16f * s });
        out.push_back({ cx + 0.02f * s, cy + 0.16f * s });
        out.push_back({ cx + 0.02f * s, cy + 0.42f * s });
    }
    else if (dir == AR_RIGHT)
    {
        out.push_back({ cx + 0.62f * s, cy });
        out.push_back({ cx - 0.02f * s, cy - 0.42f * s });
        out.push_back({ cx - 0.02f * s, cy - 0.16f * s });
        out.push_back({ cx - 0.62f * s, cy - 0.16f * s });
        out.push_back({ cx - 0.62f * s, cy + 0.16f * s });
        out.push_back({ cx - 0.02f * s, cy + 0.16f * s });
        out.push_back({ cx - 0.02f * s, cy + 0.42f * s });
    }
}

// 沿线画虚线
static void draw_dashed_line(Canvas& c, const std::vector<Pt2>& pts, const Color& col,
                             float t, float on, float off)
{
    for (size_t i = 1; i < pts.size(); i++)
    {
        float x1 = pts[i - 1].x, y1 = pts[i - 1].y;
        float x2 = pts[i].x, y2 = pts[i].y;
        float len = sqrtf((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
        if (len < 1.0f) continue;
        for (float d = 0.0f; d < len; d += on + off)
        {
            float d2 = std::min(d + on, len);
            c.line(x1 + (x2 - x1) * d / len, y1 + (y2 - y1) * d / len,
                   x1 + (x2 - x1) * d2 / len, y1 + (y2 - y1) * d2 / len, col, t);
        }
    }
}

static Color lane_line_color(int t)
{
    if (t == LT_DASHED) return C_GREEN;
    if (t == LT_SOLID)  return C_RED;
    return Color(107, 118, 134, 255);
}

//------------------------------------------------------------------------------
// 视频区 HUD
//------------------------------------------------------------------------------
// ---- 显示用状态名/色: 正常行驶 + 加速中 -> "加速中"(青色) ----
static bool ui_accel(const Output& o) { return o.state == S_DRIVE && o.accel_ui; }
static const char* ui_state_name(const Output& o, const HudCfg& cfg)
{
    if (ui_accel(o)) return cfg.chinese ? "加速中" : "ACCEL";
    if (o.state == S_FCW_BRAKE && o.alarm == AL_OBS)
        return cfg.chinese ? "障碍物减速" : "OBS BRAKE";
    return cfg.chinese ? state_name(o.state) : state_name_en(o.state);
}
static Color ui_state_color(const Output& o)
{
    if (ui_accel(o)) return Color(34, 211, 238);   // 加速: 青色
    return state_color(o.state);
}

void render_video_hud(Canvas& c, const Output& o,
                      const std::vector<DetBox>& dets,
                      const std::vector<std::vector<Pt2>>& lanes,
                      int lane_type[2], float fps, int fc,
                      const char* source, const HudCfg& cfg, float tsec,
                      const DebugHud* dbg)
{
    const int W = c.width();
    const int H = c.height();

    // ---- 车道线 ----
    for (int i = 0; i < 4 && i < (int)lanes.size(); i++)
    {
        const auto& pts = lanes[i];
        if (pts.size() < 2) continue;
        Color col;
        float t = 4.0f;
        if (i == 1) { col = lane_line_color(lane_type[0]); }
        else if (i == 2) { col = lane_line_color(lane_type[1]); }
        else { col = Color(255, 150, 0, 255); t = 2.0f; }

        if ((i == 1 && lane_type[0] == LT_DASHED) || (i == 2 && lane_type[1] == LT_DASHED))
            draw_dashed_line(c, pts, col, t, 14.0f, 9.0f);
        else
            for (size_t p = 1; p < pts.size(); p++)
                c.line(pts[p - 1].x, pts[p - 1].y, pts[p].x, pts[p].y, col, t);
    }

    // ---- 检测框 ----
    // 前车过近(二级碰撞)报警: 选最近的自车道内机动车 (与俯视图闪红同目标) -> 红框 + 淡红光
    const DetBox* fcw_tgt = nullptr;
    if (o.alarm == AL_FCW)
    {
        float bb = -1.0f;
        for (const auto& d : dets)
        {
            if (d.cat != 0) continue;
            if ((d.y + d.h) > bb) { bb = (d.y + d.h); fcw_tgt = &d; }
        }
    }
    // 前车过近(一级 贴脸点刹): 最近的自车道机动车 -> 常亮红框 (显示模式与障碍物一致; 不报警)
    const DetBox* near_tgt = nullptr;
    if (o.state == S_FCW_BRAKE && o.alarm == AL_NONE)
    {
        float nb = -1.0f;
        for (const auto& d : dets)
        {
            if (d.cat != 0) continue;
            if ((d.y + d.h) > nb) { nb = (d.y + d.h); near_tgt = &d; }
        }
    }
    for (const auto& d : dets)
    {
        Color col = cat_color(d.cat);
        c.strokeRect(d.x, d.y, d.w, d.h, col, 2.0f);
        // 被选中观察的红绿灯: 外圈高亮黄描边
        if (d.tl_active)
        {
            c.strokeRect(d.x - 5.0f, d.y - 5.0f, d.w + 10.0f, d.h + 10.0f,
                         Color(250, 204, 21, 255), 3.0f);
        }
        if (&d == fcw_tgt)   // 前车危险(二级): 粗红框 + 淡红光 + 2Hz 闪
        {
            const bool fl = sinf(6.28318f * 2.0f * tsec) > 0.0f;
            c.strokeRect(d.x - 7.0f, d.y - 7.0f, d.w + 14.0f, d.h + 14.0f,
                         Color(239, 68, 68, 75), fl ? 6.0f : 3.0f);
            c.strokeRect(d.x - 2.5f, d.y - 2.5f, d.w + 5.0f, d.h + 5.0f,
                         fl ? Color(255, 72, 72, 255) : Color(160, 26, 26, 255), 4.0f);
        }
        else if (&d == near_tgt)   // 前车过近(一级 点刹): 常亮红框, 不闪 (与障碍物显示级一致)
        {
            c.strokeRect(d.x - 2.5f, d.y - 2.5f, d.w + 5.0f, d.h + 5.0f, Color(239, 68, 68, 255), 3.0f);
        }
        if (!d.label.empty())
        {
            float tw = c.textWidth(d.label, 13.0f) + 12.0f;
            float ly = d.y - 26.0f;
            if (ly < 0) ly = d.y + d.h + 2.0f;
            c.fillRRect(d.x - 1.0f, ly, tw, 24.0f, 6.0f, Color(col.r, col.g, col.b, 200));
            c.text(d.x + 5.0f, ly + 4.0f, d.label, 13.0f, C_WHITE, true);
        }
    }

    // ---- 顶部状态条 ----
    c.fillRect(0, 0, (float)W, 34.0f, C_BG_DARK);
    c.text(12, 7, L(cfg, "ADAS 智能辅助驾驶", "ADAS HMI"), 16.0f, C_WHITE, true);

    // 输入源徽标
    {
        Color sc = C_GRAY;
        if (strcmp(source, "PCIe") == 0) sc = C_GREEN;
        else if (strcmp(source, "UDP") == 0) sc = C_CYAN;
        else if (strcmp(source, "VIDEO") == 0) sc = C_ORANGE;
        float bw = c.textWidth(source, 13.0f) + 26.0f;
        c.fillRRect((float)(W - bw - 150.0f), 6.0f, bw, 22.0f, 11.0f, Color(sc.r, sc.g, sc.b, 60));
        c.text((float)(W - bw - 137.0f), 9.0f, source, 13.0f, sc, true);
    }
    char info[64];
    snprintf(info, sizeof(info), "FPS %.1f  %d", fps + FPS_DISPLAY_OFFSET, fc);
    c.text((float)(W - 122.0f), 7, info, 14.0f, C_WHITE, true, 0);

    // ---- 状态徽标 (左上) ----
    {
        const char* sn = ui_state_name(o, cfg);
        float tw = c.textWidth(sn, 15.0f);
        Color sc = ui_state_color(o);
        c.fillRRect(12, 42, tw + 34.0f, 30.0f, 15.0f, Color(sc.r, sc.g, sc.b, 210));
        c.text(29, 48, sn, 15.0f, C_WHITE, true);
    }

    // ---- 车道线类型文本 ----
    {
        char lt[64];
        snprintf(lt, sizeof(lt), "L:%s R:%s",
                 lane_type_name(cfg, lane_type[0]), lane_type_name(cfg, lane_type[1]));
        c.text(14, 84, lt, 13.0f, C_GRAY, false);
    }

    // ---- 红绿灯徽标 (右上) ----
    {
        const float bw = 138.0f, bh = 96.0f;
        const float bx = (float)W - bw - 12.0f, by = 42.0f;
        c.fillRRect(bx, by, bw, bh, 14.0f, C_BG_DARK);
        Color cols[3] = { C_RED, C_AMBER, C_GREEN };
        Color dims[3] = { C_RED_DIM, C_AMBER_DIM, C_GREEN_DIM };
        // 枚举顺序 TL_RED=1, TL_GREEN=2, TL_YELLOW=3 -> 徽标位置 红0 黄1 绿2
        int ai = -1;
        if (o.tl_color == TL_RED) ai = 0;
        else if (o.tl_color == TL_YELLOW) ai = 1;
        else if (o.tl_color == TL_GREEN) ai = 2;
        for (int i = 0; i < 3; i++)
        {
            float cx = bx + 34.0f + i * 35.0f;
            float cy = by + 28.0f;
            if (ai == i)
            {
                c.fillCircle(cx, cy, 18.0f, Color(cols[i].r, cols[i].g, cols[i].b, 60));
                c.fillCircle(cx, cy, 11.0f, cols[i]);
            }
            else
            {
                c.fillCircle(cx, cy, 11.0f, dims[i]);
            }
        }
        const char* tn = tl_name(cfg, o.tl_color);
        c.text(bx + bw * 0.5f, by + 62.0f, tn, 15.0f, C_WHITE, true, 1);
    }

    // ---- 限速牌 (锁存值常驻; 超速爆闪) ----
    //   视频 HUD: 固定尺寸 (与红绿灯徽标同做法), 位置在红绿灯徽标正下方
    draw_speed_sign(c, (float)W - 81.0f, 205.0f, 46.0f, o.speed_limit,
                    o.alarm == AL_OVERTAKE, tsec);
    // ---- 停车牌徽标 (限速牌正下方; 识别到~减速结束恢复后消失) ----
    if (o.stop_ui)
        draw_stop_sign(c, (float)W - 81.0f, 310.0f, 40.0f);

    // ---- 行为箭头 (底部中央) ----
    if (o.arrow != AR_NONE)
    {
        float cx = (float)W * 0.5f;
        float cy = (float)H - 100.0f;
        float s = 72.0f;
        // 呼吸动画
        float breathe = 1.0f + 0.03f * sinf(2.0f * 3.14159f * 0.5f * tsec);
        c.fillRRect(cx - 92.0f * breathe, cy - 92.0f * breathe,
                    184.0f * breathe, 184.0f * breathe, 26.0f, Color(0, 0, 0, 120));
        std::vector<Pt2> glow, pts;
        arrow_pts(o.arrow, cx, cy, s * 1.30f, glow);
        arrow_pts(o.arrow, cx, cy, s, pts);
        c.fillPoly(glow, Color(97, 218, 251, 50));
        c.fillPoly(pts, C_GREEN);
        if (o.alarm != AL_NONE)
            c.strokeCircle(cx, cy, s * 1.10f, Color(239, 68, 68, 200), 5.0f);
    }
    else if (o.stopped)
    {
        // 停车指示: 八角停牌
        float cx = (float)W * 0.5f;
        float cy = (float)H - 100.0f;
        float r = 66.0f;
        std::vector<Pt2> oct;
        for (int i = 0; i < 8; i++)
        {
            float a = 3.14159f / 8.0f + i * 3.14159f / 4.0f;
            oct.push_back({ cx + r * cosf(a), cy + r * sinf(a) });
        }
        c.fillPoly(oct, Color(0, 0, 0, 120));
        c.fillPoly(oct, Color(239, 68, 68, 220));
        std::vector<Pt2> octi;
        for (int i = 0; i < 8; i++)
        {
            float a = 3.14159f / 8.0f + i * 3.14159f / 4.0f;
            octi.push_back({ cx + (r - 8) * cosf(a), cy + (r - 8) * sinf(a) });
        }
        c.fillPoly(octi, C_RED);
        const char* st = L(cfg, "停", "STOP");
        c.text(cx, cy - 13.0f, st, 26.0f, C_WHITE, true, 1);
    }

    // ---- 报警边框 (脉冲, 下限 150 保证任何相位都醒目) ----
    if (o.alarm != AL_NONE)
    {
        float pulse = 0.5f + 0.5f * sinf(2.0f * 3.14159f * 2.0f * tsec);
        uint8_t a = (uint8_t)(150.0f + 60.0f * pulse);
        c.strokeRect(3, 3, (float)(W - 6), (float)(H - 6), Color(239, 68, 68, a), 8.0f);

        // 报警横幅
        const char* at = cfg.chinese ? alarm_text(o.alarm) : alarm_text_en(o.alarm);
        float tw = c.textWidth(at, 20.0f);
        float bw = tw + 76.0f;
        float bx = (W - bw) * 0.5f;
        c.fillRRect(bx, 42.0f, bw, 42.0f, 12.0f, Color(220, 38, 38, 210));
        // 警告三角
        std::vector<Pt2> tri;
        tri.push_back({ bx + 26.0f, 54.0f });
        tri.push_back({ bx + 38.0f, 72.0f });
        tri.push_back({ bx + 14.0f, 72.0f });
        c.fillPoly(tri, C_WHITE);
        c.text(bx + 48.0f, 51.0f, at, 20.0f, C_WHITE, true);
    }

    // ---- 调试 HUD (D 键) ----
    if (dbg && dbg->visible)
    {
        const float px = 14.0f, py = 112.0f, pw = 470.0f;
        float ph = 20.0f;
        if (!dbg->tl_boxes.empty()) ph += 17.0f * (float)std::min(4, (int)dbg->tl_boxes.size());
        ph += 64.0f + 110.0f;   // + 性能/链路/分阶段/限速牌 区(全高, 防文字超出面板底)
        c.fillRRect(px, py, pw, ph, 10.0f, Color(8, 12, 20, 205));

        char line[160];
        float ly = py + 6.0f;
        // 灯
        snprintf(line, sizeof(line), "TL n=%d pick=%d 确认色=%s 候选=%s %d/%d(0.01s)",
                 (int)dbg->tl_boxes.size(), dbg->tl_pick,
                 dbg->tl_color == TL_RED ? "R" : dbg->tl_color == TL_GREEN ? "G" :
                 dbg->tl_color == TL_YELLOW ? "Y" : "?",
                 dbg->tl_cand == TL_RED ? "R" : dbg->tl_cand == TL_GREEN ? "G" :
                 dbg->tl_cand == TL_YELLOW ? "Y" : "?",
                 dbg->tl_cnt, dbg->tl_need);
        c.text(px + 10, ly, line, 13.0f, C_WHITE, true);
        ly += 17.0f;
        int shown = 0;
        for (const auto& b : dbg->tl_boxes)
        {
            if (shown++ >= 4) break;
            const char* st = b.tl_state == 1 ? "R" : b.tl_state == 2 ? "G" : b.tl_state == 3 ? "Y" : "?";
            snprintf(line, sizeof(line), "  [%d] %s cx=%.0f cy=%.0f nr=%d ng=%d ny=%d",
                     shown - 1, st, b.cx, b.cy, b.nr, b.ng, b.ny);
            c.text(px + 10, ly, line, 13.0f, C_GRAY);
            ly += 17.0f;
        }
        // 前车/行人
        bool fd = dbg->front_has && dbg->front_dhdt > 0.008f && dbg->front_bottom > 0.30f;
        bool pd = dbg->ped_has && dbg->ped_dhdt > 0.02f && dbg->ped_bottom > 0.30f;
        float ttc = (dbg->front_dhdt > 0.001f && dbg->front_H > 0.005f)
                        ? (dbg->front_H / dbg->front_dhdt) : 0.0f;
        snprintf(line, sizeof(line), "前车 %s 框高%.3f 变率%.2f 框底%.2f TTC%.1fs 侵占%d 严格%d",
                 dbg->front_has ? "" : "(无)", dbg->front_H, dbg->front_dhdt,
                 dbg->front_bottom, ttc,
                 dbg->front_intrude ? 1 : 0, dbg->front_strict ? 1 : 0);
        c.text(px + 10, ly, line, 13.0f, fd ? Color(248, 113, 113, 255) : C_GRAY);
        ly += 17.0f;
        snprintf(line, sizeof(line), "侧车 左=%d 右=%d",
                 dbg->side_veh[0] ? 1 : 0, dbg->side_veh[1] ? 1 : 0);
        c.text(px + 10, ly, line, 13.0f,
               (dbg->side_veh[0] || dbg->side_veh[1]) ? Color(248, 113, 113, 255) : C_GRAY);
        ly += 17.0f;
        snprintf(line, sizeof(line), "行人 %s 框高%.2f 变率%.2f 框底%.2f",
                 dbg->ped_has ? "" : "(无)", dbg->ped_H, dbg->ped_dhdt, dbg->ped_bottom);
        c.text(px + 10, ly, line, 13.0f, pd ? Color(248, 113, 113, 255) : C_GRAY);
        ly += 17.0f;
        // 障碍物 (锥桶/水马): 框底/框高/变率 + 等级 + SL 模型检出情况
        snprintf(line, sizeof(line), "障碍物 %s 框底%.2f 框高%.3f 变率%.2f 等级=%s SL检出%d conf%d%%",
                 dbg->obs_has ? "" : "(无)", dbg->obs_bottom, dbg->obs_H, dbg->obs_dhdt,
                 dbg->obs_level == 2 ? "报警" : dbg->obs_level == 1 ? "点刹" : "远",
                 dbg->sl_obs_n, dbg->sl_obs_conf);
        c.text(px + 10, ly, line, 13.0f, dbg->obs_level >= 1 ? Color(248, 113, 113, 255) : C_GRAY);
        ly += 17.0f;
        // 车道线/状态
        snprintf(line, sizeof(line), "车道 左:%s 右:%s ego=%d 带:%s st=%s",
                 lane_type_name(cfg, dbg->lane_type[0]), lane_type_name(cfg, dbg->lane_type[1]),
                 dbg->ego_lane, dbg->band_src == 0 ? "车道" : "中央",
                 cfg.chinese ? state_name(dbg->state) : state_name_en(dbg->state));
        c.text(px + 10, ly, line, 13.0f, C_GRAY);
        ly += 17.0f;
        snprintf(line, sizeof(line), "DRV mode=%s", cfg.chinese ? "运行" : "RUN");
        c.text(px + 10, ly, line, 13.0f, C_GRAY_DIM);
        ly += 17.0f;

        // ---- 性能 / 传输出 (FPGA链路 + ARM算力) ----
        snprintf(line, sizeof(line), "性能 显示FPS %.1f  采集FPS %.1f",
                 dbg->fps_disp + FPS_DISPLAY_OFFSET, dbg->fps_cap + FPS_DISPLAY_OFFSET);
        c.text(px + 10, ly, line, 13.0f, C_WHITE, true);
        ly += 17.0f;
        snprintf(line, sizeof(line), "链路 %.1f MB/s  传输 %.1f ms  丢帧 %llu",
                 dbg->mbps, dbg->xfer_ms, dbg->dropped);
        c.text(px + 10, ly, line, 13.0f, C_GRAY);
        ly += 17.0f;
        snprintf(line, sizeof(line), "分阶段 读%.1f 转%.1f 检%.1f 渲%.1f ms",
                 dbg->rd_ms, dbg->cvt_ms, dbg->det_ms, dbg->ren_ms);
        c.text(px + 10, ly, line, 13.0f, C_GRAY);
        ly += 17.0f;
        snprintf(line, sizeof(line), "限速牌 %s 锁存 %d 候选 %d(%.2f h=%d) SL %.0f ms",
                 dbg->sl_ready ? "已加载" : "未加载", dbg->speed_limit,
                 dbg->sl_cand, dbg->sl_cconf / 100.0f, dbg->sl_ch, dbg->sl_ms);
        c.text(px + 10, ly, line, 13.0f, dbg->speed_limit > 0 ? C_WHITE : C_GRAY_DIM);
    }
}

//==============================================================================
// (第二部分: 虚拟座舱 render_cockpit 见文件后续)
//==============================================================================
//==============================================================================
// 第二部分: 虚拟座舱
//==============================================================================
// 俯视小地图几何 (透视梯形)
static const float MAP_TY = 22, MAP_BY = 196;
static const float MAP_TX_L = 200, MAP_BX_L = 48;    // 左边缘
static const float MAP_TX_R = 240, MAP_BX_R = 392;   // 右边缘
static const float MAP_TX_IL = 214, MAP_BX_IL = 163; // 左内线 (1|2 车道)
static const float MAP_TX_IR = 226, MAP_BX_IR = 277; // 右内线 (2|3 车道)

static float map_x_at(float y, float xt, float xb)
{
    return xb + (xt - xb) * (MAP_BY - y) / (MAP_BY - MAP_TY);
}

float lane_center_x(float y, int lane)
{
    float el = map_x_at(y, MAP_TX_L, MAP_BX_L);
    float il = map_x_at(y, MAP_TX_IL, MAP_BX_IL);
    float ir = map_x_at(y, MAP_TX_IR, MAP_BX_IR);
    float er = map_x_at(y, MAP_TX_R, MAP_BX_R);
    if (lane <= 1) return (el + il) * 0.5f;
    if (lane >= 3) return (ir + er) * 0.5f;
    return (il + ir) * 0.5f;
}

// 沿地图斜线画虚线 (透视: 分段采样)
static void map_dashed(Canvas& c, float xt, float xb, const Color& col, float t,
                       float xs, float ys)
{
    const int N = 22;
    float prevx = 0, prevy = 0;
    for (int i = 0; i <= N; i++)
    {
        float y = MAP_TY + (MAP_BY - MAP_TY) * i / (float)N;
        float x = map_x_at(y, xt, xb);
        if (i > 0 && (i % 2 == 1))
            c.line(prevx, prevy, x * xs, y * ys, col, t);
        prevx = x * xs; prevy = y * ys;
    }
}

// 折线在 y 处的 x 插值 (点按 y 升序), 不可用返回 -1
static float lane_x_at(const std::vector<Pt2>& pts, float y)
{
    if (pts.size() < 2) return -1.0f;
    if (y <= pts.front().y) return pts.front().x;
    if (y >= pts.back().y) return pts.back().x;
    for (size_t i = 1; i < pts.size(); i++)
    {
        if (y <= pts[i].y)
        {
            float dy = pts[i].y - pts[i - 1].y;
            if (dy <= 0.5f) return pts[i].x;
            float t = (y - pts[i - 1].y) / dy;
            return pts[i - 1].x + (pts[i].x - pts[i - 1].x) * t;
        }
    }
    return pts.back().x;
}

// 车道区段判定: 0=左外围 1=左车道 2=自车道 3=右车道 4=右外围; out_t=车道内横向比例
//   (与 adas_state::lane_zone_of 共用同一判定, 保证显示与逻辑一致)
static int map_zone_of(const std::vector<std::vector<Pt2>>& lanes,
                       float cx, float cy, float* out_t = nullptr)
{
    float vx[4];
    for (int i = 0; i < 4; i++)
        vx[i] = (i < (int)lanes.size()) ? lane_x_at(lanes[i], cy) : -1.0f;
    return lane_zone_of(vx, cx, 1280.0f, out_t);
}

// 自车动画 x (变道时向目标车道中心平滑移动; 路线与自车绘制共用同一值)
static float ego_anim_x(int lane, float tsec)
{
    static float s_x = -1.0f, s_t = -1.0f;
    const float tx = lane_center_x(150.0f, lane);
    float dt = (s_t >= 0.0f && tsec > s_t) ? (tsec - s_t) : (1.0f / 30.0f);
    if (dt > 0.1f) dt = 0.1f;
    s_t = tsec;
    if (s_x < 0.0f) s_x = tx;
    else s_x += (tx - s_x) * (1.0f - expf(-dt / 0.18f));
    return s_x;
}

// 目标横向位置映射 (与目标图标 loop 同款: 按区段/横向比例)
static float map_target_x(float my, int zone, float t, float sz)
{
    if (t < 0.0f) t = 0.0f; if (t > 1.0f) t = 1.0f;
    const float el = map_x_at(my, MAP_TX_L, MAP_BX_L);
    const float il = map_x_at(my, MAP_TX_IL, MAP_BX_IL);
    const float ir = map_x_at(my, MAP_TX_IR, MAP_BX_IR);
    const float er = map_x_at(my, MAP_TX_R, MAP_BX_R);
    if (zone == 0) return el - 22.0f * sz;
    if (zone == 1) return el + (il - el) * t;
    if (zone == 2) return il + (ir - il) * t;
    if (zone == 3) return ir + (er - ir) * t;
    return er + 22.0f * sz;
}

//==============================================================================
// 规划路线 (M2 座舱小地图): 直行 / 钻空绕行 / 变道(打灯) + 停止点截断
//   直行/绕行: 沿自车道中心; 前方车道内障碍 -> 逐行绕行需求 (借道需"该侧非实线且无障碍/车")
//   停 止 点: 红灯/黄灯(路口)、斑马线、绕不过的障碍、AL_OBS 报警(已决定刹停) -> 前面截断+红短杠
//   变道: 转向灯亮且未被拒 -> 从自车位置 S 形过渡到目标车道中心 + 白色大箭头
//   颜色: 青=正常 / 橙=绕行中 / 红=前方停止
//==============================================================================
static void draw_planned_route(Canvas& c, const Output& o,
                               const std::vector<DetBox>& dets,
                               const std::vector<std::vector<Pt2>>& lanes,
                               int lane_type[2], bool side_l, bool side_r,
                               float tsec, float sX, float sY)
{
    const float Y_START = 124.0f, Y_END = 30.0f;
    const int   N = 18;
    const float CAR_HALF = 11.0f, CLEAR = 4.0f;
    const float ego_x = ego_anim_x(o.ego_lane, tsec);

    // ---- 邻道可借? (非实线 且 无侧车; 邻道内有障碍在下面循环里否决) ----
    bool l_ok = (lane_type[0] != LT_SOLID) && !side_l;
    bool r_ok = (lane_type[1] != LT_SOLID) && !side_r;

    // ---- 收集自车道前方障碍 (地图位置/半宽) ----
    struct Obs { float x, my, hw; int side; float tx; };
    std::vector<Obs> obs;
    for (const auto& d : dets)
    {
        if (d.cat != 0 && d.cat != 1 && d.cat != 2 && d.cat != 6) continue;
        const float cx = d.x + d.w * 0.5f;
        const float cy = d.y + d.h * 0.5f;
        float depth = (d.y + d.h) / 720.0f;
        if (depth < 0.0f) depth = 0.0f; if (depth > 1.0f) depth = 1.0f;
        float my = MAP_TY + 6.0f + 90.0f * powf(depth, 2.4f);
        if (my > 118.0f) my = 118.0f;
        float t = 0.5f;
        const int zone = map_zone_of(lanes, cx, cy, &t);
        if (zone == 1) { l_ok = false; continue; }        // 左邻道有障碍 -> 不可借左
        if (zone == 3) { r_ok = false; continue; }        // 右邻道有障碍 -> 不可借右
        if (zone != 2) continue;                          // 只处理自车道内
        if (my > Y_START - 2.0f) continue;                // 已到车头, 不算前方
        float hh = d.h / 720.0f;
        if (hh < 0.03f) hh = 0.03f; if (hh > 0.5f) hh = 0.5f;
        float sz = 0.55f + hh * 2.2f;
        if (sz > 2.0f) sz = 2.0f;
        // 半宽 = 真实物理宽度折算 (用车道的 3.5m 作标尺) 与 图标尺寸取大
        const float wphys = (d.cat == 0) ? 1.8f
                          : (d.cat == 1) ? 0.8f
                          : (d.cat == 2) ? 0.6f
                          : (d.cat == 6 && d.coco == 12) ? 1.7f : 0.5f;   // 车/自行车/行人/水马/锥桶
        const float il_y = map_x_at(my, MAP_TX_IL, MAP_BX_IL);
        const float ir_y = map_x_at(my, MAP_TX_IR, MAP_BX_IR);
        const float pxm = (ir_y - il_y) / 3.5f;            // px / 米
        const float icon_half = (d.cat == 2) ? 4.5f * sz : (d.cat == 1) ? 3.0f * sz : 6.0f * sz;
        Obs ob;
        ob.x = map_target_x(my, zone, t, sz);
        ob.my = my;
        ob.hw = std::max(0.5f * wphys * pxm, icon_half) + 2.0f;
        ob.side = 0; ob.tx = 0.0f;
        obs.push_back(ob);
    }

    // ---- 逐障碍选侧; 绕不过的记停止点 (黄) ----
    float y_stop = -1.0f;
    int   stop_kind = 0;                                  // 1=梗阻(黄) 2=硬停(红)
    for (auto& ob : obs)
    {
        const float cl_in = map_x_at(ob.my, MAP_TX_IL, MAP_BX_IL);   // 自车道内线
        const float cr_in = map_x_at(ob.my, MAP_TX_IR, MAP_BX_IR);
        const float cl = l_ok ? map_x_at(ob.my, MAP_TX_L, MAP_BX_L) : cl_in;
        const float cr = r_ok ? map_x_at(ob.my, MAP_TX_R, MAP_BX_R) : cr_in;
        const float car_half = 0.9f * ((cr_in - cl_in) / 3.5f) + 2.5f;   // 自车 1.8m 宽
        ob.side = route_avoid_side(ob.x, ob.hw, cl, cr, car_half, CLEAR, l_ok, r_ok, &ob.tx);
        if (ob.side == 0 && ob.my + 8.0f > y_stop) { y_stop = ob.my + 8.0f; stop_kind = 1; }
    }

    // ---- 其他停止点: 红/黄灯(路口) / 斑马线 / AL_OBS(已决定刹停) -> 红 ----
    if ((o.tl_color == TL_RED || o.tl_color == TL_YELLOW) && 36.0f > y_stop)
    { y_stop = 36.0f; stop_kind = 2; }
    if (o.zebra && o.zebra_dist > 0.3f)
    {
        const float dz = o.zebra_dist > 0.8f ? o.zebra_dist : 0.8f;
        float norm = 1.0f - dz / 25.0f;
        if (norm < 0.0f) norm = 0.0f; if (norm > 1.0f) norm = 1.0f;
        float yz2 = MAP_TY + 6.0f + 90.0f * powf(norm, 1.35f) + 16.0f;
        if (yz2 > 120.0f) yz2 = 120.0f;
        if (yz2 > y_stop) { y_stop = yz2; stop_kind = 2; }
    }
    if (o.alarm == AL_OBS)
        for (const auto& ob : obs)
            if (ob.my + 6.0f > y_stop) { y_stop = ob.my + 6.0f; stop_kind = 2; }

    // ---- 变道模式: 转向灯亮 且 未被拒 (S_BLOCKED/S_SIDE_WARN 不画变道) ----
    const bool lane_ch = (o.turn_cmd != 0 && o.state != S_BLOCKED && o.state != S_SIDE_WARN);

    const float y_end = (y_stop > 0.0f) ? y_stop : Y_END;

    // ---- 逐行生成路径 ----
    std::vector<Pt2> pts;
    for (int i = 0; i <= N; i++)
    {
        const float t = (float)i / N;
        const float y = Y_START + (y_end - Y_START) * t;
        float base = lane_center_x(y, o.ego_lane);
        // 起点从自车实际 x 平滑并入车道中心 (变道时过渡更长 = 变道轨迹)
        const float kb = lane_ch ? 0.45f : 0.20f;
        if (t < kb) base = ego_x + (base - ego_x) * (0.5f - 0.5f * cosf(3.14159f * t / kb));
        // 绕行需求 (覆盖该行的最大需求)
        float off = 0.0f;
        for (const auto& ob : obs)
        {
            if (ob.side == 0) continue;
            const float demand = route_offset_demand(y, ob.my, ob.tx - lane_center_x(ob.my, o.ego_lane), 26.0f);
            if (fabsf(demand) > fabsf(off)) off = demand;
        }
        float x = base + off;
        // 走廊夹取 (不越可行驶区; 余量随车道宽收缩, 防远端把线挤出去)
        const float cl = l_ok ? map_x_at(y, MAP_TX_L, MAP_BX_L) : map_x_at(y, MAP_TX_IL, MAP_BX_IL);
        const float cr = r_ok ? map_x_at(y, MAP_TX_R, MAP_BX_R) : map_x_at(y, MAP_TX_IR, MAP_BX_IR);
        const float m = std::min(CAR_HALF, (cr - cl) * 0.22f);
        if (x < cl + m) x = cl + m;
        if (x > cr - m) x = cr - m;
        pts.push_back(Pt2(x * sX, y * sY));
    }

    // ---- 颜色: 红=硬停(红灯/斑马线/报警) / 黄=绕不过的梗阻 / 橙=绕行中 / 青=正常 ----
    Color col(34, 211, 238, 235);
    bool weaving = false;
    for (const auto& ob : obs) if (ob.side != 0) weaving = true;
    if (weaving)          col = Color(251, 146, 60, 240);   // 橙: 绕行中
    if (stop_kind == 1)   col = Color(250, 204, 21, 240);   // 黄: 前方梗阻, 绕不过去
    if (stop_kind == 2)   col = Color(239, 68, 68, 245);    // 红: 硬停 (红灯/斑马线/报警)

    // ---- 画线 ----
    for (size_t i = 1; i < pts.size(); i++)
        c.line(pts[i - 1].x, pts[i - 1].y, pts[i].x, pts[i].y, col, 2.6f);

    // ---- chevron 小箭头 (稀疏: 每 ~32px 屏幕弧长一个) ----
    float acc = 0.0f, next = 10.0f;
    for (size_t i = 1; i < pts.size(); i++)
    {
        const float dx = pts[i].x - pts[i - 1].x, dy = pts[i].y - pts[i - 1].y;
        const float len = sqrtf(dx * dx + dy * dy);
        if (len < 0.5f) continue;
        const float ux = dx / len, uy = dy / len, nx = -uy, ny = ux;
        while (acc + len >= next)
        {
            const float s = (next - acc) / len;
            const float bx = pts[i - 1].x + dx * s, by = pts[i - 1].y + dy * s;
            const float sz = 3.4f, sw = 3.0f;
            c.line(bx - ux * sz + nx * sw, by - uy * sz + ny * sw, bx + ux * sz, by + uy * sz, col, 2.0f);
            c.line(bx + ux * sz, by + uy * sz, bx - ux * sz - nx * sw, by - uy * sz - ny * sw, col, 2.0f);
            next += 32.0f;
        }
        acc += len;
    }

    // ---- 停止短杠 (颜色随线: 红=硬停 / 黄=梗阻) ----
    if (y_stop > 0.0f && !pts.empty())
    {
        const float yb = pts.back().y;
        const float xl = map_x_at(y_stop, MAP_TX_IL, MAP_BX_IL) * sX;
        const float xr = map_x_at(y_stop, MAP_TX_IR, MAP_BX_IR) * sX;
        c.line(xl + 3.0f, yb, xr - 3.0f, yb, Color(col.r, col.g, col.b, 250), 4.0f);
    }

    // ---- 变道大箭头 (白, 在轨迹中段指向目标车道) ----
    if (lane_ch && pts.size() > 6)
    {
        const size_t i = (size_t)(0.5f * (pts.size() - 1));
        const float dx = pts[i + 1].x - pts[i - 1].x, dy = pts[i + 1].y - pts[i - 1].y;
        const float len = sqrtf(dx * dx + dy * dy);
        if (len > 0.5f)
        {
            const float ux = dx / len, uy = dy / len, nx = -uy, ny = ux;
            const float bx = pts[i].x, by = pts[i].y;
            std::vector<Pt2> tri;
            tri.push_back(Pt2(bx + ux * 11.0f, by + uy * 11.0f));
            tri.push_back(Pt2(bx - ux * 3.0f + nx * 7.0f, by - uy * 3.0f + ny * 7.0f));
            tri.push_back(Pt2(bx - ux * 3.0f - nx * 7.0f, by - uy * 3.0f - ny * 7.0f));
            c.fillPoly(tri, Color(245, 248, 252, 255));
        }
    }
}

void render_cockpit(Canvas& c, const Output& o,
                    const std::vector<DetBox>& dets,
                    const std::vector<std::vector<Pt2>>& lanes,
                    int lane_type[2], float fps, int fc,
                    const char* source, const HudCfg& cfg, float tsec,
                    const std::vector<TlBox>& tl_boxes, int tl_pick,
                    bool side_l, bool side_r)
{
    const int W = c.width();
    const int H = c.height();
    const float sX = W / 1280.0f;   // 相对缩放, 适配其他宽度
    const float sY = H / 200.0f;

    // ---- 背景 ----
    c.fillRect(0, 0, (float)W, (float)H, C_BG_PANEL);
    c.fillRect(0, 0, (float)W, 2.0f * sY, Color(34, 211, 238, 70));

    // 分区竖线
    c.line(432 * sX, 10 * sY, 432 * sX, 190 * sY, Color(45, 55, 72, 255), 1);
    c.line(768 * sX, 10 * sY, 768 * sX, 190 * sY, Color(45, 55, 72, 255), 1);
    c.line(1016 * sX, 10 * sY, 1016 * sX, 190 * sY, Color(45, 55, 72, 255), 1);

    // ================= 车道俯视小地图 =================
    c.text(28 * sX, 8 * sY, L(cfg, "车道俯视", "LANE VIEW"), 13.0f, C_GRAY_DIM);

    // ★ 自车居中 (用户定, 与 M3 chase 一致): 变道时自车恒在视野中央, 整个小地图场景横移
    //   pan = 道路中线x(自车纵向位置) - 自车原始动画x; 平移作用于路面/车道线/规划路线与箭头/
    //   障碍物/斑马线/灯位; 标题/车道徽标/限速牌等固定 UI 不随动
    const float ego_raw = ego_anim_x(o.ego_lane, tsec);
    const float y_ego = 150.0f;
    const float road_c = 0.5f * (map_x_at(y_ego, MAP_TX_L, MAP_BX_L) +
                                 map_x_at(y_ego, MAP_TX_R, MAP_BX_R));
    const float pan = road_c - ego_raw;
    c.push();
    c.translate(pan * sX, 0.0f);

    // 路面梯形
    {
        std::vector<Pt2> road;
        road.push_back({ MAP_BX_L * sX, MAP_BY * sY });
        road.push_back({ MAP_BX_R * sX, MAP_BY * sY });
        road.push_back({ MAP_TX_R * sX, MAP_TY * sY });
        road.push_back({ MAP_TX_L * sX, MAP_TY * sY });
        c.fillPoly(road, Color(43, 52, 69, 255));
    }
    // 四条纵线 (左外缘 / 1|2内线 / 2|3内线 / 右外缘):
    //   虚实/颜色按"自车所在车道"对应感知的左右线 (lane_type[0]=自车左线, [1]=自车右线):
    //   车道1: 左=左外缘 [0], 右=1|2 [1];  车道2: 左=1|2 [0], 右=2|3 [1];
    //   车道3: 左=2|3 [0], 右=右外缘 [1];  其余线无感知数据 -> 中性灰
    {
        struct MapLine { float xt, xb; int lt; bool edge; };
        MapLine ml[4] = {
            { MAP_TX_L,  MAP_BX_L,  LT_UNKNOWN, true  },
            { MAP_TX_IL, MAP_BX_IL, LT_UNKNOWN, false },
            { MAP_TX_IR, MAP_BX_IR, LT_UNKNOWN, false },
            { MAP_TX_R,  MAP_BX_R,  LT_UNKNOWN, true  },
        };
        if (o.ego_lane <= 1)      { ml[0].lt = lane_type[0]; ml[1].lt = lane_type[1]; }
        else if (o.ego_lane >= 3) { ml[2].lt = lane_type[0]; ml[3].lt = lane_type[1]; }
        else                      { ml[1].lt = lane_type[0]; ml[2].lt = lane_type[1]; }
        for (int i = 0; i < 4; ++i)
        {
            const MapLine& L4 = ml[i];
            if (L4.lt == LT_DASHED)      map_dashed(c, L4.xt, L4.xb, C_GREEN, 3, sX, sY);
            else if (L4.lt == LT_SOLID)  c.line(L4.xb * sX, MAP_BY * sY, L4.xt * sX, MAP_TY * sY, C_RED, 3);
            else if (L4.edge)            c.line(L4.xb * sX, MAP_BY * sY, L4.xt * sX, MAP_TY * sY, Color(139, 152, 169, 180), 3);
            else                         c.line(L4.xb * sX, MAP_BY * sY, L4.xt * sX, MAP_TY * sY, Color(107, 118, 134, 255), 2);
        }
    }

    // ---- 加速气流 (鸟瞰图左右两侧背景白色流线; 快起慢落, 不加速/减速逐渐消失) ----
    {
        static float s_flow = 0.0f, s_ft = -1.0f;
        const float fdt = (s_ft >= 0.0f && tsec > s_ft) ? (tsec - s_ft) : (1.0f / 30.0f);
        s_ft = tsec;
        const float fdc = (fdt > 0.1f) ? 0.1f : fdt;
        float kt = (o.accel > 1.5f) ? ((o.accel - 1.5f) / 10.0f) : 0.0f;
        if (kt > 1.0f) kt = 1.0f;
        s_flow += (kt - s_flow) * (1.0f - expf(-fdc / ((kt > s_flow) ? 0.15f : 0.55f)));
        // 气流方向斜率 (与道路边缘平行=0.874; 可环境变量 ADAS_M2_FLOW 调)
        static float s_slope = -999.0f;
        if (s_slope < -900.0f) {
            const char* ev = getenv("ADAS_M2_FLOW");
            s_slope = ev ? (float)atof(ev) : 0.874f;
        }
        if (s_flow > 0.02f) {
            const float yTop = MAP_TY + 6.0f, yBot = MAP_BY - 2.0f;
            for (int side = -1; side <= 1; side += 2) {
                for (int i = 0; i < 4; ++i) {                     // 每侧 4 条
                    const float ph = fmodf(tsec * (o.speed / 3.6f * 0.035f + 0.25f) + (float)i * 0.25f, 1.0f);
                    const float y = yTop + ph * (yBot - yTop);
                    const float ex = (side < 0) ? map_x_at(y, MAP_TX_L, MAP_BX_L)
                                                : map_x_at(y, MAP_TX_R, MAP_BX_R);
                    const float off = 16.0f + 40.0f * (float)((i * 29) % 4) / 3.0f;   // 向外散开 16~56
                    const float x = ex + side * off;
                    if (x + pan < 6.0f || x + pan > 426.0f) continue;   // 平移后仍限制在小地图栏内
                    const float len = 26.0f + 18.0f * (float)((i * 17) % 3);          // 26~62
                    const float dx = ((side < 0) ? -s_slope : s_slope) * len;
                    const float a0 = s_flow * (1.0f - ph * 0.55f);
                    // 柔光底
                    c.line(x * sX, y * sY, (x + dx) * sX, (y + len) * sY,
                           Color(185, 218, 255, (uint8_t)(40.0f * a0)), 5.0f);
                    // 尾淡头亮: 4 段渐隐 (尾细淡 -> 头粗亮)
                    const float xs[5] = { x, x + dx * 0.25f, x + dx * 0.5f, x + dx * 0.75f, x + dx };
                    const float ys[5] = { y, y + len * 0.25f, y + len * 0.5f, y + len * 0.75f, y + len };
                    for (int k = 0; k < 4; ++k) {
                        const float ak = a0 * (0.08f + 0.92f * (float)(k + 1) / 4.0f);
                        c.line(xs[k] * sX, ys[k] * sY, xs[k + 1] * sX, ys[k + 1] * sY,
                               Color(242, 248, 255, (uint8_t)(200.0f * ak)), 0.9f + k * 0.55f);
                    }
                }
            }
        }
    }

    // ---- 斑马线 (随行驶距离逼近, 通过后消失; 高亮醒目) ----
    {
        static float s_za = 0.0f, s_zt = -1.0f;
        const float zdt = (s_zt >= 0.0f && tsec > s_zt) ? (tsec - s_zt) : (1.0f / 30.0f);
        s_zt = tsec;
        const float zdc = (zdt > 0.1f) ? 0.1f : zdt;
        const bool  zon = o.zebra && o.zebra_dist > -1.0f;
        s_za += ((zon ? 1.0f : 0.0f) - s_za) * (1.0f - expf(-zdc / 0.25f));
        if (zon && s_za > 0.02f) {
            const float dz = o.zebra_dist > 0.8f ? o.zebra_dist : 0.8f;
            float norm = 1.0f - dz / 25.0f;                  // 0=远(25m) 1=近
            if (norm < 0.0f) norm = 0.0f; else if (norm > 1.0f) norm = 1.0f;
            const float yz  = MAP_TY + 6.0f + 90.0f * powf(norm, 1.35f);
            float yz2 = yz + 16.0f;
            if (yz2 > 120.0f) yz2 = 120.0f;
            float fade = s_za;
            if (o.zebra_dist < 2.0f) { float k2 = o.zebra_dist / 2.0f; if (k2 < 0.0f) k2 = 0.0f; fade *= k2; }
            const float xl  = map_x_at(yz,  MAP_TX_L, MAP_BX_L);
            const float xr  = map_x_at(yz,  MAP_TX_R, MAP_BX_R);
            const float xl2 = map_x_at(yz2, MAP_TX_L, MAP_BX_L);
            const float xr2 = map_x_at(yz2, MAP_TX_R, MAP_BX_R);
            const int NB = 7;
            for (int i = 0; i < NB; ++i) {
                const float t0 = (float)i / NB, t1 = (float)(i + 1) / NB;
                const float f0 = t0 + (t1 - t0) * 0.14f, f1 = t1 - (t1 - t0) * 0.14f;
                Color cc = Color(240, 245, 252, (uint8_t)(238.0f * fade));
                std::vector<Pt2> q;
                q.push_back(Pt2((xl  + f0 * (xr  - xl )) * sX, yz * sY));
                q.push_back(Pt2((xl  + f1 * (xr  - xl )) * sX, yz * sY));
                q.push_back(Pt2((xl2 + f1 * (xr2 - xl2)) * sX, yz2 * sY));
                q.push_back(Pt2((xl2 + f0 * (xr2 - xl2)) * sX, yz2 * sY));
                c.fillPoly(q, cc);
            }
        }
    }

    // ---- 规划路线 (直行/绕行/变道; 停止点截断) ----
    draw_planned_route(c, o, dets, lanes, lane_type, side_l, side_r, tsec, sX, sY);

    // 邻车/行人: 4 车道线 3 车道, 远近透视, 危险目标闪红
    {
        // 碰撞/行人报警时的危险目标类别 (最近的那个闪红)
        int danger_cat = -1;
        float danger_bottom = -1.0f;
        if (o.alarm == AL_FCW) danger_cat = 0;
        else if (o.alarm == AL_PED) danger_cat = 2;
        else if (o.alarm == AL_OBS) danger_cat = 6;
        if (danger_cat >= 0)
        {
            for (const auto& d : dets)
                if (d.cat == danger_cat && (d.y + d.h) > danger_bottom)
                    danger_bottom = d.y + d.h;
        }
        bool flash_on = sinf(2.0f * 3.14159f * 2.0f * tsec) > 0.0f;

        // 前车过近(一级): 俯视图对象亮红 (主屏不显示)
        bool near_mode = (o.state == S_FCW_BRAKE && o.alarm != AL_FCW);
        const DetBox* near_tgt = nullptr;
        if (near_mode)
        {
            float nb = -1.0f;
            for (const auto& d : dets)
            {
                if (d.cat != 0) continue;
                if (map_zone_of(lanes, d.x + d.w * 0.5f, d.y + d.h * 0.5f) != 2) continue;
                if ((d.y + d.h) > nb) { nb = d.y + d.h; near_tgt = &d; }
            }
        }

        for (const auto& d : dets)
        {
            if (d.cat != 0 && d.cat != 1 && d.cat != 2 && d.cat != 6) continue;
            float cx = d.x + d.w * 0.5f;
            float cy = d.y + d.h * 0.5f;
            float bottom = d.y + d.h;
            float depth = bottom / 720.0f;
            if (depth < 0) depth = 0; if (depth > 1) depth = 1;

            // 远近透视: 近(底 y 大) -> 地图底部, 远 -> 靠近地平线
            // 曲线较陡(^2.4), 远车明显推到远端; 近车最远到 118(自车前)
            float my = MAP_TY + 6.0f + 90.0f * powf(depth, 2.4f);
            if (my > 118.0f) my = 118.0f;
            // 图标大小 ∝ 框高 (近大远小)
            float hh = d.h / 720.0f;
            if (hh < 0.03f) hh = 0.03f; if (hh > 0.5f) hh = 0.5f;
            float sz = 0.55f + hh * 2.2f;
            if (sz > 2.0f) sz = 2.0f;

            // 车道判定: 在目标处插值 4 条线 x (0左外 1左内 2右内 3右外)
            float t = 0.5f;
            int zone = map_zone_of(lanes, cx, cy, &t);

            // 地图 x: 按区段线性映射; 外围画到边缘外半透明
            float el = map_x_at(my, MAP_TX_L, MAP_BX_L);
            float il = map_x_at(my, MAP_TX_IL, MAP_BX_IL);
            float ir = map_x_at(my, MAP_TX_IR, MAP_BX_IR);
            float er = map_x_at(my, MAP_TX_R, MAP_BX_R);
            float mx;
            if (zone == 0) mx = el - 22.0f * sz;
            else if (zone == 1) mx = el + (il - el) * (t < 0 ? 0 : (t > 1 ? 1 : t));
            else if (zone == 2) mx = il + (ir - il) * (t < 0 ? 0 : (t > 1 ? 1 : t));
            else if (zone == 3) mx = ir + (er - ir) * (t < 0 ? 0 : (t > 1 ? 1 : t));
            else mx = er + 22.0f * sz;

            bool peripheral = (zone == 0 || zone == 4);
            bool is_danger = (danger_cat >= 0 && d.cat == danger_cat &&
                              (d.y + d.h) == danger_bottom);
            bool is_near = (near_tgt == &d);   // 前车过近(一级): 常亮红
            // 侧方来车 (变道拒绝): 对应侧邻道/外围的车, 且够近 -> 常亮红
            bool is_side = bottom > 0.5f * 720.0f &&
                           ((side_l && (zone == 0 || zone == 1)) ||
                            (side_r && (zone == 3 || zone == 4)));

            if (d.cat == 6 && (d.coco == 11 || d.coco == 12))   // 锥桶/水马: 专用图标
            {
                Color col = (d.coco == 11) ? Color(236, 122, 42, 255) : Color(206, 66, 58, 255);
                if (is_danger)                                   // 报警级: 闪红
                    col = flash_on ? Color(239, 68, 68, 255) : Color(153, 27, 27, 255);
                else if (d.danger)                               // 点刹级: 常亮红
                    col = Color(239, 68, 68, 255);
                else if (peripheral) col.a = 140;
                if (d.coco == 11)            // 锥桶: 底座 + 梯形锥身 + 双反光带
                {
                    const float bw = 8.6f * sz, bh = 12.0f * sz;
                    c.fillRRect((mx - bw * 0.62f) * sX, (my + 0.4f * sz) * sY,
                                bw * 1.24f * sX, 2.6f * sz * sY, 1.5f, Color(52, 58, 70, col.a));
                    std::vector<Pt2> tri;
                    tri.push_back(Pt2((mx - bw * 0.52f) * sX, (my + 0.8f * sz) * sY));
                    tri.push_back(Pt2((mx + bw * 0.52f) * sX, (my + 0.8f * sz) * sY));
                    tri.push_back(Pt2((mx + bw * 0.10f) * sX, (my - bh * 0.86f) * sY));
                    tri.push_back(Pt2((mx - bw * 0.10f) * sX, (my - bh * 0.86f) * sY));
                    c.fillPoly(tri, col);
                    for (int b = 0; b < 2; ++b) {
                        const float t0 = 0.30f + b * 0.26f, t1 = t0 + 0.14f;
                        const float w0 = bw * (1.0f - t0) * 0.52f, w1 = bw * (1.0f - t1) * 0.52f;
                        std::vector<Pt2> bd;
                        bd.push_back(Pt2((mx - w0) * sX, (my + 0.8f * sz - bh * t0) * sY));
                        bd.push_back(Pt2((mx + w0) * sX, (my + 0.8f * sz - bh * t0) * sY));
                        bd.push_back(Pt2((mx + w1) * sX, (my + 0.8f * sz - bh * t1) * sY));
                        bd.push_back(Pt2((mx - w1) * sX, (my + 0.8f * sz - bh * t1) * sY));
                        c.fillPoly(bd, Color(242, 246, 250, col.a));
                    }
                    c.fillRRect((mx - bw * 0.10f) * sX, (my - bh * 0.88f) * sY,
                                bw * 0.20f * sX, 1.6f * sz * sY, 0.8f, Color(242, 246, 250, col.a));
                }
                else                         // 水马: 顶部高光 + 白纹 + 脚座
                {
                    const float bw = 17.0f * sz, bh = 9.0f * sz;
                    c.fillRRect((mx - bw * 0.5f) * sX, (my - bh) * sY, bw * sX, bh * sY, 2.0f, col);
                    c.fillRRect((mx - bw * 0.5f) * sX, (my - bh) * sY, bw * sX, 2.2f * sz * sY, 1.2f,
                                Color(245, 248, 252, col.a));
                    c.fillRRect((mx - bw * 0.34f) * sX, (my - bh * 0.86f) * sY,
                                bw * 0.16f * sX, bh * 0.62f * sY, 1.0f, Color(242, 246, 250, col.a));
                    c.fillRRect((mx + bw * 0.18f) * sX, (my - bh * 0.86f) * sY,
                                bw * 0.16f * sX, bh * 0.62f * sY, 1.0f, Color(242, 246, 250, col.a));
                    c.fillRRect((mx - bw * 0.60f) * sX, (my - 1.6f * sz) * sY,
                                bw * 0.22f * sX, 1.8f * sz * sY, 0.8f, Color(52, 58, 70, col.a));
                    c.fillRRect((mx + bw * 0.38f) * sX, (my - 1.6f * sz) * sY,
                                bw * 0.22f * sX, 1.8f * sz * sY, 0.8f, Color(52, 58, 70, col.a));
                }
            }
            else if (d.cat == 0 || d.cat == 1 || d.cat == 6)   // 机动车/非机动车/其它障碍
            {
                if (is_danger)
                {
                    Color dc = flash_on ? Color(239, 68, 68, 255) : Color(153, 27, 27, 255);
                    c.fillRRect((mx - 6 * sz) * sX, (my - 11 * sz) * sY,
                                12 * sz * sX, 22 * sz * sY, 3, dc);
                }
                else if (is_near)
                {
                    c.fillRRect((mx - 6 * sz) * sX, (my - 11 * sz) * sY,
                                12 * sz * sX, 22 * sz * sY, 3, Color(239, 68, 68, 255));
                }
                else if (is_side)
                {
                    c.fillRRect((mx - 6 * sz) * sX, (my - 11 * sz) * sY,
                                12 * sz * sX, 22 * sz * sY, 3, Color(239, 68, 68, 255));
                }
                else
                {
                    uint8_t aa = peripheral ? 130 : 230;
                    c.fillRRect((mx - 6 * sz) * sX, (my - 11 * sz) * sY,
                                12 * sz * sX, 22 * sz * sY, 3, Color(249, 115, 22, aa));
                }
            }
            else if (d.cat == 2)                           // 行人
            {
                if (is_danger)
                {
                    Color dc = flash_on ? Color(239, 68, 68, 255) : Color(153, 27, 27, 255);
                    c.fillCircle(mx * sX, my * sY, 5.0f * sz, dc);
                }
                else
                {
                    uint8_t aa = peripheral ? 120 : 255;
                    c.fillCircle(mx * sX, my * sY, 5.0f * sz, Color(52, 211, 153, aa));
                }
            }
        }
    }

    // 自车 (变道平滑动画: 向目标车道中心插值移动; 与路线共用 ego_anim_x)
    {
        float ex = ego_anim_x(o.ego_lane, tsec) * sX;
        float ey = 150.0f * sY;
        c.fillCircle(ex, 162.0f * sY, 30.0f * sX, Color(255, 255, 255, 40));   // 光晕
        c.fillRRect(ex - 15 * sX, (ey - 26), 30 * sX, 52 * sY, 8, Color(232, 237, 244, 255));
        c.fillRRect(ex - 11 * sX, ey - 18 * sY, 22 * sX, 14 * sY, 4, Color(15, 23, 42, 255));
        c.fillRRect(ex - 11 * sX, ey + 4 * sY, 22 * sX, 14 * sY, 4, Color(15, 23, 42, 255));
    }

    c.pop();
    // 自车居中平移后 路面/规划线 可能越过 432 分隔线 -> 面板底色回填, 补回顶部光条与分隔线
    //   (432~500 之间没有其他内容, "虚拟灯组" 从 448 起且稍后才绘制)
    c.fillRect(432 * sX, 2.0f * sY, (500.0f - 432.0f) * sX, (float)H - 2.0f * sY, C_BG_PANEL);
    c.fillRect(432 * sX, 0, (500.0f - 432.0f) * sX, 2.0f * sY, Color(34, 211, 238, 70));
    c.line(432 * sX, 10 * sY, 432 * sX, 190 * sY, Color(45, 55, 72, 255), 1);

    // 红绿灯进俯视: 逐框灯位 (统一改, 与 M3右列/3D 同规则):
    //   每个检出灯框各画一个灯柱, 按框横向位置排布; 相邻最小间距错开;
    //   检测中=闪烁外框 / 丢失后锁存 5s=暗框; 最多显示 3 个 (按框面积取前 3)
    //   ★ 用户定: 红绿灯柱保持"未改之前"的行为 —— 固定在原位, 不随自车居中横移
    {
        struct TLK { float cx; float mx; int st; };
        static std::vector<TLK> s_keep;
        static float s_keep_t = -1e9f;
        const float xL = lane_center_x(30.0f, 1), xR = lane_center_x(30.0f, 3);
        {
            std::vector<const DetBox*> cur;
            for (const auto& d : dets) if (d.cat == 4) cur.push_back(&d);
            if (!cur.empty())
            {
                std::sort(cur.begin(), cur.end(), [](const DetBox* a, const DetBox* b) {
                    return a->w * a->h > b->w * b->h; });
                if (cur.size() > 3) cur.resize(3);
                s_keep.clear();
                for (const DetBox* d : cur)
                {
                    const float cx = d->x + d->w * 0.5f;
                    s_keep.push_back(TLK{ cx, xL + (cx / 1280.0f) * (xR - xL), d->tl_state });
                }
                s_keep_t = tsec;
            }
        }
        const float age = tsec - s_keep_t;
        if (!s_keep.empty() && age < 5.0f)
        {
            const bool fresh = (age < 0.30f);
            const bool blink = fmodf(tsec, 0.5f) < 0.30f;
            std::vector<TLK> lamps = s_keep;
            std::sort(lamps.begin(), lamps.end(), [](const TLK& a, const TLK& b) { return a.mx < b.mx; });
            for (size_t k = 1; k < lamps.size(); ++k)
                if (lamps[k].mx - lamps[k - 1].mx < 20.0f)
                    lamps[k].mx = lamps[k - 1].mx + 20.0f;
            for (size_t k = 0; k < lamps.size(); ++k)
            {
                const float sx = lamps[k].mx * sX;
                const float sy = 18.0f * sY;
                c.fillRRect(sx - 7 * sX, sy, 14 * sX, 34 * sY, 4,
                            Color(20, 28, 40, fresh ? 230 : 150));
                const int litk = (lamps[k].st == 1) ? 0 : (lamps[k].st == 2) ? 2
                               : (lamps[k].st == 3) ? 1 : -1;
                for (int kk = 0; kk < 3; kk++)
                {
                    Color lit = (kk == 0) ? C_RED : (kk == 1) ? C_AMBER : C_GREEN;
                    c.fillCircle(sx, sy + 9 * sY + kk * 9 * sY, 3.5f,
                                 (kk == litk) ? lit : Color(60, 70, 90, 255));
                }
                if (fresh)
                {
                    if (blink)
                        c.strokeRect(sx - 10 * sX, sy - 3 * sY, 20 * sX, 40 * sY,
                                     Color(52, 211, 153, 235), 2.0f);
                }
                else
                    c.strokeRect(sx - 10 * sX, sy - 3 * sY, 20 * sX, 40 * sY,
                                 Color(120, 145, 170, 120), 1.5f);
                // 被选中观察灯高亮 (按坐标匹配; tl_pick 索引 tl_boxes)
                if (tl_pick >= 0 && tl_pick < (int)tl_boxes.size() &&
                    fabsf(tl_boxes[tl_pick].cx - lamps[k].cx) < 12.0f)
                    c.strokeRect(sx - 13 * sX, sy - 6 * sY, 26 * sX, 46 * sY,
                                 Color(250, 204, 21, 255), 2.0f);
            }
        }
    }

    // 车道号
    {
        char lb[32];
        snprintf(lb, sizeof(lb), L(cfg, "车道 %d/3", "LANE %d/3"), o.ego_lane);
        float tw = c.textWidth(lb, 13.0f) + 20.0f;
        c.fillRRect((220 - tw * 0.5f) * sX, 172.0f * sY, tw, 22.0f * sY, 11, Color(10, 14, 20, 180));
        c.text(220 * sX, 176.0f * sY, lb, 13.0f, C_WHITE, true, 1);
    }

    // ---- 限速牌 (车道俯视右上角空地; 超速爆闪) ----
    //   固定尺寸(同红绿灯槽做法); 避开: 顶部三灯位(x≈195~245,y18~52)、
    //   路面(该高度右缘 x≈275)、"车道俯视"标题(28,8)、车道号徽标(220,172)
    draw_speed_sign(c, 355.0f * sX, 62.0f * sY, 20.0f,
                    o.speed_limit, o.alarm == AL_OVERTAKE, tsec);
    // ---- 停车牌徽标 (限速牌正下方) ----
    if (o.stop_ui)
        draw_stop_sign(c, 355.0f * sX, 108.0f * sY, 20.0f);

    // ================= 虚拟灯组 (车尾视角) =================
    c.text(448 * sX, 8 * sY, L(cfg, "虚拟灯组", "LAMPS"), 13.0f, C_GRAY_DIM);

    // 车尾
    c.fillRRect(500 * sX, 56 * sY, 250 * sX, 104 * sY, 16, Color(32, 42, 56, 255));
    c.fillRRect(540 * sX, 74 * sY, 170 * sX, 32 * sY, 8, Color(14, 20, 32, 255));

    // 左转向灯
    {
        bool on = o.turn_sig[0];
        if (on) c.fillCircle(525 * sX, 96 * sY, 19, Color(255, 176, 32, 70));
        c.fillCircle(525 * sX, 96 * sY, 13, on ? Color(255, 176, 32, 255) : Color(58, 66, 80, 255));
        c.strokeCircle(525 * sX, 96 * sY, 13, Color(90, 100, 115, 255), 1);
    }
    // 右转向灯
    {
        bool on = o.turn_sig[1];
        if (on) c.fillCircle(725 * sX, 96 * sY, 19, Color(255, 176, 32, 70));
        c.fillCircle(725 * sX, 96 * sY, 13, on ? Color(255, 176, 32, 255) : Color(58, 66, 80, 255));
        c.strokeCircle(725 * sX, 96 * sY, 13, Color(90, 100, 115, 255), 1);
    }
    // 刹车灯
    {
        if (o.brake_light)
            c.fillRRect(544 * sX, 122 * sY, 162 * sX, 26 * sY, 10, Color(255, 59, 48, 70));
        c.fillRRect(550 * sX, 128 * sY, 150 * sX, 20 * sY, 9,
                    o.brake_light ? Color(255, 59, 48, 255) : Color(50, 57, 70, 255));
    }
    c.text(500 * sX, 172 * sY, L(cfg, "左转向灯   右转向灯   刹车灯", "L-SIG   R-SIG   BRAKE"), 12.0f, C_GRAY_DIM, false, 0);

    // ================= 行为指示 LED =================
    c.text(780 * sX, 8 * sY, L(cfg, "行为指示 LED", "BEHAVIOR LED"), 13.0f, C_GRAY_DIM);

    const float ledY = 75.0f;
    const float ledX[3] = { 810.0f, 884.0f, 958.0f };
    const char* ledName[3] = { "LED0 左转", "LED1 直行", "LED2 右转" };
    const char* ledNameEn[3] = { "LED0 LEFT", "LED1 STR", "LED2 RIGHT" };
    const int ledArrow[3] = { AR_LEFT, AR_STRAIGHT, AR_RIGHT };
    for (int i = 0; i < 3; i++)
    {
        bool on = (o.arrow == ledArrow[i]);
        float cx = ledX[i] * sX, cy = ledY * sY;
        if (on) c.fillCircle(cx, cy, 32, Color(34, 197, 94, 40));   // 光晕
        c.fillCircle(cx, cy, 24, on ? Color(34, 197, 94, 255) : Color(42, 50, 64, 255));
        c.strokeCircle(cx, cy, 24, Color(70, 80, 95, 255), 1);
        std::vector<Pt2> pts;
        arrow_pts(ledArrow[i], cx, cy, 11.0f, pts);
        c.fillPoly(pts, on ? C_WHITE : Color(107, 118, 134, 255));
        c.text(cx, 112 * sY, L(cfg, ledName[i], ledNameEn[i]), 12.0f,
               on ? C_GREEN : C_GRAY_DIM, true, 1);
    }
    // 报警灯
    {
        bool on = (o.alarm != AL_NONE);
        float cx = 1020.0f * sX, cy = ledY * sY;
        if (on) c.fillCircle(cx, cy, 32, Color(239, 68, 68, 60));
        c.fillCircle(cx, cy, 24, on ? Color(239, 68, 68, 255) : Color(42, 50, 64, 255));
        c.strokeCircle(cx, cy, 24, Color(70, 80, 95, 255), 1);
        c.text(cx, cy - 5.0f * sY, "!", 20.0f, on ? C_WHITE : Color(107, 118, 134, 255), true, 1);
        c.text(cx, 112 * sY, L(cfg, "报警", "ALARM"), 12.0f,
               on ? C_RED : C_GRAY_DIM, true, 1);
    }

    // ================= 右侧信息面板 =================
    {
        Color sc = ui_state_color(o);
        const char* sn = ui_state_name(o, cfg);
        c.text(1035 * sX, 46 * sY, sn, 22.0f, sc, true);

        if (o.alarm != AL_NONE)
        {
            const char* at = cfg.chinese ? alarm_text(o.alarm) : alarm_text_en(o.alarm);
            c.text(1035 * sX, 82 * sY, at, 20.0f, Color(248, 113, 113, 255), true);
        }
        else
        {
            c.text(1035 * sX, 82 * sY, L(cfg, "状态正常", "OK"), 18.0f, C_GRAY);
        }

        char i1[64], i2[64];
        snprintf(i1, sizeof(i1), "FPS %.1f   帧 %d   输入 %s", fps + FPS_DISPLAY_OFFSET, fc, source);
        snprintf(i2, sizeof(i2), L(cfg, "车道 %d/3   速度 %.0f km/h",
                                   "LANE %d/3   SPEED %.0f km/h"), o.ego_lane, o.speed);
        c.text(1035 * sX, 118 * sY, i1, 13.0f, C_GRAY);
        c.text(1035 * sX, 140 * sY, i2, 13.0f, C_GRAY);

        c.text(1035 * sX, 172 * sY,
               L(cfg, "按键: 1/2/3 换车道  ←→ 转向  ↑ 行驶  空格 停止  Q 退出",
                  "KEYS: 1/2/3 LANE  <-/-> TURN  UP GO  SPACE STOP  Q QUIT"),
               11.0f, C_GRAY_DIM);
    }
}

} // namespace adas

