//==============================================================================
// adas_state.cpp : 状�?�机 + �?��追踪实现 (�??�辑)
//==============================================================================
#include "adas_state.h"
#include <cmath>
#include <algorithm>

namespace adas {

//------------------------------------------------------------------------------
// 名称映射 (渲染层直接取�?
//------------------------------------------------------------------------------
const char* state_name(DrvState s)
{
    switch (s)
    {
        case S_INIT:       return "启动";
        case S_DRIVE:      return "正常行驶";
        case S_DECEL:      return "减速中";
        case S_RED_STOP:   return "红灯停车";
        case S_SIGNAL_RUN: return "闯红灯";
        case S_TURN_L:     return "左转";
        case S_TURN_R:     return "右转";
        case S_BLOCKED:    return "实线禁变";
        case S_SIDE_WARN:  return "侧方有车";
        case S_PED_BRAKE:  return "行人急刹";
        case S_FCW_BRAKE:  return "前车过近";
        case S_STOP:       return "停车等待";
        case S_STOP_SIGN:  return "STOP减速";
        case S_ZEBRA:      return "斑马线减速";
        case S_JUNC_L:     return "路口左转";
        case S_JUNC_R:     return "路口右转";
        case S_JUNC_S:     return "路口直行";
    }
    return "?";
}

const char* alarm_text(int alarm)
{
    switch (alarm)
    {
        case AL_RED_LIGHT_RUN: return "闯红灯!";
        case AL_SOLID_LINE:    return "实线禁变道!";
        case AL_PED:           return "行人危险!";
        case AL_FCW:           return "前车危险!";
        case AL_SIDE:          return "侧方来车!";
        case AL_OVERTAKE:      return "超速行驶!";
        case AL_OBS:           return "前方障碍物!";
        default:               return "";
    }
}

//------------------------------------------------------------------------------
// COCO/ADAS 类别 -> 3D 追车视图形体
//------------------------------------------------------------------------------
int sprite_kind_of(int coco, int cat, float w, float img_w)
{
    if (cat == 4) return -1;                              // 红绿灯: 顶部灯位另画
    if (cat == 5) return -1;                              // 停车牌: UI 徽标, 3D 场景不画
    if (coco == 3) return 5;                              // 摩托车
    if (coco == 1) return 2;                              // 自行车
    if (coco == 5 || coco == 7) return 1;                 // 公交/卡车 (按类别, 不看大小)
    if (coco == 2) return 0;                              // 轿车
    if (cat == 2) return 3;                               // 行人
    if (cat == 6) return (coco == 11) ? 6 : (coco == 12) ? 7 : 4;  // 锥桶/水马/其它障碍
    if (cat == 1) return 2;                               // 非机动车 (无 coco 信息时)
    if (cat == 0) return (w > 0.30f * img_w) ? 1 : 0;     // 机动车兜底 (模拟数据)
    return 0;
}

//------------------------------------------------------------------------------
// 危险高亮判定 (四处视图共用; 规则与 M2 座舱地图一致)
//------------------------------------------------------------------------------
DangerMark danger_mark_of(int alarm, int st, bool side_l, bool side_r, bool rear_close)
{
    DangerMark m;
    if (alarm == AL_FCW)      { m.cat = 0; m.level = 2; }              // 碰撞: 闪红最近车
    else if (alarm == AL_PED) { m.cat = 2; m.level = 2; }              // 行人: 闪红最近行人
    else if (st == S_FCW_BRAKE) { m.cat = 0; m.level = 1; m.inlane_only = true; }  // 点刹: 常亮
    m.side_l = side_l;                                                 // 侧方: 常亮 (无需打灯)
    m.side_r = side_r;
    m.rear = rear_close;                                               // 后方: 闪红
    return m;
}

//------------------------------------------------------------------------------
// 车道带解�?/ 侵占判定 (�?���? �?���?
//------------------------------------------------------------------------------
void resolve_lane_band(float fit_xl, float fit_xr, float img_w,
                       float& xl, float& xr, bool& lane_based)
{
    bool ok = (fit_xr > fit_xl) && (fit_xl > 0.1f * img_w) && (fit_xr < 0.9f * img_w) &&
              (fit_xr - fit_xl >= 150.0f) && (fit_xr - fit_xl <= 800.0f);
    if (ok) { xl = fit_xl; xr = fit_xr; lane_based = true; }
    else    { xl = img_w / 3.0f; xr = img_w * 2.0f / 3.0f; lane_based = false; }
}

void classify_band(float bx0, float bx1, float bw,
                   float nl, float nr, float nlw,
                   bool& intrude, bool& strict)
{
    float cxc = bx0 + bw * 0.5f;
    strict = (cxc >= nl - 0.1f * nlw && cxc <= nr + 0.1f * nlw);
    float penL = (bx0 < nl && bx1 > nl) ? (bx1 - nl) / bw : 0.0f;
    float penR = (bx0 < nr && bx1 > nr) ? (nr - bx0) / bw : 0.0f;
    intrude = strict || (penL >= 0.20f) || (penR >= 0.20f);
}

// 车道区�?判定 (�??图车道模�?: 4 条线在目标�?插�?�后判定
int lane_zone_of(const float vx[4], float cx, float img_w, float* out_t)
{
    int zone = 2;
    float t = 0.5f;
    if (vx[1] >= 0.0f && vx[2] >= 0.0f)
    {
        float laneW = vx[2] - vx[1];
        if (laneW > 1.0f)
        {
            if (cx < vx[1])
            {
                if (vx[0] >= 0.0f && cx > vx[0]) { zone = 1; t = (cx - vx[0]) / (vx[1] - vx[0]); }
                else if (vx[0] >= 0.0f) { zone = 0; t = (cx - vx[0]) / 100.0f; }
                else { zone = 1; t = (cx - (vx[1] - laneW)) / laneW; }
            }
            else if (cx > vx[2])
            {
                if (vx[3] >= 0.0f && cx < vx[3]) { zone = 3; t = (cx - vx[2]) / (vx[3] - vx[2]); }
                else if (vx[3] >= 0.0f) { zone = 4; t = (cx - vx[3]) / 100.0f; }
                else { zone = 3; t = (cx - vx[2]) / laneW; }
            }
            else { zone = 2; t = (cx - vx[1]) / laneW; }
        }
    }
    else
    {
        zone = (cx < img_w / 3.0f) ? 1 : ((cx > img_w * 2.0f / 3.0f) ? 3 : 2);
    }
    if (out_t) *out_t = t;
    return zone;
}

//------------------------------------------------------------------------------
// TargetTracker
//------------------------------------------------------------------------------
void TargetTracker::reset()
{
    trk_.clear();
    dhdt_ = 0.0f; H_ = 0.0f; bottom_ = 0.0f;
    has_ = false;
    retreat_ = false;
    age_ = 0.0f;
}

void TargetTracker::update(const std::vector<float>& rects, float dt)
{
    if (dt <= 0.0f) dt = 1.0f / 30.0f;
    age_ += dt;

    std::vector<char> taken(trk_.size(), 0);

    for (size_t r = 0; r + 3 < rects.size(); r += 4)
    {
        float x = rects[r], y = rects[r + 1], w = rects[r + 2], h = rects[r + 3];
        float cx = x + w * 0.5f, cy = y + h * 0.5f;

        // �?近邻匹配 (�?��距�? < 8% 画面�?
        int bi = -1;
        float bd = 0.08f;
        for (size_t i = 0; i < trk_.size(); i++)
        {
            if (taken[i]) continue;   // �?��已匹配过
            float dx = cx - (trk_[i].x + trk_[i].w * 0.5f);
            float dy = cy - (trk_[i].y + trk_[i].h * 0.5f);
            float d = sqrtf(dx * dx + dy * dy);
            if (d < bd) { bd = d; bi = (int)i; }
        }

        if (bi >= 0)
        {
            Trk& t = trk_[bi];
            taken[bi] = 1;
            // 陈旧�?同�?�?���? YOLO �?: 保留上�? rate 不清�? age_last 也不更新
            //   等�?真变化时 gap 才是真实间隔 -> dHdt 稳定, �?��/旧帧不吞危险
            bool changed = (fabsf(h - t.h) > 0.002f) ||
                           (fabsf(x - t.x) > 0.005f) || (fabsf(y - t.y) > 0.005f);
            t.x = x; t.y = y; t.w = w; t.h = h;
            t.miss = 0;
            if (changed)
            {
                t.hema_prev = t.hema;
                t.hema = 0.5f * t.hema + 0.5f * h;      // EMA 平滑 (0.5/0.5)
                float gap = (t.age_last >= 0.0f) ? (age_ - t.age_last) : dt;
                if (gap <= 0.0f) gap = dt;
                t.rate = (t.hema - t.hema_prev) / gap;  // 按真实间�? �?��不虚�?
                t.age_last = age_;
            }
        }
        else
        {
            Trk t;
            t.x = x; t.y = y; t.w = w; t.h = h;
            t.hema = h; t.hema_prev = h;
            t.rate = 0.0f;
            t.age_last = age_;
            taken.push_back(1);
            trk_.push_back(t);
        }
    }

    // �?��配轨迹丢失�?�?+ 移除丢失超过 15 帧的轨迹
    for (size_t i = 0; i < trk_.size(); i++)
        if (!taken[i]) trk_[i].miss++;
    trk_.erase(std::remove_if(trk_.begin(), trk_.end(),
               [](const Trk& t) { return t.miss > 15; }), trk_.end());

    // �?危险�?�� = 底部�?靠下 (�?接近车头)
    int best = -1;
    float bb = -1.0f;
    for (size_t i = 0; i < trk_.size(); i++)
    {
        if (trk_[i].miss > miss_out_tol) continue;   // 丢帧容忍内仍算在 (防单帧闪断; 0=旧行为)   // �??�虑�?��匹配到的�?��
        float bottom = trk_[i].y + trk_[i].h;
        if (bottom > bb) { bb = bottom; best = (int)i; }
    }

    if (best >= 0)
    {
        const Trk& t = trk_[best];
        has_ = true;
        x_ = t.x; y_ = t.y; w_ = t.w;
        H_ = t.h;
        bottom_ = t.y + t.h;
        dhdt_ = t.rate;
        retreat_ = dhdt_ < 0.0f;
    }
    else
    {
        has_ = false;
        dhdt_ = 0.0f;
        H_ = 0.0f;
        bottom_ = 0.0f;
        x_ = 0.0f; y_ = 0.0f; w_ = 0.0f;
        retreat_ = false;
    }
}

//------------------------------------------------------------------------------
// 红绿�?��车道选灯
//------------------------------------------------------------------------------
int select_tl_color(const std::vector<TlBox>& boxes, int ego_lane,
                    float self_cx, int* out_idx)
{
    if (out_idx) *out_idx = -1;

    // �?��留已判出颜色的灯 (HSV 失败视为该灯缺失, 交由掉帧保持兜底)
    // ★ W2/W3 (用户定): 位置优先 —— 判不出色(tl_state=0)的灯也参与选灯:
    //   先按位置定"该看哪只灯"(1最左/2中间/3最右); 该灯判不出 -> 借"隔壁相邻灯"的颜色 (W3, 距离仅限相邻);
    //   整排都没有判出的灯 -> 返回未知
    std::vector<int> idx;
    for (int i = 0; i < (int)boxes.size(); i++) idx.push_back(i);
    if (idx.empty()) return TL_UNKNOWN;

    // 同一水平带聚�? �?cy 排序�? 相邻 cy �?<= 40px 归为�?�?
    std::sort(idx.begin(), idx.end(), [&](int a, int b) { return boxes[a].cy < boxes[b].cy; });
    std::vector<std::vector<int>> bands;
    for (int i : idx)
    {
        if (bands.empty() || boxes[i].cy - boxes[bands.back().back()].cy > 40.0f)
            bands.push_back({ i });
        else
            bands.back().push_back(i);
    }
    // 取灯数最多的排, 并列取 cy 更小 (更靠上, 主灯组) —— 按 before 备份规则
    int bi = 0;
    for (int b = 1; b < (int)bands.size(); b++)
    {
        if (bands[b].size() > bands[bi].size() ||
            (bands[b].size() == bands[bi].size() &&
             boxes[bands[b][0]].cy < boxes[bands[bi][0]].cy))
            bi = b;
    }
    const std::vector<int>& band = bands[bi];

    // 带内�?cx 排序
    std::vector<int> ord = band;
    std::sort(ord.begin(), ord.end(), [&](int a, int b) { return boxes[a].cx < boxes[b].cx; });
    int k = (int)ord.size();

    // 选灯: lane1=�?�?lane3=�?�?lane2=距自车最�?(无自�?则取�?��)
    int pick = -1;
    if (ego_lane <= 1) pick = ord[0];
    else if (ego_lane >= 3) pick = ord[k - 1];
    else
    {
        if (self_cx >= 0.0f)
        {
            float bd = 1e30f;
            for (int i : ord)
            {
                float d = fabsf(boxes[i].cx - self_cx);
                if (d < bd) { bd = d; pick = i; }
            }
        }
        else pick = ord[(k - 1) / 2];
    }

    if (out_idx) *out_idx = pick;
    int st = boxes[pick].tl_state;
    if (st == 1) return TL_RED;
    if (st == 2) return TL_GREEN;
    if (st == 3) return TL_YELLOW;
    // ★ W3 (用户定): 选中的灯判不出 -> 借"同排灯带里隔壁那盏"的颜色 (距离仅限相邻)
    //   同一向的邻灯颜色一致; 整排都没判出 -> 仍回未知
    {
        int pi = -1;
        for (int j = 0; j < k; ++j) if (ord[j] == pick) { pi = j; break; }
        int nb = -1;
        if (pi >= 0)
        {
            const int cand[2] = { (pi > 0) ? ord[pi - 1] : -1, (pi + 1 < k) ? ord[pi + 1] : -1 };
            float bd = 1e30f;
            for (int c = 0; c < 2; ++c)
            {
                int i = cand[c];
                if (i < 0 || boxes[i].tl_state == 0) continue;
                const float d = fabsf(boxes[i].cx - boxes[pick].cx);
                if (d < bd) { bd = d; nb = i; }
            }
        }
        if (nb >= 0)
        {
            int s2 = boxes[nb].tl_state;
            if (s2 == 1) return TL_RED;
            if (s2 == 2) return TL_GREEN;
            if (s2 == 3) return TL_YELLOW;
        }
    }
    return TL_UNKNOWN;
}

//------------------------------------------------------------------------------
// 自主变道决策 (纯函数, 可单测; M3/3D): 见 adas_state.h 说明
//------------------------------------------------------------------------------
int auto_lane_change_dir(const Percept& p, int ego_lane, const Thresh& th, bool obs_alarm_now)
{
    // 1) 触发 = "已报警/已提示" (3D 避让: 先报警, 后变道):
    //    障碍物: 报警级确认完成 (obs_alarm_now -> "前方障碍物"语音已发)
    //    前车  : 贴脸"过近"条件 (语音"前方车辆过近"已随刹车状态进入发出)
    const bool veh_blk = p.front_inlane &&
        (p.front_bottom >= th.close_bottom) && (p.front_H > th.close_H) &&
        (p.front_dhdt > -0.02f) && (p.front_band_ov >= th.fcw_band_ov);
    const bool obs_blk = obs_alarm_now;
    if (!veh_blk && !obs_blk) return 0;

    // 2) 邻道合法性 (按"当前车道"判定; 进 3D 时 = 你设定的起始车道):
    //    车道1: 左边是道路边界 -> 禁止向左 (只能右变)
    //    车道3: 右边是道路边界 -> 禁止向右 (只能左变)
    //    车道2: 左右先过闸, 都可行才"优先向右"
    //    单侧闸 = 非实线(该侧分道线) + 无侧方车(BSD)
    const bool left_ok  = (ego_lane > 1) && !p.side_veh[0] && (p.lane_type[0] != LT_SOLID);
    const bool right_ok = (ego_lane < 3) && !p.side_veh[1] && (p.lane_type[1] != LT_SOLID);
    if (left_ok && !right_ok) return 1;
    if (right_ok && !left_ok) return 2;
    if (right_ok && left_ok)  return (ego_lane >= 3) ? 1 : 2;   // 双侧可行: 优先向右
    return 0;
}

// 红绿灯 水平闸 (放宽版): 只排除画面最左右两缘 (防路侧红物/邻道灯误报; 原 0.25~0.75 会把
//   车上看三盏灯的左右两盏挡在候选外 -> 修"按车道选灯选不了/总是中间灯")
bool tl_cx_ok(float cx, float img_w)
{
    if (img_w <= 0.0f) return false;
    const float t = cx / img_w;
    return (t >= 0.15f && t <= 0.85f);
}

// 障碍物纳入判定 (全像素单位): 够大 + 在自车道带内 + 未到车下
bool obs_admit_px(float cx_px, float bot_px, float h_px,
                  float img_h, float band_l_px, float band_r_px)
{
    if (img_h <= 0.0f) return false;
    if (h_px < 0.03f * img_h) return false;                        // 太远/太小
    if (cx_px < band_l_px || cx_px > band_r_px) return false;      // 不在自车道带内
    if (bot_px > 0.93f * img_h) return false;                      // 已到车下(通过)
    return true;
}

// 规划路线: 选绕行方向 (-1左 / +1右 / 0绕不过)
int route_avoid_side(float block_cx, float block_hw, float cor_l, float cor_r,
                     float car_half, float clear, bool l_ok, bool r_ok, float* out_x)
{
    const float xl = block_cx - block_hw - clear;      // 左侧通过时的路线 x
    const float xr = block_cx + block_hw + clear;      // 右侧通过时的路线 x
    const bool l_ok2 = l_ok && (xl - car_half >= cor_l);
    const bool r_ok2 = r_ok && (xr + car_half <= cor_r);
    const float gap_l = l_ok2 ? (block_cx - block_hw - cor_l) : -1.0f;
    const float gap_r = r_ok2 ? (cor_r - block_cx - block_hw) : -1.0f;
    if (l_ok2 && (!r_ok2 || gap_l > gap_r + 4.0f)) { if (out_x) *out_x = xl; return -1; }
    if (r_ok2) { if (out_x) *out_x = xr; return 1; }
    return 0;
}

// 规划路线: 绕行偏移需求 (cos 窗口 S 形)
float route_offset_demand(float y, float y_block, float target_off, float w)
{
    if (w <= 0.0f) return 0.0f;
    const float d = fabsf(y - y_block);
    if (d >= w) return 0.0f;
    return target_off * 0.5f * (1.0f + cosf(3.14159f * d / w));
}

// 同一物体判定 (融合抑制): IoU>0.3 或 (小框被覆盖>60% 且 尺度相近<5倍面积)
bool boxes_same_object(const BoxI& a, const BoxI& b)
{
    const int ix0 = std::max(a.x, b.x), iy0 = std::max(a.y, b.y);
    const int ix1 = std::min(a.x + a.w, b.x + b.w), iy1 = std::min(a.y + a.h, b.y + b.h);
    if (ix1 <= ix0 || iy1 <= iy0) return false;
    const float inter = (float)((ix1 - ix0) * (iy1 - iy0));
    const float fa = (float)(a.w * a.h), fb = (float)(b.w * b.h);
    const float uni = fa + fb - inter;
    if (uni > 0.0f && inter / uni > 0.3f) return true;
    const float small = std::min(fa, fb), big = std::max(fa, fb);
    if (small > 0.0f && inter / small > 0.6f && big < 5.0f * small) return true;
    return false;
}

//------------------------------------------------------------------------------
// StateMachine
//------------------------------------------------------------------------------
StateMachine::StateMachine()
{
    reset();
}

void StateMachine::reset()
{
    s_ = S_INIT;
    v_ = 0.0f;
    t_ = 0.0f;
    stop_reason_ = 0;
    danger_type_ = 0;
    enter_cnt_ = 0;
    exit_cnt_ = 0;
    brake_hold_ = 0;
    fcw_enter_ = 0;
    fcw_alarm_ = false;
    fcw_alarm_hold_ = 0;
    h_big_age_ = 9999;
    rate_hi_age_ = 9999;
    stop_src_ = 0;
    tl_confirmed_ = TL_UNKNOWN;
    tl_cand_ = TL_UNKNOWN;
    tl_cnt_ = 0;
    tl_unk_ = 0;
    stop_confirm_cnt_ = 0;
    junc_green_done_ = false;
    alarm_t_ = 0.0f;
    turn_t_ = 0.0f;
    turn_dir_ = 0;
    turn_moved_ = false;
    blink_dir_ = 0;
    blink_t_ = 0.0f;
    lane_chg_cool_t_ = 0.0f;
    accel_s_ = 0.0f;
    accel_ui_ = false;
    obs_enter_ = 0;
    obs_alarm_hold_ = 0;
    obs_h_age_ = 9999;
    obs_r_age_ = 9999;
    obs_gone_t_ = 0.0f;
    ped_gone_t_ = 0.0f;
    red_lost_t_ = 0.0f;
    ir_hold_t_ = 0.0f;
    ir_clear_t_ = 0.0f;
    laser_stop_latched_ = false;
    laser_clear_t_ = 0.0f;
    lane_ev_pending_ = false;
    lane_ev_dir_ = 0;
    lane_ev_start_ = 0;
    lane_ev_t_ = 0.0f;
    ir_stop_latched_ = false;
    out_ = Output();
}

// M0 0x82 事件 (变道/路口完成)
//   result: 0 DONE / 1 CAPPED / 2 CANCEL / 3 LINKLOSS
//   DONE/CAPPED: 采用 lane_after; CANCEL/LINKLOSS: 回退到变道前车道
void StateMachine::on_lane_event(int event, int result, int lane_after)
{
    if (event != 1 || !lane_ev_pending_) return;
    if ((result == 0 || result == 1) && lane_after >= 1 && lane_after <= 3)
        out_.ego_lane = lane_after;
    else if (result == 2 || result == 3)
        out_.ego_lane = lane_ev_start_;
    lane_ev_pending_ = false;
    lane_ev_dir_ = 0;
    lane_ev_t_ = 0.0f;
    if (s_ == S_TURN_L || s_ == S_TURN_R) s_ = S_DRIVE;
}

void StateMachine::apply_speed(float dt, float target, float rate)
{
    if (v_ < target) v_ = std::min(target, v_ + rate * dt);
    else if (v_ > target) v_ = std::max(target, v_ - rate * dt);
}

// 危险判定: 0=�?1=行人 2=贴脸点刹(不报�? 3=前车碰撞(待持�?���?
//   - 行人: 已在�?��道内(感知层按车道模型筛�?? + 宽松阈�?? 持续�??在防抖层
//   - 前车: 已在�?��道内(感知层按车道模型筛�??
//       贴脸兜底: 框底>0.80 �?框高>0.20 且车在动 -> 点刹不报�?//       碰撞: 框高>0.18 �?变率>0.8, 允�?不同�? 窗口 8 帧内先后命中 -> 持续�??后报警�?�刹
int StateMachine::danger_check(const Percept& p)
{
    bool moving = v_ > 2.0f;

    bool ped_danger = p.ped_strict && p.ped_dhdt > th_.ped_brake &&
                      p.ped_H >= 0.20f && p.ped_bottom >= th_.ped_near_bottom;
    if (ped_danger) return 1;

    // 前车两级:
    //   过近(刹停不报警): 框底 >= close_bottom (看不到框底) 且 框与决策带重叠 >= fcw_band_ov (碰带/侵占)
    //   危险(报警+急刹): 框高>coll_H 且 变率>coll_rate (窗口内允许不同帧), 需在自车道带内 (判据不变)
    if (p.front_H <= 0.02f)
    {
        h_big_age_ = 9999; rate_hi_age_ = 9999;
    }
    else
    {
        const bool close_hard = moving && p.front_inlane &&
                                (p.front_bottom >= th_.close_bottom) &&     // 贴脸 90%
                                (p.front_H > th_.close_H) &&                // 框高 > 20%
                                (p.front_dhdt > -0.02f) &&                  // 不能在远离
                                (p.front_band_ov >= th_.fcw_band_ov);       // 碰带 >= 6%
        if (close_hard) return 2;      // 前车过近 (无报警, 但也会刹停)

        if (p.front_inlane)
        {
            if (p.front_dhdt < -0.01f || p.front_bottom < th_.coll_min_bottom) { h_big_age_ = 9999; rate_hi_age_ = 9999; }
            if (p.front_H > th_.coll_H) h_big_age_ = 0; else if (h_big_age_ < 9999) h_big_age_++;
            if (p.front_dhdt > th_.coll_rate) rate_hi_age_ = 0; else if (rate_hi_age_ < 9999) rate_hi_age_++;
            if (h_big_age_ <= th_.coll_window && rate_hi_age_ <= th_.coll_window) return 3;
        }
        else { h_big_age_ = 9999; rate_hi_age_ = 9999; }
    }   // end else (有前车: 两级判定)

    // 障碍物 (锥桶/水马): 只认自车道带内 (感知层已筛并追踪), 与前车同构, 报警只认"跟踪特征":
    //   报警级(闪红): 碰撞特征(框高>obs_coll_H 且 变率>obs_coll_rate, 窗口内允许不同帧先后命中)
    //           或 极近兜底(框底>obs_close_bottom, 防静止/慢速) 或 已停稳且框底仍近(>obs_keep_bottom) -> 返回 4 (待确认)
    //   纯位置(框底>0.62)不再报警 -> 修复"一识别到就报警"
    //   点刹级(仅显示常亮红, 不减速): 框底 > obs_slow_bottom -> 感知层标红, 状态机不做任何动作
    if (p.obs_H > 0.02f)
    {
        if (p.obs_dhdt < -0.01f) { obs_h_age_ = 9999; obs_r_age_ = 9999; }   // 远离 -> 碰撞特征清零
        if (p.obs_H > th_.obs_coll_H) obs_h_age_ = 0; else if (obs_h_age_ < 9999) obs_h_age_++;
        if (p.obs_dhdt > th_.obs_coll_rate) obs_r_age_ = 0; else if (obs_r_age_ < 9999) obs_r_age_++;
        const bool coll = (obs_h_age_ <= th_.obs_coll_window && obs_r_age_ <= th_.obs_coll_window);
        const bool close_hard = (v_ > 2.0f) && (p.obs_bottom > th_.obs_close_bottom);   // 极近兜底
        const bool keep = (v_ <= 2.0f) && (p.obs_bottom > th_.obs_keep_bottom);         // 停稳保持 (车停稳且障碍很近, 90%)
        if (coll || close_hard || keep) return 4;        // 报警级 (待确认)
    }
    // 短暂丢失(闪断/单帧漏检): 龄期按帧增(衰减式), 不瞬间清零 -> 碰撞特征窗口容忍丢帧
    else { if (obs_h_age_ < 9999) obs_h_age_++; if (obs_r_age_ < 9999) obs_r_age_++; }

    // 激光兜底 (用户定): <=0.25m 直接进障碍物通道 (行人确认 dcur==1 优先 -> 只停车;
    //   其余情况按障碍物 -> 报警确认 -> 自动避让变道)
    if (p.laser_obs) return 4;

    return 0;
}

// 停车�?���? �?黄灯�??即自动减�?(方�?B: 实线才停�? 无实线缓�?
bool StateMachine::red_stop_cond(const Percept& p)
{
    (void)p;
    return (tl_confirmed_ == TL_RED || tl_confirmed_ == TL_YELLOW);
}

// 路口分流: 车道1 左转 / 车道2 直行 / 车道3 右转
//   左右转打灯并保持 junc_turn_dur(10s), 直行 turn_dur(3s); 只改状态/灯/箭头, 不做车道横移
void StateMachine::enter_junction_by_lane()
{
    junc_green_done_ = (tl_confirmed_ == TL_GREEN);   // 同一段绿灯只分流一次
    if (out_.ego_lane <= 1)
    {
        s_ = S_JUNC_L; turn_t_ = th_.junc_turn_dur;
        out_.arrow = AR_LEFT; out_.turn_cmd = 1;
    }
    else if (out_.ego_lane >= 3)
    {
        s_ = S_JUNC_R; turn_t_ = th_.junc_turn_dur;
        out_.arrow = AR_RIGHT; out_.turn_cmd = 2;
    }
    else
    {
        s_ = S_JUNC_S; turn_t_ = th_.turn_dur;
        out_.arrow = AR_STRAIGHT; out_.turn_cmd = 0;
    }
}

Output StateMachine::tick(float dt, const Percept& p, const Intent& it)
{
    t_ += dt;
    const float v0 = v_;              // 本帧初速度 (算加速度用)

    // 避让计时/标记复位 (仅在危险刹车中累计; 变道结束后清除)
    if (s_ != S_FCW_BRAKE) evade_t_ = 0.0f;
    if (s_ != S_TURN_L && s_ != S_TURN_R) evade_turn_ = false;

    // ---- R �? �?�?��正常 (清报�?停车/�?��, 车道回中�? 速度回巡�? ----
    if (it.reset_cmd)
    {
        s_ = S_DRIVE;
        v_ = th_.cruise;
        danger_type_ = 0;
        enter_cnt_ = 0;
        exit_cnt_ = 0;
        brake_hold_ = 0;
        fcw_enter_ = 0;
        fcw_alarm_ = false;
        fcw_alarm_hold_ = 0;
        h_big_age_ = 9999;
        rate_hi_age_ = 9999;
        stop_src_ = 0;
        alarm_t_ = 0.0f;
        accel_s_ = 0.0f;
        accel_ui_ = false;
        obs_enter_ = 0;
        obs_alarm_hold_ = 0;
        obs_h_age_ = 9999;
        obs_r_age_ = 9999;
        obs_gone_t_ = 0.0f;
        ped_gone_t_ = 0.0f;
        turn_t_ = 0.0f;
        turn_dir_ = 0;
        turn_moved_ = false;
        evade_t_ = 0.0f;
        evade_turn_ = false;
        evade_arm_t_ = 0.0f;
        stop_evade_t_ = 0.0f;
        ir_hold_t_ = 0.0f;
        ir_clear_t_ = 0.0f;
        ir_stop_latched_ = false;
        laser_stop_latched_ = false;
        laser_clear_t_ = 0.0f;
        lane_ev_pending_ = false;
        lane_ev_dir_ = 0;
        lane_ev_start_ = 0;
        lane_ev_t_ = 0.0f;
        blink_dir_ = 0;
        blink_t_ = 0.0f;
        stop_reason_ = 0;
        stop_confirm_cnt_ = 0;
        over_cnt_ = 0;
        over_alarm_ = false;
        stop_slow_t_ = 0.0f;
        stop_ui_t_ = 0.0f;
        stop_cool_t_ = 0.0f;
        stop_prev_ = false;
        zebra_cool_t_ = 0.0f;
        red_lost_t_ = 0.0f;
        obs_alarm_ = false;
        tl_confirmed_ = TL_UNKNOWN;    // R 归正: 红绿灯确认/候选一并复位 (按R可恢复)
        tl_cand_ = TL_UNKNOWN;
        tl_cnt_ = 0;
        tl_unk_ = 0;
        for (int i = 0; i < 40; ++i) { tl_slot_r_[i] = tl_slot_g_[i] = tl_slot_y_[i] = 0.0f; }
        tl_clock_ = 0.0f;
        out_ = Output();
        out_.ego_lane = 2;
        out_.state = s_;
        out_.speed = v_;
        out_.tl_color = tl_confirmed_;
        return out_;
    }

    // 停稳�? 不在 DECEL 时清�?(重进 DECEL 重新�?��)
    if (s_ != S_DECEL) stop_confirm_cnt_ = 0;

    // ---- 红绿灯滑窗投票 (1.2s 窗口 = 40×30ms 槽; 窗口内同色累计 >=tl_confirm_s 且占优才确认) ----
    //   ★ 灵敏档 (框到即快速确认): 0.18s ≈ 5-6帧@30fps
    //   锁存: 连续 tl_lost_s 秒无任何灯 -> 回 UNKNOWN; 范围外灯由上层闸门滤除(不影响显示)
    {
        const float dtc = (dt > 0.2f) ? 0.2f : dt;
        const float t_new = tl_clock_ + dtc;
        const int s_old = (int)(tl_clock_ / 0.03f);
        const int s_new = (int)(t_new / 0.03f);
        if (s_new - s_old >= 40)
        {
            for (int i = 0; i < 40; ++i) tl_slot_r_[i] = tl_slot_g_[i] = tl_slot_y_[i] = 0.0f;
        }
        else
        {
            for (int s = s_old + 1; s <= s_new; ++s)
            {
                const int k = ((s % 40) + 40) % 40;
                tl_slot_r_[k] = tl_slot_g_[k] = tl_slot_y_[k] = 0.0f;
            }
        }
        tl_clock_ = t_new;
        if (p.tl_color == TL_RED || p.tl_color == TL_GREEN || p.tl_color == TL_YELLOW)
        {
            const int k = ((s_new % 40) + 40) % 40;
            if (p.tl_color == TL_RED)        tl_slot_r_[k] += dtc;
            else if (p.tl_color == TL_GREEN) tl_slot_g_[k] += dtc;
            else                             tl_slot_y_[k] += dtc;
            tl_unk_ = 0;
        }
        else
        {
            tl_unk_ += (int)(dtc * 1000.0f + 0.5f);
        }
        float wr = 0.0f, wg = 0.0f, wy = 0.0f;
        for (int i = 0; i < 40; ++i) { wr += tl_slot_r_[i]; wg += tl_slot_g_[i]; wy += tl_slot_y_[i]; }
        // 调试量: 窗口内最大者(候选)与其累计时长(1/100s 单位)
        if (wr >= wg && wr >= wy) { tl_cand_ = (wr > 0.0f) ? TL_RED : TL_UNKNOWN; tl_cnt_ = (int)(wr * 100.0f); }
        else if (wg >= wy)        { tl_cand_ = TL_GREEN; tl_cnt_ = (int)(wg * 100.0f); }
        else                      { tl_cand_ = TL_YELLOW; tl_cnt_ = (int)(wy * 100.0f); }
        // 确认: 累计达标 + 优势余量 0.05s (防红绿抖动来回切; 灵敏度优先)
        if (wr >= th_.tl_confirm_s && wr >= wg + 0.05f && wr >= wy + 0.05f)      tl_confirmed_ = TL_RED;
        else if (wg >= th_.tl_confirm_s && wg >= wr + 0.05f && wg >= wy + 0.05f) tl_confirmed_ = TL_GREEN;
        else if (wy >= th_.tl_confirm_s && wy >= wr + 0.05f && wy >= wg + 0.05f) tl_confirmed_ = TL_YELLOW;
        // 锁存超时: 连续无灯 -> 回未知
        if (tl_unk_ >= (int)(th_.tl_lost_s * 1000.0f)) tl_confirmed_ = TL_UNKNOWN;
        if (tl_confirmed_ != TL_GREEN) junc_green_done_ = false;   // 绿灯离开/变红 -> 允许下一次路口分流
    }

    // ---- 危险防抖 ----
    //   行人: 持续 ped_confirm_frames 帧确�?(衰减�? 排除�?��干扰
    //   前车碰撞: 持续 fcw_confirm_frames �? 报�?在特征消失后保持 fcw_alarm_hold_frames 再解�?    //   贴脸兜底: �?��刹不报�?
    int dcur = danger_check(p);

    if (dcur == 1) { enter_cnt_++; exit_cnt_ = 0; if (enter_cnt_ >= th_.ped_confirm_frames) { danger_type_ = 1; fcw_alarm_ = false; } }
    else enter_cnt_ = std::max(0, enter_cnt_ - 1);

    if (dcur == 3)
    {
        if (danger_type_ == 0) { danger_type_ = 2; fcw_alarm_ = false; }  // 确认期间先点刹
        fcw_enter_++; exit_cnt_ = 0;
        fcw_alarm_hold_ = th_.fcw_alarm_hold_frames;
        if (fcw_enter_ >= th_.fcw_confirm_frames) fcw_alarm_ = true;
        // 障碍物通道衰减
        obs_enter_ = std::max(0, obs_enter_ - 1);
        if (obs_alarm_hold_ > 0) obs_alarm_hold_--;
        if (obs_alarm_ && obs_alarm_hold_ <= 0) obs_alarm_ = false;
    }
    else if (dcur == 4)
    {
        // 障碍物报警级: 连续 obs_confirm_frames 帧确认 -> AL_OBS + 急刹
        if (danger_type_ == 0) { danger_type_ = 2; fcw_alarm_ = false; }
        obs_enter_++; exit_cnt_ = 0;
        obs_alarm_hold_ = th_.obs_alarm_hold_frames;
        if (obs_enter_ >= th_.obs_confirm_frames) obs_alarm_ = true;
        // 前车通道衰减
        fcw_enter_ = std::max(0, fcw_enter_ - 1);
        if (fcw_alarm_hold_ > 0) fcw_alarm_hold_--;
        if (fcw_alarm_ && fcw_alarm_hold_ <= 0) fcw_alarm_ = false;
    }
    else
    {
        fcw_enter_ = std::max(0, fcw_enter_ - 1);
        if (fcw_alarm_hold_ > 0) fcw_alarm_hold_--;
        if (fcw_alarm_ && fcw_alarm_hold_ <= 0) fcw_alarm_ = false;   // 特征消失 -> 解除报警 (降级点刹)
        obs_enter_ = std::max(0, obs_enter_ - 1);
        if (obs_alarm_hold_ > 0) obs_alarm_hold_--;
        if (obs_alarm_ && obs_alarm_hold_ <= 0) obs_alarm_ = false;   // 障碍物特征消失 -> 解除报警
        if (dcur == 2)
        {
            if (danger_type_ == 0) danger_type_ = 2;   // 贴脸/障碍物点刹
            fcw_alarm_ = false;                        // ★ 进入"过近"立即撤销"前车危险" (该是过近就不是危险)
            fcw_alarm_hold_ = 0;
            exit_cnt_ = 0;
        }
        else if (dcur == 0 && danger_type_ != 0)
        {
            exit_cnt_++;
            if (exit_cnt_ >= th_.exit_frames)
            {
                danger_type_ = 0;
                // 前车报警不在此清: 由保持时间(45帧≈1.5s)自然收尾 -> "前车危险"不会一瞬间消失
                obs_alarm_ = false;
                obs_alarm_hold_ = 0;
            }
        }
    }

    // ---- 自主变道冷却计时 / 3D 避让意图锁存 ----
    if (lane_chg_cool_t_ > 0.0f) lane_chg_cool_t_ -= dt;
    if (evade_arm_t_ > 0.0f) evade_arm_t_ -= dt;
    if (it.auto_lane_cmd && obs_alarm_) evade_arm_t_ = th_.evade_arm_dur;   // 报警在 -> 锁存刷新 (掉线后仍保留)
    if (s_ != S_STOP || stop_src_ != 3) stop_evade_t_ = 0.0f;              // 仅"障碍物刹停"状态下累计

    // ---- 停车牌 (STOP): 上升沿触发一次短暂减速 (带冷却, 防检测抖动反复触发) ----
    if (stop_cool_t_ > 0.0f) stop_cool_t_ -= dt;
    if (p.stop_sign && !stop_prev_ && s_ == S_DRIVE && stop_cool_t_ <= 0.0f)
    {
        s_ = S_STOP_SIGN;
        stop_slow_t_ = th_.stop_slow_dur;
        stop_cool_t_ = 4.0f;
    }
    stop_prev_ = p.stop_sign;

    // ---- 斑马线: 距离足够近 -> 短暂减速 (同 stop 参数, 触发距离更近, 带冷却) ----
    if (zebra_cool_t_ > 0.0f) zebra_cool_t_ -= dt;
    if (p.zebra_present && p.zebra_dist > 1.2f && p.zebra_dist < th_.zebra_near &&
        s_ == S_DRIVE && zebra_cool_t_ <= 0.0f)
    {
        s_ = S_ZEBRA;
        stop_slow_t_ = th_.stop_slow_dur;
        zebra_cool_t_ = 4.0f;
    }

    // ---- 激光 <=0.20m 停车锁存: 必须 >0.40m 持续 0.5s 才允许恢复/绕行 ----
    if (p.laser_obs && !p.laser_evade) laser_stop_latched_ = true;
    if (laser_stop_latched_)
    {
        if (p.laser_clear)
        {
            laser_clear_t_ += dt;
            if (laser_clear_t_ >= th_.laser_release_s)
            {
                laser_stop_latched_ = false;
                laser_clear_t_ = 0.0f;
            }
        }
        else laser_clear_t_ = 0.0f;
    }

    // ---- 红外 (任一侧) 连续确认 3s -> 停车, 直到红外消失 ----
    //   停车期间决策帧发 state=10 (急停), M0 会取消任何在跑的变道动作并持续停车
    if (p.ir_active)
    {
        ir_clear_t_ = 0.0f;
        ir_hold_t_ += dt;
        if (ir_hold_t_ >= th_.ir_confirm_s) ir_stop_latched_ = true;
    }
    else
    {
        ir_hold_t_ = 0.0f;
        if (ir_stop_latched_)
        {
            ir_clear_t_ += dt;
            if (ir_clear_t_ >= th_.ir_release_s)
            {
                ir_stop_latched_ = false;
                ir_clear_t_ = 0.0f;
            }
        }
    }
    if (ir_stop_latched_)
    {
        switch (s_)
        {
        case S_DRIVE: case S_DECEL: case S_SIGNAL_RUN:
        case S_TURN_L: case S_TURN_R:
        case S_BLOCKED: case S_SIDE_WARN:
        case S_JUNC_L: case S_JUNC_R: case S_JUNC_S:
        case S_ZEBRA: case S_STOP_SIGN:
        case S_FCW_BRAKE: case S_PED_BRAKE:
            s_ = S_STOP; stop_reason_ = 2; stop_src_ = 5;
            break;
        default:
            break;
        }
    }

    // ---- 初始化输出 ----
    out_.state = s_;
    out_.arrow = AR_STRAIGHT;      // 行为箭头: 变道/转向过程中才显示方向, 其余为直行
    out_.alarm = AL_NONE;
    out_.brake_light = false;
    out_.turn_sig[0] = false;
    out_.turn_sig[1] = false;
    out_.turn_cmd = 0;             // 稳态转向命令每帧复位 (转向中/闪灯时重新置 1/2)
    if (lane_ev_pending_ && lane_ev_dir_)
    {
        // 变道等待 M0 0x82 期间 (含障碍暂停/续行) 保持转向灯, 直到事件结束
        out_.turn_cmd = lane_ev_dir_;
        out_.turn_sig[lane_ev_dir_ - 1] = fmodf(t_, 0.666f) < 0.333f;
    }
    out_.stopped = (v_ <= 0.01f);
    out_.side_l = p.side_veh[0];   // 侧方有车 (各视图标红用, 与 M2 座舱判定同源)
    out_.side_r = p.side_veh[1];
    out_.obs_danger = (obs_enter_ > 0 || obs_alarm_);   // 障碍物危险通道进行中 (含报警级确认窗口)

    // ---- 状�?�机�?�� ----
    switch (s_)
    {
    case S_INIT:
        s_ = S_DRIVE;
        out_.state = s_;
        break;

    case S_DRIVE:
    {
        // 速度: Shift 模拟油门(vmax_throttle) > ↑ 到 vmax > 巡航/限速目标
        //   未识别到限速牌: 与以前完全一致 (目标 cruise)
        //   识别到: 目标 = 限速-3; 提升慢(少提升) / 回落快(多减低)
        if (it.accel_cmd) v_ = std::min(th_.vmax_throttle, v_ + th_.accel * dt);
        else if (it.go_cmd) v_ = std::min(th_.vmax, v_ + th_.accel * dt);
        else
        {
            float tgt = th_.cruise;
            float rate = th_.accel;
            if (p.speed_limit > 0)
            {
                tgt = (float)p.speed_limit - th_.limit_margin;
                if (tgt < 0.0f) tgt = 0.0f;
                rate = (v_ > tgt) ? th_.rate_down : th_.rate_up;
            }
            apply_speed(dt, tgt, rate);
        }

        // ★ 用户定 (M3/3D): 识别到红绿灯(检出框/已确认颜色) 时车道线按实线显示 -> 禁止变道
        //   (与画面实线一致; M2 不启用该拦截, 行为不变)
        const bool tl_solid_m3 = it.junc_cmd && (p.tl_seen || tl_confirmed_ != TL_UNKNOWN);

        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (red_stop_cond(p)) { s_ = S_DECEL; }
        else if (it.junc_cmd && tl_confirmed_ == TL_GREEN && !junc_green_done_)
        {
            // M3 绿灯 (无斑马线 / 斑马线减速后 / 斑马线后已回 DRIVE) -> 直接按车道分流
            enter_junction_by_lane();
        }
        else if (it.turn_req == 1)
        {
            if (out_.ego_lane <= 1 || tl_solid_m3)   // 左边界 / 实线(识别到红绿灯)
            {
                s_ = S_BLOCKED;
                alarm_t_ = th_.blocked_alarm_t;
            }
            else if (p.lane_type[0] == LT_SOLID)
            {
                s_ = S_BLOCKED;
                alarm_t_ = th_.blocked_alarm_t;
            }
            else if (p.side_veh[0])
            {
                s_ = S_SIDE_WARN;
                alarm_t_ = th_.side_alarm_t;
            }
            else
            {
                s_ = S_TURN_L;
                turn_dir_ = 1;
                turn_t_ = th_.turn_dur;
                turn_moved_ = false;
            }
        }
        else if (it.turn_req == 2)
        {
            if (out_.ego_lane >= 3 || tl_solid_m3)   // 右边界 / 实线(识别到红绿灯)
            {
                s_ = S_BLOCKED;
                alarm_t_ = th_.blocked_alarm_t;
            }
            else if (p.lane_type[1] == LT_SOLID)
            {
                s_ = S_BLOCKED;
                alarm_t_ = th_.blocked_alarm_t;
            }
            else if (p.side_veh[1])
            {
                s_ = S_SIDE_WARN;
                alarm_t_ = th_.side_alarm_t;
            }
            else
            {
                s_ = S_TURN_R;
                turn_dir_ = 2;
                turn_t_ = th_.turn_dur;
                turn_moved_ = false;
            }
        }
        else if (it.lane_req >= 1 && it.lane_req <= 3)
        {
            // �?��直接切换车道 (测试条件1, 无虚实校�?
            int nl = it.lane_req;
            if (nl != out_.ego_lane)
            {
                blink_dir_ = (nl < out_.ego_lane) ? 1 : 2;
                blink_t_ = th_.turn_dur;
            }
            out_.ego_lane = nl;
        }
        else if (it.stop_cmd)
        {
            s_ = S_STOP;
            stop_reason_ = 0;
            stop_src_ = 0;
        }
        break;
    }

    case S_DECEL:
    {
        out_.brake_light = true;
        out_.arrow = AR_NONE;
        // 红灯减速中也支持 1/2/3 直接换道选灯 (原来只在 S_DRIVE 处理 -> 停车时按键被吞)
        if (it.lane_req >= 1 && it.lane_req <= 3)
        {
            int nl = it.lane_req;
            if (nl != out_.ego_lane)
            {
                blink_dir_ = (nl < out_.ego_lane) ? 1 : 2;
                blink_t_ = th_.turn_dur;
            }
            out_.ego_lane = nl;
        }   // 减�?�制动中不显示转向�?�?        // 停稳�? �?���?黄连�?��认满 stop_confirm_frames 才真正刹�?
        //   否则�?��行到 creep (�?���?���?��多缓�? 不会刹停)
        if (tl_confirmed_ == TL_RED || tl_confirmed_ == TL_YELLOW)
        {
            if (stop_confirm_cnt_ < 32767) stop_confirm_cnt_++;
        }
        else
        {
            stop_confirm_cnt_ = 0;
        }
        // 刹停条件(两条或): ① 识别到任一实线 -> 立即停; ② 识别不到实线 -> 红/黄确认满
        //   stop_confirm_frames 帧再停 (修复"虚线/无实线时停不下来一直缓行")
        bool solid_any = (p.lane_type[0] == LT_SOLID || p.lane_type[1] == LT_SOLID);
        bool may_stop = solid_any || (stop_confirm_cnt_ >= th_.stop_confirm_frames);
        if (may_stop)
        {
            v_ = std::max(0.0f, v_ - th_.decel_light * dt);
        }
        else if (v_ > th_.creep)
        {
            v_ = std::max(th_.creep, v_ - th_.decel_light * dt);
        }
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (tl_confirmed_ == TL_GREEN)
        {
            // 红灯减速中变绿 (未停稳) -> M3 也要按车道分流
            if (it.junc_cmd) enter_junction_by_lane();
            else s_ = S_DRIVE;
        }
        else if (tl_confirmed_ == TL_UNKNOWN)
        {
            s_ = S_DRIVE;         // 信号丢失超时/无灯 -> 恢复行驶
        }
        else if (it.go_cmd && tl_confirmed_ == TL_RED)
        {
            s_ = S_SIGNAL_RUN;        // 红灯强制行驶 -> �?���?���?
        }
        else if (it.go_cmd && tl_confirmed_ == TL_YELLOW)
        {
            s_ = S_DRIVE;             // 黄灯强制通过不算�?���?
        }
        else if (may_stop && v_ <= 0.01f) { s_ = S_RED_STOP; red_lost_t_ = 0.0f; }
        break;
    }

    case S_RED_STOP:
        v_ = 0.0f;
        out_.brake_light = true;
        out_.arrow = AR_NONE;
        // 等灯期间 1/2/3 直接换道选灯: 换到绿灯车道后下一帧自动恢复行驶 (演示"选灯切换道路")
        if (it.lane_req >= 1 && it.lane_req <= 3)
        {
            int nl = it.lane_req;
            if (nl != out_.ego_lane)
            {
                blink_dir_ = (nl < out_.ego_lane) ? 1 : 2;
                blink_t_ = th_.turn_dur;
            }
            out_.ego_lane = nl;
        }
        if (danger_type_ != 0)
        {
            // 障碍物确认窗口 (obs_enter_>0 未确认): 不占报警通道 -> 语音端不误播"前车危险";
            //   确认后 obs_alarm_ 生效 -> "前方障碍物"
            out_.alarm = (danger_type_ == 1) ? AL_PED : (obs_alarm_ ? AL_OBS : (out_.obs_danger ? AL_NONE : AL_FCW));
        }
        else if (tl_confirmed_ == TL_GREEN)
        {
            // 绿灯分流 (M3/3D 专属): 车道1 左转 / 车道2 直行 / 车道3 右转
            //   M2 等正常路径 (it.junc_cmd=false) 恢复老行为: 绿灯直行
            //   (路口转向走 S_JUNC_L/R -> 决策帧 state=14/15, 与变道 5/6 区分)
            if (it.junc_cmd) enter_junction_by_lane();
            else s_ = S_DRIVE;
        }
        else if (tl_confirmed_ == TL_UNKNOWN)
        {
            // 红灯信号丢失 (灯出画/判不出色): 冷却一会仍无灯 -> 恢复行驶 (不用等绿灯/按键)
            red_lost_t_ += dt;
            if (red_lost_t_ >= th_.red_lost_resume_s) s_ = S_DRIVE;
        }
        else if (it.go_cmd && tl_confirmed_ == TL_RED)
        {
            s_ = S_SIGNAL_RUN;        // 红灯强制行驶 -> 闯红灯报警
        }
        else if (it.go_cmd && tl_confirmed_ == TL_YELLOW)
        {
            s_ = S_DRIVE;             // 黄灯停车后可驶离
        }
        else red_lost_t_ = 0.0f;      // 红/黄灯仍在 -> 冷却计时清零
        break;

    case S_SIGNAL_RUN:
        out_.alarm = AL_RED_LIGHT_RUN;
        out_.brake_light = false;
        if (it.go_cmd) v_ = std::min(th_.vmax, v_ + th_.accel * dt);
        else v_ = std::max(0.0f, v_ - th_.decel_light * dt);
        if (tl_confirmed_ == TL_GREEN) { s_ = S_DRIVE; }
        else if (v_ <= 0.01f) { s_ = S_RED_STOP; }
        break;

    case S_TURN_L:
    case S_TURN_R:
    {
        bool isL = (s_ == S_TURN_L);
        out_.arrow = isL ? AR_LEFT : AR_RIGHT;
        if (!lane_ev_pending_)
        {
            lane_ev_pending_ = true;
            lane_ev_dir_ = isL ? 1 : 2;
            lane_ev_start_ = out_.ego_lane;
            lane_ev_t_ = 0.0f;
        }
        out_.turn_cmd = isL ? 1 : 2;      // 稳态转向命令 (闪烁由车端 M0 产生)
        // 打灯相位锚定变道开始时刻 (进入即开始闪)
        float elapsed = th_.turn_dur - turn_t_;
        out_.turn_sig[isL ? 0 : 1] = sinf(2.0f * 3.14159f * 1.5f * elapsed) > 0.0f;
        // 打灯 turn_move_at 秒后立即起移(与打灯重叠), 只翻一次; 灯继续闪到 turn_dur 结束
        if (!turn_moved_ && elapsed >= th_.turn_move_at)
        {
            out_.ego_lane += isL ? -1 : 1;
            if (out_.ego_lane < 1) out_.ego_lane = 1;
            if (out_.ego_lane > 3) out_.ego_lane = 3;
            turn_moved_ = true;
        }
        turn_t_ -= dt;
        // 3D 自主避让: 允许从刹停状态起步绕行 (仅避让变道; 手动变道不受影响)
        if (evade_turn_ && it.auto_lane_cmd) v_ = std::min(th_.cruise, v_ + th_.accel * dt);

        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2 && !evade_turn_) { s_ = S_FCW_BRAKE; }   // 自主避让变道不被弹回
        else if ((p.laser_obs && !p.laser_evade) || laser_stop_latched_) { s_ = S_FCW_BRAKE; }        // <=0.25m: 立即放弃变道 -> 停车
        else if (lane_ev_pending_)
        {
            // 等 M0 的 0x82 完成事件 (只计行驶时间; 停车期间暂停)
            lane_ev_t_ += dt;
            if (lane_ev_t_ >= th_.lane_evt_timeout)
            {
                lane_ev_pending_ = false;
                lane_ev_dir_ = 0;
                lane_ev_t_ = 0.0f;
                s_ = S_DRIVE;                       // 12s 无事件: 视为异常, 结束本次变道
            }
        }
        else if (turn_t_ <= 0.0f) { s_ = S_DRIVE; }
        break;
    }

    case S_JUNC_L:
    case S_JUNC_R:
    case S_JUNC_S:
    {
        // 路口转向/直行 (绿灯分流): 打灯(直行不打) + 从停车起步加减速通过; 不做车道横移
        const bool isL = (s_ == S_JUNC_L);
        const bool isS = (s_ == S_JUNC_S);
        if (isS)
        {
            out_.arrow = AR_STRAIGHT;     // 路口直行 (决策帧 16)
            out_.turn_cmd = 0;
        }
        else
        {
            out_.arrow = isL ? AR_LEFT : AR_RIGHT;
            out_.turn_cmd = isL ? 1 : 2;      // 稳态转向命令 (闪烁由车端 M0 产生)
            const float elapsed = th_.junc_turn_dur - turn_t_;
            out_.turn_sig[isL ? 0 : 1] = sinf(2.0f * 3.14159f * 1.5f * elapsed) > 0.0f;
        }
        v_ = std::min(th_.cruise, v_ + th_.accel * dt);   // 绿灯起步 -> 巡航
        turn_t_ -= dt;
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (turn_t_ <= 0.0f) { s_ = S_DRIVE; }
        break;
    }

    case S_BLOCKED:
        // 实线拒绝: 真实行为=直�?(�?, 报�?�?��通道
        out_.alarm = AL_SOLID_LINE;
        out_.arrow = AR_STRAIGHT;
        alarm_t_ -= dt;
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (alarm_t_ <= 0.0f) { s_ = S_DRIVE; }
        break;

    case S_SIDE_WARN:
        out_.alarm = AL_SIDE;
        out_.arrow = AR_STRAIGHT;
        alarm_t_ -= dt;
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (alarm_t_ <= 0.0f) { s_ = S_DRIVE; }
        break;

    case S_PED_BRAKE:
        out_.alarm = AL_PED;
        out_.brake_light = true;
        out_.arrow = AR_NONE;
        if (danger_type_ == 1)
        {
            brake_hold_ = th_.brake_hold_frames;
            v_ = std::max(0.0f, v_ - th_.decel_brake * dt);
            if (v_ <= 0.01f) { s_ = S_STOP; stop_reason_ = 2; stop_src_ = 1; ped_gone_t_ = 0.0f; }
        }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else
        {
            // 危险已解�? 持有期缓刹但不刹�?保底 10 km/h), 结束后自动恢�?
            bool retreat = (p.ped_dhdt < -0.01f) || (p.ped_H <= 0.02f);
            if (retreat) brake_hold_ = 0;
            else if (brake_hold_ > 0) brake_hold_--;
            v_ = std::max(10.0f, v_ - th_.decel_light * dt);
            if (brake_hold_ <= 0) s_ = S_DRIVE;
        }
        break;

    case S_FCW_BRAKE:
    {
        // 前车过近(一级): 点刹不报警不刹停(保底10); 二级(碰撞): 报警 + 急刹(可刹停)
        //   障碍物来源: 报警文案用 AL_OBS ("前方障碍物")
        out_.alarm = obs_alarm_ ? AL_OBS : (fcw_alarm_ ? AL_FCW : AL_NONE);
        out_.brake_light = true;
        out_.arrow = AR_NONE;
        if (danger_type_ == 2)
        {
            brake_hold_ = th_.brake_hold_frames;
            // ★ 3D 自主避让 (先报警后变道): 障碍物报警确认 / 前车贴脸"过近" 之后延迟 -> 打灯变道
            bool evaded = false;
            if (it.auto_lane_cmd && lane_chg_cool_t_ <= 0.0f && !ir_stop_latched_ && !lane_ev_pending_)
            {
                const bool veh_close = p.front_inlane &&
                    (p.front_bottom >= th_.close_bottom) && (p.front_H > th_.close_H) &&
                    (p.front_dhdt > -0.02f) && (p.front_band_ov >= th_.fcw_band_ov);
                // 激光 <=0.20m: 只停车, 不执行变道
                const bool laser_no_evade = laser_stop_latched_ || (p.laser_obs && !p.laser_evade);
                if (!laser_no_evade && (obs_alarm_ || veh_close || evade_arm_t_ > 0.0f))
                {
                    evade_t_ += dt;
                    if (evade_t_ >= th_.auto_lane_delay)
                    {
                        const int adir = auto_lane_change_dir(p, out_.ego_lane, th_, obs_alarm_);
                        if (adir == 1)
                        {
                            s_ = S_TURN_L; turn_dir_ = 1; turn_t_ = th_.turn_dur; turn_moved_ = false;
                            evade_turn_ = true; evade_arm_t_ = 0.0f; lane_chg_cool_t_ = th_.auto_lane_cooldown; evaded = true;
                        }
                        else if (adir == 2)
                        {
                            s_ = S_TURN_R; turn_dir_ = 2; turn_t_ = th_.turn_dur; turn_moved_ = false;
                            evade_turn_ = true; evade_arm_t_ = 0.0f; lane_chg_cool_t_ = th_.auto_lane_cooldown; evaded = true;
                        }
                    }
                }
                else evade_t_ = 0.0f;
            }
            if (!evaded)
            {
                // 过近(无报警)与危险(报警)都刹停 (用户要求: 点刹也停); 区别只在报警输出与 stop_src
                v_ = std::max(0.0f, v_ - th_.decel_brake * dt);
                if (v_ <= 0.01f)
                {
                    s_ = S_STOP; stop_reason_ = 2;
                    stop_src_ = obs_alarm_ ? 3 : (fcw_alarm_ ? 2 : 4);   // 4=前车过近(无报警)刹停
                    obs_gone_t_ = 0.0f;
                }
            }
        }
        else if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else
        {
            // 危险已解除: 持有期缓刹但不刹停 (保底 10 km/h), 结束后自动恢复
            bool retreat = (p.front_dhdt < -0.01f) || (p.front_H <= 0.02f);
            if (p.obs_H > 0.02f && p.obs_bottom > th_.obs_slow_bottom) retreat = false;   // 障碍物仍在近处 -> 保持
            if (retreat) brake_hold_ = 0;
            else if (brake_hold_ > 0) brake_hold_--;
            v_ = std::max(10.0f, v_ - th_.decel_light * dt);
            if (brake_hold_ <= 0) s_ = S_DRIVE;
        }
        break;
    }

    case S_STOP:
        v_ = 0.0f;
        out_.arrow = AR_NONE;
        // 前车(危险)刹车等待期间: 前车仍在且够近 -> 报警持续保持不闪断 (危险解除后由保持时间收尾)
        if (stop_src_ == 2 && fcw_alarm_ && p.front_H > 0.02f && p.front_bottom > th_.near_bottom)
            fcw_alarm_hold_ = th_.fcw_alarm_hold_frames;
        // 刹车灯? 手动停车保持亮? 红灯变绿后熄? 危险未解除保持亮
        if (stop_reason_ == 0) out_.brake_light = true;
        else if (danger_type_ != 0) out_.brake_light = true;
        else if (ir_stop_latched_) out_.brake_light = true;

        if (danger_type_ != 0)
        {
            // 停车等待时危险未解除: 保持报警, 不允许起步
            out_.alarm = (danger_type_ == 1) ? AL_PED : (obs_alarm_ ? AL_OBS : (fcw_alarm_ ? AL_FCW : AL_NONE));
            // ★ 3D 自主避让 (用户定): 障碍物刹停后 障碍物仍在正前 + 旁侧可走 -> 自动起步绕行
            //   激光: 仅 0.20~0.40m 允许变道; <=0.20m 保持停车; 红外锁存期间不绕行
            if (it.auto_lane_cmd && stop_src_ == 3 && !ir_stop_latched_ && !laser_stop_latched_ &&
                !lane_ev_pending_ &&                (p.obs_H > 0.02f || p.laser_evade) &&
                !(p.laser_obs && !p.laser_evade))
            {
                stop_evade_t_ += dt;
                if (stop_evade_t_ >= th_.stop_evade_delay && lane_chg_cool_t_ <= 0.0f)
                {
                    // 此处只问"方向是否合法" (报警/提示已在刹停前发过)
                    const int adir = auto_lane_change_dir(p, out_.ego_lane, th_, true);
                    if (adir == 1)
                    {
                        s_ = S_TURN_L; turn_dir_ = 1; turn_t_ = th_.turn_dur; turn_moved_ = false;
                        evade_turn_ = true; evade_arm_t_ = 0.0f; lane_chg_cool_t_ = th_.auto_lane_cooldown;
                    }
                    else if (adir == 2)
                    {
                        s_ = S_TURN_R; turn_dir_ = 2; turn_t_ = th_.turn_dur; turn_moved_ = false;
                        evade_turn_ = true; evade_arm_t_ = 0.0f; lane_chg_cool_t_ = th_.auto_lane_cooldown;
                    }
                }
            }
        }
        else if (stop_src_ == 2 && !ir_stop_latched_ && !laser_stop_latched_ &&
                 (p.front_H <= 0.02f || p.front_dhdt < -0.02f))
        {
            // 前车危险刹停后: 目标消失 或 前车在远离(框在缩小) -> 自动恢复行驶 (↑ 仍可手动恢复)
            s_ = S_DRIVE;
        }
        else if (stop_src_ == 4 && !ir_stop_latched_ && !laser_stop_latched_ &&
                 (p.front_H <= 0.02f || p.front_bottom < th_.close_bottom - 0.02f))
        {
            // 前车过近刹停后: 框底离开画面底(不再贴脸) 或 目标消失 -> 自动恢复
            s_ = S_DRIVE;
        }
        else if (stop_src_ == 3)
        {
            // 障碍物刹停后: 框消失/离开车道带 需持续 obs_gone_confirm_s 才自动恢复 (防漏检误起步)
            if (p.obs_H > 0.02f || p.laser_obs) obs_gone_t_ = 0.0f;
            else
            {
                obs_gone_t_ += dt;
                if (obs_gone_t_ >= th_.obs_gone_confirm_s && !ir_stop_latched_ && !laser_stop_latched_) s_ = S_DRIVE;
            }
        }
        else if (stop_src_ == 1)
        {
            // 行人刹停后: 行人消失需持续 ped_gone_confirm_s(1s) 才自动恢复; 期间仍可按 ↑ 手动恢复
            if (p.ped_H > 0.02f) ped_gone_t_ = 0.0f;
            else
            {
                ped_gone_t_ += dt;
                if (ped_gone_t_ >= th_.ped_gone_confirm_s && !ir_stop_latched_ && !laser_stop_latched_) s_ = S_DRIVE;
            }
            if (s_ == S_STOP && it.go_cmd && !ir_stop_latched_ && !laser_stop_latched_) s_ = S_DRIVE;
        }
        else if (stop_src_ == 5)
        {
            // 红外 3s 确认停车: 保持到红外消失 (ir_release_s 确认)
            if (!ir_stop_latched_ && !laser_stop_latched_) s_ = S_DRIVE;
        }
        else if (it.go_cmd && !ir_stop_latched_ && !laser_stop_latched_)
        {
            s_ = S_DRIVE;   // 手动恢复行驶 (按住↑亮)
        }
        break;

    case S_STOP_SIGN:
        // 停车牌: 短暂减速 (到下限即保持, 不停车), 计时结束自动恢复正常行驶
        out_.brake_light = true;
        if (v_ > th_.stop_slow_to)
            v_ = std::max(th_.stop_slow_to, v_ - th_.stop_decel * dt);
        stop_slow_t_ -= dt;
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (stop_slow_t_ <= 0.0f) { s_ = S_DRIVE; }
        break;

    case S_ZEBRA:
        // 斑马线: 短暂减速 (同 stop 参数, 不停车), 计时结束自动恢复正常行驶
        out_.brake_light = true;
        if (v_ > th_.stop_slow_to)
            v_ = std::max(th_.stop_slow_to, v_ - th_.stop_decel * dt);
        stop_slow_t_ -= dt;
        if (danger_type_ == 1) { s_ = S_PED_BRAKE; }
        else if (danger_type_ == 2) { s_ = S_FCW_BRAKE; }
        else if (stop_slow_t_ <= 0.0f)
        {
            // 斑马线减速结束(起步)后按车道执行 左/直/右:
            //   无灯 (TL_UNKNOWN) 或 减速中已识别到绿灯 -> 直接分流;
            //   红/黄灯 -> 回 DRIVE, 由红绿灯停车逻辑停稳后绿灯再分流
            if (it.junc_cmd && (tl_confirmed_ == TL_GREEN || tl_confirmed_ == TL_UNKNOWN))
                enter_junction_by_lane();
            else
                s_ = S_DRIVE;
        }
        break;
    }

    // ---- 直接切车道的转向灯闪烁 ----
    //   变道执行中(灯闪)显示方向; 灯灭后回到 ↑ 正常行驶
    if (blink_t_ > 0.0f && blink_dir_ != 0)
    {
        blink_t_ -= dt;
        float elapsed = th_.turn_dur - blink_t_;
        out_.turn_sig[blink_dir_ - 1] = sinf(2.0f * 3.14159f * 1.5f * elapsed) > 0.0f;
        out_.turn_cmd = blink_dir_;      // 稳态转向命令(车端闪烁)
        if (blink_t_ > 0.0f && (out_.arrow == AR_STRAIGHT || out_.arrow == AR_NONE))
            out_.arrow = (blink_dir_ == 1) ? AR_LEFT : AR_RIGHT;   // 停车换道时也显示方向闪灯
    }

    // ---- 停车牌徽标: 检测中/减速中显示, 恢复行驶后短尾巴消失 ----
    if (p.stop_sign || s_ == S_STOP_SIGN) stop_ui_t_ = th_.stop_ui_tail_s;
    else if (stop_ui_t_ > 0.0f) stop_ui_t_ = std::max(0.0f, stop_ui_t_ - dt);
    out_.stop_ui = (p.stop_sign || s_ == S_STOP_SIGN || stop_ui_t_ > 0.0f);

    // ---- 斑马线: 直接用识别距离 (与障碍物框同机制: 原始检测直接映射, 不锚定不积分) ----
    //   检出保鲜在感知层 (SL_ZEBRA_TTL_MS); 已通过(<1.2m, 框底已到车下)不画;
    //   所有渲染处 (M2鸟瞰/M3右列/3D) 统一读 out_.zebra_dist
    out_.zebra = p.zebra_present && p.zebra_dist > 1.2f;
    out_.zebra_dist = out_.zebra ? p.zebra_dist : 0.0f;

    // ---- 超速报警 (播报优先级: 限速牌 > 前车; 低于行人/障碍物/闯红灯等危险报警) ----
    //   只做提示, 不改变任何动作/刹车; 限速牌值随 Output 透传给 HUD 常驻显示
    out_.speed_limit = p.speed_limit;
    if (p.speed_limit > 0 && v_ > (float)p.speed_limit + th_.over_tol)
    {
        if (over_cnt_ < 32767) over_cnt_++;
        if (over_cnt_ >= th_.over_confirm) over_alarm_ = true;
    }
    else
    {
        over_cnt_ = 0;
        over_alarm_ = false;
    }
    // 前车危险报警锁存: 跨状态保持 (触发后保持 ≥1.5s; 期间即使状态切到 S_DRIVE,
    //   横幅/红框/串口 alarm=4 也照发, 避免"前车危险"一瞬间消失)
    // 播报优先级(用户定): 限速牌(超速 AL_OVERTAKE) 优先于 前车(AL_FCW);
    //   红绿灯(闯红灯)/行人/障碍物等危险报警是直接通道, 不受影响
    if (over_alarm_ && out_.alarm == AL_FCW) out_.alarm = AL_OVERTAKE;
    if (out_.alarm == AL_NONE && over_alarm_) out_.alarm = AL_OVERTAKE;
    if (out_.alarm == AL_NONE && fcw_alarm_)  out_.alarm = AL_FCW;

    out_.state = s_;
    out_.speed = v_;
    out_.tl_cand = tl_cand_;         // 调试: 多帧确认过程可见 (raw -> cand 累积 -> 确认)
    out_.tl_cnt  = tl_cnt_;
    out_.tl_need = (int)(th_.tl_confirm_s * 100.0f);   // 0.01s 单位
    // 调试: 障碍物等级 (显示用, 与 danger_check 同阈值)
    out_.obs_level = obs_alarm_ ? 2
                   : ((p.obs_H > 0.02f && p.obs_bottom > th_.obs_slow_bottom) ? 1 : 0);
    out_.accel = (v_ - v0) / std::max(1e-4f, dt);   // 加速度 km/h/s (气流线条用, 原始值)
    // "加速中" UI 判定: 平滑 + 迟滞 (根因: 限速调节速率=8 与阈值 8.0 撞车, 浮点噪声致文字每帧闪烁)
    accel_s_ += (out_.accel - accel_s_) * (1.0f - expf(-dt / 0.30f));
    if (!accel_ui_) { if (accel_s_ > 12.0f) accel_ui_ = true; }
    else            { if (accel_s_ <  5.0f) accel_ui_ = false; }
    out_.accel_ui = accel_ui_;
    out_.stopped = (v_ <= 0.01f);
    out_.tl_color = tl_confirmed_;
    return out_;
}

} // namespace adas
