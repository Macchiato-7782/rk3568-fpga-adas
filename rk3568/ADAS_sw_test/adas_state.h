//==============================================================================
// adas_state.h : ADAS 决策层状态机 + 目标追踪（纯 C++ 逻辑，无 OpenCV/rknn/Qt 依赖）
//------------------------------------------------------------------------------
// 设计原则:
//  1. 意图(按键) 与 真实执行行为 分离: 箭头/LED 只显示规则校验后实际执行的动作
//     e.g. 实线时按左转 -> 车保持直行, 输出 ↑ + 实线禁变报警 (而不是 ←)
//  2. 危险判定基于 bbox 大小变化率(dHdt) + 车道区域, 而非绝对框高
//     - 框快速变大 = 逼近, 触发刹车; 框变小/不动 = 远离/静止, 报警解除
//     - 停车后 dHdt≈0, 自动转"停车等待", 不会持续报警
//  3. 红灯停车: 红灯 + 实线存在(或无车道线) -> 平滑减速 -> 停车
//     变绿 -> 刹车灯灭 -> 按 ↑ 恢复行驶 (箭头↑亮)
//  4. 所有阈值集中在 Thresh 结构体, 现场可调
//==============================================================================
#ifndef ADAS_STATE_H
#define ADAS_STATE_H

#include <vector>

namespace adas {

//------------------------------------------------------------------------------
// 基础枚举
//------------------------------------------------------------------------------
enum LaneType { LT_UNKNOWN = 0, LT_SOLID = 1, LT_DASHED = 2 };
enum TlColor  { TL_UNKNOWN = 0, TL_RED = 1, TL_GREEN = 2, TL_YELLOW = 3 };
enum Arrow    { AR_NONE = 0, AR_LEFT = 1, AR_STRAIGHT = 2, AR_RIGHT = 3 };
enum Alarm    { AL_NONE = 0, AL_RED_LIGHT_RUN = 1, AL_SOLID_LINE = 2,
                AL_PED = 3, AL_FCW = 4, AL_SIDE = 5, AL_OVERTAKE = 6, AL_OBS = 7 };

enum DrvState {
    S_INIT = 0,        // 启动
    S_DRIVE,           // 正常行驶 (箭头按车道: 1← 2↑ 3→)
    S_DECEL,           // 红灯减速中
    S_RED_STOP,        // 红灯停车等待 (刹车灯)
    S_SIGNAL_RUN,      // 红灯强制行驶 -> 闯红灯报警
    S_TURN_L,          // 左转/左变道执行中
    S_TURN_R,          // 右转/右变道执行中
    S_BLOCKED,         // 实线拒绝变道 (保持直行+报警)
    S_SIDE_WARN,       // 侧方有车拒绝变道 (保持直行+告警)
    S_PED_BRAKE,       // 行人危险急刹
    S_FCW_BRAKE,       // 前车过近减速/急刹
    S_STOP,            // 停车等待 (刹车灯灭, 等 ↑ 恢复)
    S_STOP_SIGN,       // 停车牌: 短暂减速(不停车)后自动恢复
    S_ZEBRA,           // 斑马线: 短暂减速(同停车牌参数, 触发距离更近)后自动恢复
    S_JUNC_L,          // 路口左转执行中 (绿灯分流: 车道1; 决策帧 state=14, 区别于变道 5/6)
    S_JUNC_R,          // 路口右转执行中 (绿灯分流: 车道3; 决策帧 state=15)
    S_JUNC_S           // 路口直行执行中 (绿灯分流: 车道2; 决策帧 state=16)
};

const char* state_name(DrvState s);
const char* alarm_text(int alarm);   // 中文告警文本 (渲染层用)

//------------------------------------------------------------------------------
// 感知输入 (由感知层每帧汇总后传入)
//------------------------------------------------------------------------------
struct Percept {
    int  tl_color = TL_UNKNOWN;                       // 红绿灯颜色 (感知层已判)
    bool tl_seen = false;                             // 本帧检出红绿灯框 (与画面"实线"一致; 用于禁变道)
    int  lane_type[2] = { LT_UNKNOWN, LT_UNKNOWN };   // 自车 左/右 边界线虚实
    bool has_lanes = false;                           // 是否检出车道线
    bool zebra_present = false;                       // 斑马线检出 (预留接口)
    float zebra_dist = -1.0f;                         // 斑马线估计距离 (米; <0=未知)
    // 障碍物 (锥桶/水马): 前车同构纯画面量 (不用车速/米制; 感知层已筛自车道带并追踪)
    float obs_bottom = 0.0f;                          // 框底 (归一化 y; 0=无目标)
    float obs_H      = 0.0f;                          // 框高 (归一化)
    float obs_dhdt   = 0.0f;                          // 框高变化率 (/秒; 追踪器按真实间隔算)

    // 危险目标 (感知层用 TargetTracker 追踪后填入)
    float front_dhdt = 0.0f;    // 本车道最近车辆: 框高变化率 (画面高占比/秒)
    float front_H    = 0.0f;    // 该车框高 (归一化)
    float front_bottom = 0.0f;  // 该车框底 y (归一化, 近=大)
    bool  front_intrude = false; // 侵占自车道: 框边缘穿入车道带 >=20% 框宽 (侧侵也判)
    bool  front_strict  = false; // 框中心在严格本车道带内 (close_hard 兜底限此)
    bool  front_inlane  = false; // 框中心在自车道带"内缩 0.1"内 (前车危险判定空间闸)
    float front_deep    = 0.0f;  // 框宽在自车道带内的比例 (深侵占判定用)
    float front_band_ov = 0.0f;  // 框与决策带的重叠 / 带宽 (前车过近侵占量度, >=6% 算碰带)
    float ped_dhdt   = 0.0f;    // 危险行人: 框高变化率
    float ped_H      = 0.0f;    // 行人框高 (归一化)
    float ped_bottom = 0.0f;    // 行人框底 y (归一化)
    bool  ped_strict = false;   // 行人中心在自车道带内 (±0.1 车道宽)
    bool  side_veh[2] = { false, false };  // 左/右邻车道有车 (底部深度足够)

    // 限速牌 (感知层锁存后填入; 0=未知/无牌; km/h)
    //   板端: yolo11n_pl.rknn 检出 pl* 类别 -> SpeedLatch 锁存 -> 此处
    //   sim : 直接按时间线注入
    int   speed_limit = 0;

    // 停车牌 (STOP): 本帧检出 (感知层已做 conf/尺寸筛选)
    bool  stop_sign = false;

    // 激光测距兜底 (M0 上行; 视觉未认出行人/障碍时, <=0.40m 进障碍物通道)
    bool  laser_obs = false;
    // 激光变道窗口: 0.25m < d <= 0.40m (<=0.25m 只停车)
    bool  laser_evade = false;
    // 激光已明显移开: 有效距离 > 0.40m (用于解除 <=0.20m 的停车锁存)
    bool  laser_clear = false;
    // 红外 (任一侧) 有效: 连续确认 3s -> 停车, 直到红外消失 (仅 M3 3D 注入)
    bool  ir_active = false;
};

//------------------------------------------------------------------------------
// 驾驶员意图 (键盘输入 = 申请, 不是执行)
//------------------------------------------------------------------------------
struct Intent {
    int  lane_req = 0;    // 1/2/3: 路口直接切换车道 (测试条件1), 0=无
    int  turn_req = 0;    // 1=左 2=右: 转向申请 (走虚实线校验, 测试条件2), 0=无
    bool go_cmd   = false;  // ↑: 行驶/加速
    bool stop_cmd = false;  // 空格: 停止/刹车
    bool reset_cmd = false; // R: 一键归正常 (回行驶, 清报警/停车, 车道回中道)
    bool accel_cmd = false; // Shift(按住): 模拟油门加速 (可超过限速 -> 超速报警)
    bool auto_lane_cmd = false; // 3D(NZP): 报警后自动避让变道 (先报警后变道); M3 不自动 (M3=设初始道路+红绿灯分流)
    bool junc_cmd = false;      // M3/3D: 绿灯停稳后按车道分流 (车道1左转/3右转); false=M2老行为(绿灯直行)
};

//------------------------------------------------------------------------------
// 输出: 真实执行行为 + 报警 (箭头/虚拟LED 同源驱动)
//------------------------------------------------------------------------------
struct Output {
    DrvState state = S_INIT;
    int  arrow = AR_NONE;            // 真实行为指示: ←/↑/→
    int  alarm = AL_NONE;            // 报警通道 (独立于行为)
    bool brake_light = false;        // 刹车灯
    bool turn_sig[2] = { false, false };  // 左/右转向灯 (闪烁)
    int  turn_cmd = 0;               // 转向命令: 0=无 1=左 2=右 (稳态, 供车端自行闪烁)
    int  ego_lane = 2;               // 当前车道 1..3
    float speed = 0.0f;              // 模拟速度 km/h
    bool stopped = true;
    int  tl_color = TL_UNKNOWN;      // 当前确认的红绿灯颜色 (HUD 徽标用)
    int  tl_cand = TL_UNKNOWN;       // 调试: 候选颜色 (多帧确认中)
    int  tl_cnt = 0;                 // 调试: 候选已持续帧数 (满 tl_need 才切换确认色)
    int  tl_need = 5;                // 调试: 确认所需帧数 (tl_filter 透传)
    int  obs_level = 0;              // 调试: 障碍物等级 0=远 1=点刹 2=报警
    int  speed_limit = 0;            // 当前限速牌值 (0=无; HUD 常驻图标用)
    bool stop_ui = false;            // 停车牌徽标显示位 (识别到~减速结束恢复后消失)
    bool zebra = false;              // 斑马线: 已检出且尚未通过 (各视图画条纹带)
    float zebra_dist = 0.0f;         // 斑马线当前距离 (米, 随行驶距离逼近, 通过后消失)
    float accel = 0.0f;              // 当前加速度 (km/h/s, 正=加速; 气流线条用, 原始值)
    bool  accel_ui = false;          // "加速中" UI 标志 (平滑+迟滞, 防阈值抖动闪烁)
    bool side_l = false;             // 左/右邻道有车 (各视图侧方标红用)
    bool side_r = false;
    bool rear_close = false;         // 后方车辆过近 (M3 后视; 各视图后方标红用)
    bool obs_danger = false;         // 障碍物危险通道进行中(确认窗口/报警保持): 语音端据此抑制"前车过近"误播
    // ---- 激光测距 + 左右红外 (用户定; M3 3D 感知圈/三面墙) ----
    float laser_dist = -1.0f;        // 激光测距 (米; <0 = 无效/未接)
    bool  laser_ok = false;          // 本帧激光有效
    bool  ir_side[2] = { false, false };  // 左/右红外 (延迟确认后的有效状态)
};

//------------------------------------------------------------------------------
// 可调阈值 (现场根据视频微调)
//------------------------------------------------------------------------------
struct Thresh {
    // 危险判定: bbox 高变化率 (画面高占比/秒) + 框底接近度 + TTC 代理
    // 危险判定: 两级
    //   一级"前车过近"(刹车不报警): 在车道带内 + 够近 + 明显变大
    //   二级"碰撞"(报警+刹车): 深侵占(框>=1/3 宽在带内) + 够近 + 强逼近, 且持续确认
    float fcw_decel  = 0.03f;   // 一级: 前车减速阈值 (接近刹车)
    float fcw_hard   = 0.06f;   // (保留)
    float ttc_decel  = 2.5f;    // 一级: TTC<该值(秒) -> 接近刹车
    float ttc_hard   = 1.5f;    // (保留)
    float ttc_min_dhdt = 0.02f; // TTC 有效所需最小 dHdt (噪声不算)
    float deep_frac  = 0.33f;   // (保留) 深侵占比例
    int   fcw_confirm_frames = 8; // 碰撞需持续帧数 (中间短暂丢帧衰减不清零) [6->8: 用户定]
    int   fcw_alarm_hold_frames = 45; // 碰撞报警保持帧数 (特征消失后 ≥1.5s 内仍报警/串口继续发 4; 防"一瞬间消失")
    float coll_H     = 0.18f;   // 碰撞特征: 框高 >
    float coll_rate  = 0.20f;   // 碰撞特征: 变率 > (画面高占比/秒)  [0.8 -> 0.18 -> 0.20: 用户定]
    float coll_min_bottom = 0.60f; // 危险级距离闸: 框底 >= 该值 才计碰撞特征 (中距离接近不报警, 应属"过近")
    int   coll_window = 8;      // 碰撞特征窗口: H 与 变率 允许不同帧, 窗口内先后命中

    // 障碍物 (锥桶/水马): 前车同构, 报警只认"跟踪特征"(真的在逼近), 阈值按锥桶尺寸折算
    float obs_slow_bottom  = 0.55f; // 显示标红门槛: 框底 > 该值 -> 标红(常亮) / 刹车保持 (不做减速)
    float obs_close_bottom = 0.90f; // 极近兜底(报警): 框底 > 该值 (很贴近画面底部) -> 报警+急刹
    float obs_keep_bottom  = 0.90f; // 停稳保持(报警): 车停稳后 框底 > 该值 -> 保持报警 (90%: 用户定)
    float obs_coll_H       = 0.10f; // 报警级(碰撞特征): 框高 > 该值 (约为前车 0.18 折算到锥桶尺寸) ...
    float obs_coll_rate    = 0.25f; //   ... 且 框高变化率 > 该值 (/秒), 窗口内允许不同帧先后命中 (放宽: 0.5->0.25)
    int   obs_coll_window  = 6;     // 碰撞特征窗口帧数
    int   obs_confirm_frames = 4;   // 报警级连续确认帧数
    int   obs_alarm_hold_frames = 15; // 报警保持帧数 (特征消失后 ~0.5s 内仍报警)
    float obs_gone_confirm_s = 1.5f;  // 刹停后自动恢复: 障碍物消失/离开车道带需持续该秒数 (防漏检误恢复)
    float ped_brake  = 0.03f;   // 行人急刹阈值 (宽松, 靠持续确认排除干扰)
    int   ped_confirm_frames = 4; // 行人持续确认帧数 (衰减容错)
    float ped_gone_confirm_s = 1.0f; // 行人刹停后自动恢复: 行人消失需持续该秒数
    float ir_confirm_s = 2.0f;       // 红外任一侧连续确认该秒数 -> 触发停车
    float ir_release_s = 0.5f;       // 红外消失持续该秒数 -> 解除停车
    float laser_release_s = 0.5f;    // 激光 <=0.25m 停车后: >0.40m 持续该秒数才解除锁存
    float lane_evt_timeout = 12.0f;  // 变道等待 M0 0x82 的超时 (超过视为异常)
    float release    = 0.006f;  // 解除阈值 (目标静止/远离即解除)
    float near_bottom = 0.55f;  // 框底接近门槛 (>= 才参与危险判定)
    float ped_near_bottom = 0.70f; // 行人过近: 框底 >= 该值 才判过近急刹 (70%: 用户定)
    float close_bottom = 0.90f; // 前车过近: 框底 >= 该值 (贴脸) -> 刹停 (90%: 用户定)
    float close_H      = 0.20f; // 前车过近: 框高必须 > 该值 (小框不算贴脸)
    float fcw_band_ov  = 0.06f; // 前车过近: 框与决策带重叠/带宽 >= 该值 (一定程度侵占/碰边界)
    int   enter_frames = 1;     // 进入危险需连续帧数 (1=一瞬间即触发)
    int   exit_frames  = 5;     // 解除危险需连续帧数 (滞回)
    int   brake_hold_frames = 20; // 危险刹车持有帧数 (~0.67s@30fps, 防闪烁; 目标远离立即取消)
    int   tl_filter    = 5;     // (旧) 帧数制确认, 已被滑窗投票取代, 保留兼容
    int   tl_unk_timeout_frames = 15;  // (旧) 帧数制丢失超时, 已被 tl_lost_s 取代
    float tl_confirm_s = 0.18f; // 滑窗投票: 1.2s 窗口内同色累计 >= 该秒数 -> 确认 (灵敏档, ≈5-6帧@30fps)
    float tl_lost_s    = 5.0f;  // 锁存: 连续无灯观察 >= 该秒数 -> 回 UNKNOWN
    float red_lost_resume_s = 1.0f;    // 红灯信号丢失后冷却时长(秒): 超时仍无灯 -> 恢复行驶
    int   stop_confirm_frames = 15;  // 红/黄连续确认满该帧数才真正刹停 (误识别只缓行不停死)
    float blocked_alarm_t = 2.0f;  // 实线拒变报警持续
    float side_alarm_t    = 3.0f;  // 侧方告警持续
    float turn_dur        = 3.0f;  // 变道过渡总时长 (打灯开始 -> 变道完成, 灯继续闪; 3.0s 便于演示)
    float turn_move_at    = 0.3f;  // 起移时刻: 打灯后该时刻开始横移(与打灯重叠), 到 turn_dur 结束
    float junc_turn_dur   = 10.0f; // 路口左/右转 (state=14/15) 打灯+动作保持时长 (用户定 10s)

    // 速度模拟
    float cruise = 40.0f;        // 巡航速度 km/h
    float vmax   = 60.0f;
    float accel  = 25.0f;        // 加速 km/h/s
    float decel_light = 30.0f;   // 红灯/黄灯平滑减速
    float decel_brake = 50.0f;   // 急刹
    float creep  = 10.0f;        // 无实线时红灯低速缓行速度 (方案B)

    // 限速牌 / 超速 (第二模型: yolo11n_pl)
    //   未识别到限速牌: 速度逻辑与以前完全一致 (巡航 cruise)
    //   识别到: 目标 = 限速 - limit_margin; 提升慢(少提升) / 回落快(多减低)
    float vmax_throttle = 130.0f;  // Shift 模拟油门上限 (需能超过 120 限速牌)
    float limit_margin  = 3.0f;    // 识别到限速牌后目标 = 限速 - 该值
    float rate_up       = 8.0f;    // 向限速目标提升速率 (少提升: 慢)
    float rate_down     = 20.0f;   // 向限速目标回落速率 (多减低: 快)
    float over_tol      = 2.0f;    // 超速容差: 速度 > 限速+该值 才判超速
    int   over_confirm  = 5;       // 超速连续确认帧数

    // 停车牌 (STOP): 短暂减速, 不停车, 之后自动恢复正常行驶
    float stop_slow_to   = 15.0f;  // 减速下限 km/h (不停车)
    float stop_decel     = 25.0f;  // 减速速率 km/h/s
    float stop_slow_dur  = 1.6f;   // 减速状态持续时间 (秒)
    float stop_ui_tail_s = 0.8f;   // 恢复行驶后徽标再停留时间 (秒)

    // 斑马线: 同 stop 参数减速, 但"接近框底"才动作 (米; 约= 框底到画面 ~90% 处)
    float zebra_near     = 2.5f;   // 斑马线距离 < 该值才触发减速 (识别到即播报, 很近了才刹车)

    // 自主避让变道 (3D; Intent.auto_lane_cmd 开启时): 报警/提示确认后延迟执行 + 冷却
    //   (旧"提前量"门槛 0.78/0.62 已废除: 现在等报警 -> "先报警, 后变道")
    float auto_lane_front_bottom = 0.78f;  // (旧) 前车提前量门槛 - 未使用
    float auto_lane_front_H      = 0.15f;  // (旧) - 未使用
    float auto_lane_obs_bottom   = 0.62f;  // (旧) - 未使用
    float auto_lane_cooldown     = 3.0f;   // 两次自主变道最小间隔 (秒)
    float auto_lane_delay        = 0.0f;   // 报警/提示确认后延迟多久执行变道 (秒; 0=触发后立即变道)
    float evade_arm_dur     = 1.5f;  // 3D: 避让意图锁存 (秒; 报警掉线/闪断不撤销, 给变道留窗口)
    float stop_evade_delay  = 1.0f;  // 3D: 障碍物刹停后, 重新起步绕行前的等待 (秒)

    // 停车灯规则 (红/黄灯确认满 stop_confirm_frames 即刹停; 不再要求实线/无车道线)
};

//------------------------------------------------------------------------------
// 红绿灯按车道选灯 (纯逻辑, 可单测)
//  输入: 同一帧所有已 HSV 判色的红绿灯框 (像素坐标), 当前模拟车道 1..3,
//        自车横向中心 x (px, 用于车道2"最近灯"), 未知可传 -1
//  规则: 同一水平带(cy 差 < 40px)聚类 -> 取灯数最多带 -> 带内按 x 排序
//        lane1=最左灯  lane3=最右灯  lane2=中间灯 (灯 <3 个时回退"距 self_cx 最近")
//  返回: TL_UNKNOWN/TL_RED/TL_GREEN/TL_YELLOW; out_idx 可选回传被选中灯下标
//------------------------------------------------------------------------------
struct TlBox {
    float cx = 0, cy = 0;   // 灯框中心 (px)
    int   tl_state = 0;     // HSV: 0未知 1红 2绿 3黄
    int   nr = 0, ng = 0, ny = 0;   // HSV 像素计数 (调试 HUD 用)
    float conf = 0.0f;
};
int select_tl_color(const std::vector<TlBox>& boxes, int ego_lane,
                    float self_cx = -1.0f, int* out_idx = nullptr);

//------------------------------------------------------------------------------
// 自主变道决策 (纯函数, 可单测; M3/3D):
//   自车道前方有车辆(够近/逼近) 或 障碍物(够近) -> 按邻道合法性选方向:
//   目标邻道需 非实线 + 无侧方车; 两侧都可行 -> 优先向右 (最右道则向左); 都不可行 -> 0
//   返回: 0=不变道 1=向左变道 2=向右变道
//------------------------------------------------------------------------------
int auto_lane_change_dir(const Percept& p, int ego_lane, const Thresh& th, bool obs_alarm_now);

//------------------------------------------------------------------------------
// 红绿灯 2/4 水平闸 (纯函数, 可单测): 只认框中心在画面水平中间 2/4 的灯
//   防路侧红色物体/邻道灯被当成自车红绿灯 (框中心 x 需在 [0.25W, 0.75W])
//------------------------------------------------------------------------------
bool tl_cx_ok(float cx, float img_w);

//------------------------------------------------------------------------------
// 同一物体判定 (融合抑制用, 纯函数, 可单测):
//   锥桶/水马已检出时, 与该框重叠的 COCO 框 (人/车...) 判为同一物体 -> 丢弃
//   规则: IoU > 0.3, 或 (小框被覆盖 > 60% 且 两框尺度相近 < 5 倍面积)
//   (后者防"大框套小框"误删: 锥桶后面的真车尺度远大于锥桶, 不会被删)
//------------------------------------------------------------------------------
struct BoxI { int x = 0, y = 0, w = 0, h = 0; };
bool boxes_same_object(const BoxI& a, const BoxI& b);

//------------------------------------------------------------------------------
// 规划路线辅助 (纯函数, 可单测; 单位: 地图 px)
//  route_avoid_side: 选绕行方向 (-1=向左绕, +1=向右绕, 0=绕不过->路线截断)
//    障碍中心 bcx / 半宽 bhw; 走廊 [cor_l, cor_r]; 车半宽 car_half; 安全余量 clear;
//    l_ok/r_ok = 该侧可借道(非实线 且 无障碍/无车)
//    out_x 可选: 绕行时路线应走的横向目标位置
//    就近偏右: 左右空隙相近时偏向右 (防居中障碍时方向抖)
//  route_offset_demand: 行 y 处因绕开某障碍所需的横向偏移 (cos 窗口: 障碍行满幅, 窗口外 0)
//------------------------------------------------------------------------------
int route_avoid_side(float block_cx, float block_hw, float cor_l, float cor_r,
                     float car_half, float clear, bool l_ok, bool r_ok, float* out_x);
float route_offset_demand(float y, float y_block, float target_off, float w);

//------------------------------------------------------------------------------
// 障碍物纳入判定 (纯函数, 可单测; 参数全部为"像素"单位, 严禁与归一化值混用):
//   够大(框高 >= 3%画面高) + 框中心在自车道带[band_l_px, band_r_px]内 + 未到车下(框底 <= 93%画面高)
//   历史教训: 曾把像素 cx 与归一化 bn_l/bn_r 比较 -> 恒判"不在带内" -> 障碍物永不预警
//------------------------------------------------------------------------------
bool obs_admit_px(float cx_px, float bot_px, float h_px,
                  float img_h, float band_l_px, float band_r_px);

//------------------------------------------------------------------------------
// 车道带解析 (危险判定用): 车道拟合靠谱则用之, 否则回退中央 1/3
//   fit_xl/fit_xr: 车道线底部 x (px, 无车道线可传 0/0)
//   返回 xl/xr (px) 与 lane_based (true=车道拟合 false=中央兜底)
//------------------------------------------------------------------------------
void resolve_lane_band(float fit_xl, float fit_xr, float img_w,
                       float& xl, float& xr, bool& lane_based);

// 框(归一化)相对车道带(归一化)的侵占/严格判定
//   bx0/bx1/bw: 框左/右缘/框宽; nl/nr/nlw: 带左/右/带宽
//   侵占: 中心在带内(严格) 或 框骑跨左右线且穿入>=20%框宽; 严格: 中心在带内
void classify_band(float bx0, float bx1, float bw,
                   float nl, float nr, float nlw,
                   bool& intrude, bool& strict);

//------------------------------------------------------------------------------
// 车道区段判定 (俯视图车道模型, 前车/侧方/行人/地图共用)
//   vx[4]: 4 条车道线在目标 y 处的 x (0左外 1左内 2右内 3右外; 缺失传 -1)
//   返回 zone: 0=左外围 1=左车道 2=自车道(车道线内) 3=右车道 4=右外围
//   out_t: 可选, 车道内横向比例 0..1
//------------------------------------------------------------------------------
int lane_zone_of(const float vx[4], float cx, float img_w, float* out_t = nullptr);

//------------------------------------------------------------------------------
// COCO/ADAS 类别 -> 3D 追车视图形体 (纯函数, 可单测)
//   coco: COCO 类号 (-1=未知/模拟数据) ; cat: ADAS 类别 ; w/img_w: 框宽与画面宽
//   返回 kind: 0=轿车 1=公交/卡车 2=自行车 3=行人 4=障碍/牌 5=摩托车 ; -1=不画
//------------------------------------------------------------------------------
int sprite_kind_of(int coco, int cat, float w, float img_w);

//------------------------------------------------------------------------------
// TargetTracker: 单类目标追踪, 依据框高变化率(dHdt)判定接近/远离
//  输入: 每帧该类的所有目标框 (归一化 x,y,w,h), dt 秒
//  输出: 最危险目标(底部最靠下)的 dHdt 与 H
//  dHdt 用"距上次见到的时间差"计算 (丢帧重见按真实间隔, 不再归零)
//------------------------------------------------------------------------------
class TargetTracker {
public:
    void reset();
    void update(const std::vector<float>& rects, float dt);
    bool hasTarget() const { return has_; }
    int  miss_out_tol = 0;   // 输出容忍: 丢帧 <= 该值仍输出(位置冻结); 0=旧行为(丢1帧即无目标)
    float dHdt() const { return dhdt_; }
    float H() const { return H_; }
    float bottom() const { return bottom_; }   // 最危险目标框底 y (归一化)
    float x() const { return x_; }             // 最危险目标框 (归一化)
    float y() const { return y_; }
    float w() const { return w_; }
    float h() const { return H_; }
    bool retreating() const { return retreat_; }   // 框在变小 = 远离

private:
    struct Trk {
        float x = 0, y = 0, w = 0, h = 0;
        float hema = 0;      // 框高 EMA
        float hema_prev = 0;
        float rate = 0;      // 该目标 dHdt (按真实间隔)
        float age_last = -1; // 上次匹配时刻
        int   miss = 0;
    };
    std::vector<Trk> trk_;
    float age_ = 0.0f;       // 累积时间
    float dhdt_ = 0.0f, H_ = 0.0f, bottom_ = 0.0f;
    float x_ = 0.0f, y_ = 0.0f, w_ = 0.0f;
    bool has_ = false;
    bool retreat_ = false;
};

//------------------------------------------------------------------------------
// SpeedLatch: 限速牌锁存 (纯逻辑, 可单测)
//   感知层每次"限速推理"喂入一个候选值 (0=本次无有效检出):
//     - 连续 need 次同值 -> 更新/刷新锁存值
//     - 丢帧容忍: 中间的空帧(无检出)不计数也不清零 (60,空,60 仍算确认)
//     - 出现不同值才重新计数 (防 pl60/pl50 误检来回跳)
//     - ttl_s 内无任何刷新 -> 锁存值清除 (牌子早开过去了, 不能一直挂着)
//   锁存值 -> Percept.speed_limit -> 状态机比较车速 -> 超速报警
//------------------------------------------------------------------------------
struct SpeedLatch {
    int   value = 0;       // 锁存限速值 km/h (0=无)
    int   cand  = 0;       // 候选值
    int   cnt   = 0;       // 候选命中次数 (空帧不清零)
    int   need  = 2;       // 命中几次才确认
    float ttl_s = 60.0f;   // 无刷新保持时间 (秒; <=0 表示不过期)
    float age   = 0.0f;    // 距上次刷新时间

    void reset() { value = 0; cand = 0; cnt = 0; age = 0.0f; }

    // 每帧调用 (UI 线程, 计时用)
    void tick(float dt)
    {
        if (value <= 0) return;
        age += dt;
        if (ttl_s > 0.0f && age > ttl_s) { value = 0; cand = 0; cnt = 0; age = 0.0f; }
    }

    // 每次限速推理调用一次 (v=本次候选值, 0=无检出)
    // 返回 true: 锁存值发生变化 (识别到新牌子)
    bool feed(int v)
    {
        if (v <= 0) return false;           // 丢帧: 不计数也不清零
        if (v == cand) cnt++;
        else { cand = v; cnt = 1; }         // 不同值: 重新计数
        if (cnt >= need)
        {
            bool changed = (value != v);
            value = v;
            age = 0.0f;                 // 同值重复确认也刷新 TTL (牌子还在视野里)
            return changed;
        }
        return false;
    }
};

//------------------------------------------------------------------------------
// 危险高亮判定 (纯逻辑, 四处视图共用; 规则与 M2 座舱地图一致)
//   报警级(闪红): AL_FCW -> 前方最近车 ; AL_PED -> 前方最近行人
//   点刹级(常亮): S_FCW_BRAKE 且未到报警 (前车过近/贴脸兜底) -> 自车道最近车
//   侧方  (常亮): side_l / side_r -> 对应侧最近够近的车 (无需打灯, 与M2一致)
//   后方  (闪红): rear_close -> 后方最近车
//   其它目标: 正常色
//------------------------------------------------------------------------------
struct DangerMark {
    int  cat    = -1;      // 前方主危险类别 (0=机动车 2=行人; -1=无)
    int  level  = 0;       // 0=无 1=常亮红(点刹) 2=闪红(报警)
    bool inlane_only = false;   // 仅自车道内的目标 (点刹级)
    bool side_l = false;   // 左侧来车标红
    bool side_r = false;   // 右侧来车标红
    bool rear   = false;   // 后方过近标红 (闪)
};
DangerMark danger_mark_of(int alarm, int st, bool side_l, bool side_r, bool rear_close);

//------------------------------------------------------------------------------
// StateMachine: 决策层状态机
//------------------------------------------------------------------------------
class StateMachine {
public:
    StateMachine();

    void reset();

    // 每帧调用一次: dt 秒, 感知 + 意图 -> 输出
    Output tick(float dt, const Percept& p, const Intent& it);

    // M0 0x82 事件: event=1 变道 / 2 路口; result 0..3; lane_after 0..3
    void on_lane_event(int event, int result, int lane_after);

    Thresh& thresh() { return th_; }
    const Thresh& thresh() const { return th_; }
    DrvState state() const { return s_; }
    float timeSec() const { return t_; }

private:
    void apply_speed(float dt, float target, float rate);
    int  danger_check(const Percept& p);   // 0=无 1=行人 2=前车
    bool red_stop_cond(const Percept& p);  // 红灯+实线→减速
    void enter_junction_by_lane();         // 按当前车道进路口分流 (14/15/16)

    DrvState s_ = S_INIT;
    Output out_;
    Thresh th_;
    float v_ = 0.0f;       // 模拟速度
    float t_ = 0.0f;       // 总时间 (闪烁相位/动画)
    int   stop_reason_ = 0;  // 0=手动 1=红灯 2=行人/前车

    // 危险防抖
    int   danger_type_ = 0;
    int   enter_cnt_ = 0;
    int   exit_cnt_ = 0;
    int   brake_hold_ = 0;   // 危险刹车持有帧计数 (防闪烁短暂刹车)
    int   fcw_enter_ = 0;    // 前车碰撞持续帧计数 (衰减式)
    bool  fcw_alarm_ = false;// 前车碰撞报警位 (碰撞确认后为真; 贴脸兜底只点刹不报)
    int   fcw_alarm_hold_ = 0; // 碰撞报警保持计数 (特征消失后延时解除)
    int   h_big_age_ = 9999; // 距上次 框高>0.18 的帧数 (碰撞特征窗口)
    int   rate_hi_age_ = 9999; // 距上次 变率>0.8 的帧数 (碰撞特征窗口)
    int   stop_src_ = 0;     // 停车来源: 0=手动 1=行人 2=前车 (用于自动恢复)
    int   tl_confirmed_ = TL_UNKNOWN;
    int   tl_cand_ = TL_UNKNOWN;
    int   tl_cnt_ = 0;
    int   tl_unk_ = 0;      // 连续未知时长(ms)
    // 红绿灯滑窗投票: 2s 窗口 = 40×50ms 槽 (各色累计观察时长)
    float tl_slot_r_[40] = {};
    float tl_slot_g_[40] = {};
    float tl_slot_y_[40] = {};
    float tl_clock_ = 0.0f; // 累计时间轴(秒)
    int   stop_confirm_cnt_ = 0;  // DECEL 中红/黄连续确认帧数 (停稳闸)

    // 超速 (限速牌)
    int   over_cnt_ = 0;    // 连续超速帧计数
    bool  over_alarm_ = false;

    // 停车牌 (STOP)
    float stop_slow_t_ = 0.0f;   // 减速状态剩余时间
    float stop_ui_t_ = 0.0f;     // 徽标尾巴计时
    float stop_cool_t_ = 0.0f;   // 触发冷却 (防检测抖动反复减速)
    bool  stop_prev_ = false;    // 上一帧检测 (上升沿用)

    // 报警/变道计时
    float alarm_t_ = 0.0f;
    float turn_t_ = 0.0f;
    int   turn_dir_ = 0;   // 1=左 2=右
    bool  turn_moved_ = false; // 本次变道是否已起移(0.3s 时翻车道, 只翻一次)
    int   blink_dir_ = 0;  // 直接切车道的短暂转向灯
    float blink_t_ = 0.0f;

    // 斑马线 (直接用识别距离: 感知层保鲜 + 状态机透传, 不锚定不积分)
    float zebra_cool_t_ = 0.0f;   // 斑马线减速冷却 (防重复触发)
    float lane_chg_cool_t_ = 0.0f; // 自主变道冷却 (两次变道间最小间隔)
    float evade_t_ = 0.0f;         // 避让计时 (障碍物报警确认/前车贴脸后累计; 达 auto_lane_delay 执行变道)
    float evade_arm_t_ = 0.0f;     // 3D 避让意图锁存 (报警确认后一段时间内闪断/掉线不取消)
    float stop_evade_t_ = 0.0f;    // 3D 障碍物刹停后重新起步绕行的等待计时
    // ---- 路口分流一次性闩锁: 同一段绿灯只分流一次, 防止 10s 结束后 S_DRIVE 立即重复进 JUNC ----
    bool  junc_green_done_ = false;
    // ---- M0 0x82 事件: 变道/路口的完成反馈 ----
    bool  lane_ev_pending_ = false; // 变道已发出, 等待 0x82
    int   lane_ev_dir_ = 0;         // 1=左 2=右
    int   lane_ev_start_ = 0;       // 变道前车道 (CANCEL/LINKLOSS 回退)
    float lane_ev_t_ = 0.0f;        // 等待超时计时 (仅变道执行中累计)
    float ir_hold_t_ = 0.0f;       // 红外连续有效计时 (3s 触发)
    float ir_clear_t_ = 0.0f;      // 红外消失确认计时 (解除)
    bool  ir_stop_latched_ = false; // 红外 3s 已确认: 停车保持到红外消失
    bool  laser_stop_latched_ = false; // 激光 <=0.25m 停过: 保持到 >0.40m 持续 0.5s
    float laser_clear_t_ = 0.0f;       // 激光 >0.40m 确认计时
    bool  evade_turn_ = false;     // 当前变道为"自主避让": 期间危险不弹回刹车, 让避让执行完
    float red_lost_t_ = 0.0f;     // 红灯信号丢失冷却计时 (S_RED_STOP 用)
    bool  obs_alarm_ = false;     // 障碍物刹停级报警来源 (报警文案用 AL_OBS)
    float accel_s_ = 0.0f;        // 平滑加速度 (UI "加速中" 判定)
    bool  accel_ui_ = false;      // "加速中" 迟滞标志
    int   obs_enter_ = 0;         // 障碍物报警级确认计数 (衰减式)
    int   obs_alarm_hold_ = 0;    // 障碍物报警保持计数
    int   obs_h_age_ = 9999;      // 障碍物碰撞特征: 框高命中龄期
    int   obs_r_age_ = 9999;      // 障碍物碰撞特征: 变率命中龄期
    float obs_gone_t_ = 0.0f;     // 刹停后障碍物消失计时 (防漏检误恢复)
    float ped_gone_t_ = 0.0f;     // 刹停后行人消失计时 (1s 后自动恢复)
};

} // namespace adas

#endif // ADAS_STATE_H
