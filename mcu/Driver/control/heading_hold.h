/**
 * @file    heading_hold.h
 * @brief   航向保持(角度环) —— 用陀螺 yaw 把车"掰回"目标航向
 *
 * @details 问题一: Task1/2 的变道是**开环按时间分阶段**的(转向 → 平移 → 回转 → 直行),
 *          转弯角度全靠时长凑, 两轮/地面稍有不一致就留下几度~十几度航向残差。
 *          问题二: 左右轮实际转速不一致(起步尤其明显), 车会持续偏航, 越走越斜。
 *          做法: 用陀螺 yaw 做**角度环** —— 航向误差 → 左右轮差速修正。
 *
 * ── 控制律 ──
 *      修正量 = Kp·(目标 − yaw) + ∫ Ki·(目标 − yaw) dt      (限幅 ±YAW_HOLD_MAX_RPM)
 *   P 负责把车拉回目标; I 很小, 负责把"左右轮速不一致/地面不均"这类**恒定扰动**
 *   造成的稳态角度偏差学掉 —— 只有 P 时, 恒定扰动会让车稳定在"偏一点点"的角度上。
 *
 * ── 两个使用场景 ──
 *   A) ADAS 全程保持上电角度(用户 2026-10-10 要求):
 *      目标 = **上电时的角度**, 每次下发速度都叠加修正 → 全程朝上电方向走;
 *      起步时左右轮不同速造成的偏航也一并被吃掉。走 heading_hold_adas_correction()。
 *      (变道动作期间由 Task1/2 的阶段逻辑接管, 见 B)
 *   B) 变道动作(Task1/2)按阶段修正:
 *      阶段1 转向入弯  : 不修正(开环)
 *      阶段2 斜向平移  : **不修正**(用户指定保持开环)
 *      阶段3 回转      : 修正, 目标 = 变道前的航向; 差速按误差"收油"防止冲过头
 *      阶段4 回正后直行: 修正, 目标 = 变道前的航向; 航向对准后才收尾停车
 *
 * ── 符号约定 ──
 *   yaw: 逆时针(从车顶看, 车头向左)为正 (MPU 正贴时成立)。
 *   修正量: >0 表示"需要左转"(左轮减速 / 右轮加速)。
 *   若实测越修越歪 → 把 YAW_HOLD_SIGN 改成 -1 (说明 MPU 贴反或左右标定相反)。
 *   自检: 把车头向左拧 90°, 看串口 YAW 是否为正; 再跑一次看是否变直。
 */
#ifndef HEADING_HOLD_H
#define HEADING_HOLD_H

#include <stdbool.h>
#include <stdint.h>

/* ═══════════════ 可调参数 ═══════════════ */

#define YAW_HOLD_ENABLE        1     /* 1=启用航向保持(总开关)  0=完全回到纯开环 */

/* ── A) ADAS 全程保持上电角度 ── */
#define YAW_HOLD_ADAS_ENABLE      1     /* 1 = ADAS 直行/巡航/刹车全程保持上电角度 */
#define YAW_HOLD_MIN_BASE_RPM     40    /* 基础速度低于它不修正(起步瞬间/停车, 防原地打转)
                                         * 调小 = 起步更早开始修正(慢轮可能被压到接近 0) */

/* ── 积分项: 消除"恒定轮速差"造成的稳态角度偏差 ── */
#define YAW_HOLD_KI_RPM_PER_DEG_S 3     /* 偏差 1° 持续 1s → 积分输出涨 2RPM。
                                         * 调大 = 消偏差更快(可能缓慢摆动); 调 0 = 只留 P(会留残差) */
#define YAW_HOLD_I_MAX_RPM        35    /* 积分限幅(抗饱和): 最多补 25RPM 的轮速差 */

/* ── B) 各阶段是否做航向修正 (1=修正  0=开环) ── */
#define YAW_HOLD_IN_PHASE1     0     /* 阶段1 转向入弯 */
#define YAW_HOLD_IN_PHASE2     0     /* 阶段2 斜向平移 —— 用户指定: 不修正 */
#define YAW_HOLD_IN_PHASE3     1     /* 阶段3 回转 */
#define YAW_HOLD_IN_PHASE4     1     /* 阶段4 回正后直行 */

/* 比例增益: 每 1° 航向误差给多少 RPM 差速
 *   调大=回正更猛(可能来回摆)  调小=更柔和(回正慢, 可能修不回来)
 *   参考: 变道转弯阶段用 ~100RPM 差速在 1.5s 内转几十度, 所以 3~6 比较合适 */
#define YAW_HOLD_KP_RPM_PER_DEG    4

/* 死区(毫度): 误差在这个范围内**不再累积积分**, 抑制陀螺噪声
 *   调大=更安稳但会有小残差  调小=更精准但可能轻微抖动 */
#define YAW_HOLD_DEADBAND_MDEG     500   /* 500 mdeg = 0.5° */

/* 修正量上限(RPM): 防止误差很大时把差速拉爆
 *   调大=纠偏更果断  调小=更保守 */
#define YAW_HOLD_MAX_RPM           30

/* 修正方向: 若"越修越歪"(航向误差发散)就改成 -1 */
#define YAW_HOLD_SIGN              1

/* ── 「已对准」判据: 供变道流程决定能不能收尾停车 ──
 *   |航向误差| < YAW_HOLD_DONE_MDEG, 且连续保持 YAW_HOLD_DONE_CONFIRM 次采样才算数
 *   (连续多次是为了防止恰好在过零点那一下就被判定成对准)
 *   调大 = 更容易满足(更早收尾)   调小 = 要求更精准(可能等更久) */
#define YAW_HOLD_DONE_MDEG         2000   /* 2000 mdeg = 2.0° */
#define YAW_HOLD_DONE_CONFIRM      5      /* 连续 5 次 × 20ms ≈ 100ms */
#define YAW_HOLD_DONE_RATE_DPS     5.0f   /* 还要"基本不转"才算对准(dps)
                                           * ← 带着角速度去刹车一定会滑过头
                                           * 调大=早收尾(可能还带点残余旋转) 调小=更严格 */

/* ── 回转段(TURN2/阶段3)的开环差速"收油"区间 (治"摆过头") ──
 *   阶段3 的开环差速是**固定**的(它不知道航向), 会一直转到该阶段计时结束;
 *   而角度环修正被限幅(±YAW_HOLD_MAX_RPM), 抵消不掉它 → 车冲过目标才扳回来。
 *   这里让开环差速随"离目标还差多远"收油:
 *       误差 ≥ FF_FULL → 保持原差速(转弯速度不变)
 *       误差 ≤ FF_ZERO → 完全松开(只剩角度环微调, 到点即停)
 *       中间线性过渡
 *   调大 = 更早收油(更温, 回转变慢)   调小 = 更晚收油(更冲, 容易过头) */
#define YAW_HOLD_FF_FULL_MDEG      12000  /* 12.0° */
#define YAW_HOLD_FF_ZERO_MDEG       4000  /* 4.0° */

/* ═══════════════ 接口 ═══════════════ */

/** 上电时调用一次(必须在 yaw 归零之后): 记下"上电时的角度" = ADAS 全程保持的目标 */
void heading_hold_boot_capture(void);

/** 目标 = 上电时的角度; ADAS 直行/巡航每周期调用
 *  (幂等: 目标真的变了才重置积分, 这样已学到的轮速差补偿不会被清掉) */
void heading_hold_target_boot(void);

/** 长时保持修正量(RPM): P + I, 用当前设定的那个目标(见下面两个 target 函数);
 *  base_rpm = 当前基础速度, 低于 YAW_HOLD_MIN_BASE_RPM 时返回 0(不修正)。
 *  用于: ADAS 全程保持(目标=上电角度) + Task5 测试动作的起步/直行段。 */
int32_t heading_hold_steady_correction(int32_t base_rpm);

/** 长时保持: 目标 = 动作开始时的参考航向(幂等: 目标真变了才清积分), 供 Task5 用 */
void heading_hold_hold_ref(void);

/** 变道(或任何需要"最后回到当前航向"的动作)开始时调用:
 *  记下参考航向 = 当前 yaw, 并把目标航向初始化为它 */
void heading_hold_start(void);

/** 关掉航向保持(修正恒为 0), 直到下次 start / boot_capture */
void heading_hold_stop(void);

/** 阶段切换通知: 内部按阶段换目标航向
 *   阶段2 → 目标 = 当前 yaw(锁住斜向航向, 仅在 YAW_HOLD_IN_PHASE2=1 时才有意义)
 *   阶段3/4 → 目标 = 变道开始前的参考航向 */
void heading_hold_on_phase_change(int phase);

/** 取"该阶段"的修正量(RPM): 内部按 YAW_HOLD_IN_PHASE1..4 决定该阶段是否修正,
 *  不修正的阶段直接返回 0。>0 = 需要左转(左轮减速/右轮加速) */
int32_t heading_hold_correction_for_phase(int phase);

/** 最近一次实际给出的修正量(RPM), 供调试打印 */
int32_t heading_hold_last_correction_rpm(void);

/** 当前航向误差(度, 目标 − 当前), 仅供调试打印 */
float heading_hold_error_deg(void);

/** 航向是否已对准 (|误差| < YAW_HOLD_DONE_MDEG 且 |角速度| < YAW_HOLD_DONE_RATE_DPS);
 *  未启动航向保持时返回 true(不阻塞流程) */
bool heading_hold_aligned(void);

/** 回转段开环差速的缩放系数(千分比 0~1000): 误差大=1000(全量), 误差小=0(松开) */
int32_t heading_hold_ff_scale_permille(void);

#endif /* HEADING_HOLD_H */
