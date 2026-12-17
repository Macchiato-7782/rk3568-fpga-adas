//==============================================================================
// adas_tl.cpp : 红绿灯 HSV 判色实现
//------------------------------------------------------------------------------
// 注意(历史教训): 胜者 win 必须显式赋 1(红), 否则红像素最多时 win=0,
//   会把胜者自己算进 second -> 红灯永远返回 0 (绿灯/黄灯正常)!
//==============================================================================
#include "adas_tl.h"
#include <algorithm>

namespace adas {

int detect_tl_color(const cv::Mat& bgr, const cv::Rect& r,
                    int* pnr, int* png, int* pny)
{
    // ★ 恢复"放宽前"的原值 (M2 等正常路径用的就是这套; 放宽那批整体回退)
    static const int BRIGHT_V_MIN = 110;      // 亮灯门槛
    static const int COLOR_S_MIN = 70;        // 饱和度门槛
    static const int COLOR_V_MIN = 70;
    static const int MIN_BRIGHT_PX = 6;
    static const int MIN_COLOR_PX = 8;
    static const float WINNER_RATIO = 1.6f;   // 胜者需明显优势

    cv::Rect rr = r & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (rr.width < 6 || rr.height < 6) return 0;
    cv::Mat roi = bgr(rr);
    cv::Mat hsv;
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

    cv::Mat bright;
    cv::inRange(hsv, cv::Scalar(0, 0, BRIGHT_V_MIN), cv::Scalar(180, 255, 255), bright);
    if (cv::countNonZero(bright) < MIN_BRIGHT_PX) return 0;

    cv::Mat red_mask, red_mask2, green_mask, yellow_mask;
    cv::inRange(hsv, cv::Scalar(0, COLOR_S_MIN, COLOR_V_MIN), cv::Scalar(10, 255, 255), red_mask);
    cv::inRange(hsv, cv::Scalar(170, COLOR_S_MIN, COLOR_V_MIN), cv::Scalar(180, 255, 255), red_mask2);
    cv::bitwise_or(red_mask, red_mask2, red_mask);
    cv::inRange(hsv, cv::Scalar(45, COLOR_S_MIN, COLOR_V_MIN), cv::Scalar(90, 255, 255), green_mask);
    cv::inRange(hsv, cv::Scalar(15, COLOR_S_MIN, COLOR_V_MIN), cv::Scalar(40, 255, 255), yellow_mask);

    int nr = cv::countNonZero(red_mask);
    int ng = cv::countNonZero(green_mask);
    int ny = cv::countNonZero(yellow_mask);
    if (pnr) *pnr = nr;
    if (png) *png = ng;
    if (pny) *pny = ny;
    if (nr < MIN_COLOR_PX && ng < MIN_COLOR_PX && ny < MIN_COLOR_PX) return 0;

    // 胜者判定: 默认红, 绿/黄更大才替换 (win=1 必须显式!)
    int mx = nr, win = 1;
    if (ng > mx) { mx = ng; win = 2; }
    if (ny > mx) { mx = ny; win = 3; }
    int second = (win == 1) ? std::max(ng, ny) :
                 (win == 2) ? std::max(nr, ny) : std::max(nr, ng);
    if ((float)mx > (float)second * WINNER_RATIO) return win;
    return 0;
}

//------------------------------------------------------------------------------
// M3/3D 专用增强判色 (独立路径; M2 走上方原版, 条件与 F 盘备份一致):
//   针对小车摄像头 640x360 小灯 / 过曝洗色 / 背景暖色干扰 ("色差没这么明显"):
//     1) 亮核定位: 先在框内找"最亮的有色像素"(S>=25 才算, 排除灰白天空/墙面)
//        —— 点亮的灯一定是框内最亮的有色物体 (实拍对拍教训: 整框投票会被
//           暖色桌面/墙面背景淹没, 必须只看亮核)
//     2) 亮核带 V>=max(100,vmax-30): 饱和度加权投票 (红折 -5..0 连续便于求均值)
//     3) 绿/暖先分流 (需 1.25x 优势, 否则未知)
//     4) 暖色红/黄消歧: 实拍教训——玩具红灯随白平衡 H 在 3~23 漂移, 与琥珀灯
//        (H 14~16) 完全重叠, 纯色相分不开; 靠标准灯几何: 上=红 中=黄 下=绿。
//        H<=12 明确红 / H>=27 明确黄 / 歧义带(13..26): 竖向头框(h>=1.3w)时按
//        亮核重心纵向位置 (上->红, 中下->黄); 头框过方(疑似只框灯珠)则不启用。
//     5) 弱信号宁判未知: 加权票 <400 或 绿/暖 <1.25x -> 0
//   ★ v5.2 修正 (傍晚实拍视频复现: 未亮灯壳+蓝灰天空被判"绿"):
//     绿带收窄 40..90 (原 40..105 把 H 90~105 的蓝青色天空/灯罩反光全算绿);
//     绿像素额外要求 S>=35 (天空/反光 S~31, 真实/过曝绿灯 S>=40 不受影响);
//     横排头框(w>=1.3h)加位置消歧: 亮核在左=红 / 中右=黄 (绿已在前级分流)。
//   ★ 用户定 (本次): M3/3D 用"上次的"= v5.2 原样 —— v5.3 的三条门槛
//     (高饱和入核 / 1.5%面积 / 70%连通块) 全部撤销; 空壳偶发判色可接受。
//------------------------------------------------------------------------------
int detect_tl_color_enh(const cv::Mat& bgr, const cv::Rect& r,
                        int* pnr, int* png, int* pny)
{
    cv::Rect rr = r & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (rr.width < 3 || rr.height < 3) return 0;
    cv::Mat roi = bgr(rr);
    cv::Mat hsv;
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

    // 1) 找亮色核心: 仅统计有色像素 (S>=25), 取最大亮度
    int vmax = 0;
    for (int y = 0; y < hsv.rows; ++y)
    {
        const uchar* p = hsv.ptr<uchar>(y);
        for (int x = 0; x < hsv.cols; ++x, p += 3)
            if (p[1] >= 25 && p[2] > vmax) vmax = p[2];
    }
    if (vmax < 100) return 0;                                  // 无像样亮色 -> 未知
    const int vth = std::max(100, vmax - 30);                  // 亮核带 (相对+绝对双底)

    // 2) 亮核饱和加权投票 (红带折成负值求加权均值; 同时累计暖色纵向/横向重心)
    int nr = 0, ng = 0, ny = 0;
    double wr = 0, wg = 0, wy = 0, hr = 0, hy = 0, cyw = 0, cxw = 0;
    for (int y = 0; y < hsv.rows; ++y)
    {
        const uchar* p = hsv.ptr<uchar>(y);
        for (int x = 0; x < hsv.cols; ++x, p += 3)
        {
            const int H = p[0], S = p[1], V = p[2];
            if (S < 25) continue;
            if (V < vth) continue;                             // 亮核 = 亮度够 (v5.3a 已撤销)
            const int w = S;                                   // 饱和度加权
            if (H <= 12 || H >= 168)
            {
                ++nr; wr += w;
                hr += w * ((H >= 168) ? H - 180 : H);          // 红跨 0/180, 折成 -12..0
                cyw += w * y; cxw += w * x;
            }
            else if (H >= 13 && H <= 39) { ++ny; wy += w; hy += w * H; cyw += w * y; cxw += w * x; }
            // 绿: 40~90 (去青: 91~105 的蓝青天空/灯罩反光不判绿; 黄昏白平衡漂移的绿灯
            //   落入 91~105 -> 归"未知", 由选灯层"借隔壁灯"兜底, 宁可不判也不误判)
            else if (H >= 40 && H <= 90 && S >= 35) { ++ng; wg += w; }
        }
    }
    if (pnr) *pnr = nr;
    if (png) *png = ng;
    if (pny) *pny = ny;

    // 3) 绿 vs 暖 分流 (势均力敌宁判未知)
    int res = 0;
    const double warm = wr + wy;
    const double wmx = std::max(wg, warm);
    if (wmx >= 400.0 && wmx >= std::min(wg, warm) * 1.25)      // 够强 且 优势够
    {
        if (wg >= warm) res = 2;                               // 绿
        else
        {
            // 4) 暖色红/黄消歧 (亮核加权均值色相)
            const double warmH = (hr + hy) / warm;
            if (warmH <= 12.0) res = 1;                        // 明确偏红
            else if (warmH >= 27.0) res = 3;                   // 明确偏黄
            else if (rr.height * 10 >= rr.width * 13)          // 竖向头框: 位置消歧
            {
                const double rel = (cyw / warm) / (double)rr.height;   // ROI 内相对位置 (0=头框上缘)
                res = (rel < 0.35) ? 1 : 3;                    // 上=红 中下=黄
            }
            else if (rr.width * 10 >= rr.height * 13)          // 横排头框: 左=红 中右=黄
            {
                const double relx = (cxw / warm) / (double)rr.width;
                res = (relx < 0.35) ? 1 : 3;
            }
            else res = (wr >= wy) ? 1 : 3;                     // 头框过方: 按票数兜底
        }
    }

    // ★ v5.3b/v5.3c (面积门槛/连通块门槛) 已按用户要求撤销: M3/3D 回到 v5.2 手感
    return res;
}

} // namespace adas
