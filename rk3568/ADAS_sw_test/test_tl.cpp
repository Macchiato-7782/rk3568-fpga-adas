//==============================================================================
// test_tl.cpp : 红绿灯 HSV 判色单元测试 (合成色块, PC 运行)
// 编译: g++ -std=c++17 -O2 test_tl.cpp adas_tl.cpp -o test_tl $(pkg-config --cflags --libs opencv4)
// 覆盖历史 bug: 红像素最多时 win 未赋 1 -> 红灯永远返回 0
//==============================================================================
#include "adas_tl.h"
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <cstring>

using namespace adas;

static int g_pass = 0, g_fail = 0;
#define CHECK(cond, msg) do { \
    if (cond) g_pass++; \
    else { g_fail++; printf("  [FAIL] %s  (line %d)\n", msg, __LINE__); } \
} while (0)

static cv::Mat make_frame()
{
    return cv::Mat(80, 80, CV_8UC3, cv::Scalar(10, 10, 10));   // 暗底
}

static void draw_lamp(cv::Mat& m, cv::Point c, int r, cv::Scalar bgr)
{
    cv::circle(m, c, r, bgr, -1);
}

static void run_case(const char* name, cv::Mat& m, int expect, int* pnr = nullptr,
                     int* png = nullptr, int* pny = nullptr)
{
    cv::Rect roi(10, 10, 60, 60);
    int nr = 0, ng = 0, ny = 0;
    int got = detect_tl_color(m, roi, &nr, &ng, &ny);
    if (pnr) *pnr = nr; if (png) *png = ng; if (pny) *pny = ny;
    char buf[128];
    snprintf(buf, sizeof(buf), "%s: got=%d nr=%d ng=%d ny=%d", name, got, nr, ng, ny);
    CHECK(got == expect, buf);
}

static void run_case_roi(const char* name, cv::Mat& m, cv::Rect roi, int expect)
{
    int nr = 0, ng = 0, ny = 0;
    int got = detect_tl_color(m, roi, &nr, &ng, &ny);
    char buf[160];
    snprintf(buf, sizeof(buf), "%s: got=%d nr=%d ng=%d ny=%d", name, got, nr, ng, ny);
    CHECK(got == expect, buf);
}

// 增强判色 (M3/3D 专用路径) 测试入口
static void run_enh_case(const char* name, cv::Mat& m, int expect,
                         cv::Rect roi = cv::Rect(10, 10, 60, 60))
{
    int nr = 0, ng = 0, ny = 0;
    int got = detect_tl_color_enh(m, roi, &nr, &ng, &ny);
    char buf[160];
    snprintf(buf, sizeof(buf), "%s: got=%d nr=%d ng=%d ny=%d", name, got, nr, ng, ny);
    CHECK(got == expect, buf);
}

int main()
{
    printf("== test_tl (HSV 判色合成色块) ==\n");

    // 1. 纯红灯 (红像素最多, win 必须=1) —— 历史 bug 回归
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(0, 0, 255));   // BGR 红
        int nr = 0, ng = 0, ny = 0;
        run_case("纯红灯", m, 1, &nr, &ng, &ny);
        CHECK(nr > 100 && ng == 0, "red counted, green zero");
    }
    // 2. 纯绿灯
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(0, 255, 0));
        run_case("纯绿灯", m, 2);
    }
    // 3. 纯黄灯
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(0, 255, 255));   // BGR 黄
        run_case("纯黄灯", m, 3);
    }
    // 4. 暗灰 (无亮色) -> 未知
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(60, 60, 60));
        run_case("暗灰无灯", m, 0);
    }
    // 5. 蓝灯 (非交通色, H~120 不在任何带) -> 未知
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(255, 0, 0));
        run_case("蓝色误检防护", m, 0);
    }
    // 6. 红灯 + 小绿噪声 -> 仍判红 (1.6x 胜出)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(32, 40), 18, cv::Scalar(0, 0, 255));
        draw_lamp(m, cv::Point(58, 40), 6, cv::Scalar(0, 255, 0));
        int nr = 0, ng = 0, ny = 0;
        run_case("红主绿噪", m, 1, &nr, &ng, &ny);
        CHECK(nr > 8 && ng > 0, "red dominates green noise");
    }
    // 7. 小灯 (远处小目标) 仍可判
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 5, cv::Scalar(0, 0, 255));
        run_case("小红灯", m, 1);
    }
    // 8. 绿主红噪 (对称性: 绿也应赢) —— 防"只修红不修绿"
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(32, 40), 18, cv::Scalar(0, 255, 0));
        draw_lamp(m, cv::Point(58, 40), 6, cv::Scalar(0, 0, 255));
        run_case("绿主红噪", m, 2);
    }
    // 9. 深红 (过曝边缘色 H 仍≈0)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(0, 0, 250));
        run_case("深红灯", m, 1);
    }

    // 10~13: 放宽批已整体回退 (恢复原条件 V>=110 / S>=70 / 6px / 1.6x): 下列场景原条件判不出 = 0
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 4, cv::Scalar(110, 110, 150));   // S≈68 < 70
        run_case_roi("低饱和小红灯(原条件判不出)", m, cv::Rect(32, 32, 16, 16), 0);
    }
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 2, cv::Scalar(0, 0, 100));       // V=100 < 110
        run_case_roi("极暗小红灯(原条件判不出)", m, cv::Rect(34, 34, 12, 12), 0);
    }
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 18, cv::Scalar(120, 120, 160));  // S≈64 < 70
        run_case("低饱和大红灯(原条件判不出)", m, 0);
    }
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 4, cv::Scalar(120, 155, 130));   // S≈58 < 70
        run_case_roi("低饱和小绿灯(原条件判不出)", m, cv::Rect(32, 32, 16, 16), 0);
    }

    // ================= 增强判色 (M3/3D 专用; 独立路径, 不影响原版) =================
    // E1) 过曝红灯 (核心发白 S≈30 V=255, 亮核仍偏红)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(225, 235, 255));
        run_enh_case("增强: 过曝红灯", m, 1);
    }
    // E2) 过曝绿灯 (发白偏青绿 S≈40 V=255)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(235, 255, 215));
        run_enh_case("增强: 过曝绿灯", m, 2);
    }
    // E3) 纯白灯 (S≈5) -> 未知 (不硬判)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(250, 250, 250));
        run_enh_case("增强: 白灯->未知", m, 0);
    }
    // E4) 蓝灯 -> 未知 (非交通色)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 20, cv::Scalar(255, 120, 60));
        run_enh_case("增强: 蓝灯->未知", m, 0);
    }
    // E5) 单像素绿 -> 计数不足 -> 未知 (弱信号不硬判)
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(40, 40), 0, cv::Scalar(0, 255, 0));
        run_enh_case("增强: 计数不足->未知", m, 0);
    }
    // E6) 绿红小团相当 -> 优势不足 -> 未知
    {
        cv::Mat m = make_frame();
        draw_lamp(m, cv::Point(38, 40), 1, cv::Scalar(0, 255, 0));
        draw_lamp(m, cv::Point(44, 40), 1, cv::Scalar(0, 0, 255));
        run_enh_case("增强: 优势不足->未知", m, 0);
    }
    // E7) 标准红/绿/黄 正常判出
    {
        cv::Mat m1 = make_frame(); draw_lamp(m1, cv::Point(40, 40), 20, cv::Scalar(0, 0, 255));
        run_enh_case("增强: 标准红", m1, 1);
        cv::Mat m2 = make_frame(); draw_lamp(m2, cv::Point(40, 40), 20, cv::Scalar(0, 255, 0));
        run_enh_case("增强: 标准绿", m2, 2);
        cv::Mat m3 = make_frame(); draw_lamp(m3, cv::Point(40, 40), 20, cv::Scalar(0, 255, 255));
        run_enh_case("增强: 标准黄", m3, 3);
    }

    // E8) 红/黄歧义带 (实拍玩具红灯真实分布 H≈14~19, 与琥珀重叠): 用"亮灯位置"消歧
    //     标准灯几何: 上=红 / 中=黄 (竖向头框 h>=1.3w 时启用)
    {
        cv::Mat m(200, 96, CV_8UC3, cv::Scalar(10, 10, 10));
        draw_lamp(m, cv::Point(48, 40), 12, cv::Scalar(0, 120, 255));    // H≈14 橙红, 位于头部上方
        run_enh_case("增强: 歧义暖色-上灯->红", m, 1, cv::Rect(10, 10, 60, 180));
    }
    {
        cv::Mat m(200, 96, CV_8UC3, cv::Scalar(10, 10, 10));
        draw_lamp(m, cv::Point(48, 105), 12, cv::Scalar(0, 165, 255));   // H≈19 琥珀, 位于中部
        run_enh_case("增强: 歧义暖色-中灯->黄", m, 3, cv::Rect(10, 10, 60, 180));
    }

    // ================= v5.2 防误绿 + 横排位置消歧 (傍晚实拍视频闭环) =================
    // E9) 蓝青天空 (H≈100) -> 未知 (原 40..105 绿带会误判绿; 实拍: 未亮灯壳被天空/反光顶成绿)
    {
        cv::Mat hsvimg(80, 80, CV_8UC3, cv::Scalar(100, 60, 190));
        cv::Mat m; cv::cvtColor(hsvimg, m, cv::COLOR_HSV2BGR);
        run_enh_case("增强: 蓝青天空->未知(修误绿)", m, 0);
    }
    // E10) 暗底 + 未亮灯壳(黑) + 灯罩反光(蓝灰 H≈100 S≈45) -> 未知
    {
        cv::Mat hsvimg(80, 80, CV_8UC3, cv::Scalar(0, 0, 18));
        cv::circle(hsvimg, cv::Point(26, 40), 7, cv::Scalar(100, 45, 205), -1);   // 反光1
        cv::circle(hsvimg, cv::Point(54, 40), 7, cv::Scalar(102, 45, 200), -1);   // 反光2
        cv::Mat m; cv::cvtColor(hsvimg, m, cv::COLOR_HSV2BGR);
        run_enh_case("增强: 未亮灯壳+天空反光->未知", m, 0);
    }
    // E11) 横排头框 (w>=1.3h): 歧义暖色在左 -> 红 (现场规则: 最左是红)
    {
        cv::Mat m(80, 80, CV_8UC3, cv::Scalar(10, 10, 10));
        draw_lamp(m, cv::Point(19, 40), 6, cv::Scalar(0, 165, 255));     // H≈19 歧义暖色, 靠左
        run_enh_case("增强: 横排-歧义暖色在左->红", m, 1, cv::Rect(5, 30, 70, 20));
    }
    // E12) 横排头框: 歧义暖色在中 -> 黄
    {
        cv::Mat m(80, 80, CV_8UC3, cv::Scalar(10, 10, 10));
        draw_lamp(m, cv::Point(40, 40), 6, cv::Scalar(0, 165, 255));     // H≈19, 居中
        run_enh_case("增强: 横排-歧义暖色在中->黄", m, 3, cv::Rect(5, 30, 70, 20));
    }
    // E13) 横排头框: 绿灯在右 -> 绿 (绿在前级分流, 不受位置规则影响)
    {
        cv::Mat m(80, 80, CV_8UC3, cv::Scalar(10, 10, 10));
        draw_lamp(m, cv::Point(60, 40), 6, cv::Scalar(0, 255, 0));
        run_enh_case("增强: 横排-绿灯在右->绿", m, 2, cv::Rect(5, 30, 70, 20));
    }

    printf("\n============ PASS: %d  FAIL: %d ============\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
