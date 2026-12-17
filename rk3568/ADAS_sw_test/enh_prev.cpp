//==============================================================================
// enh_prev.cpp : 图像增强效果离线预览 (PC)
//   与 main_sw_test.cpp 相同的 LUT 生成逻辑 (旧参数/新参数两套), 对比:
//     原图 | 旧曲线 | 新曲线  + 0.5s 交叉渐入轨迹条 + 曲线图
// 用法: ./enh_prev <img|video> <out_dir> <scene|all|info> <tag> [t_sec]
//   scene: 0白天 1夜间 2隧道中 3出隧道 4大雾 5逆光 6进隧道
//==============================================================================
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>

static void lut_identity(unsigned char* l) { for (int i = 0; i < 256; ++i) l[i] = (unsigned char)i; }

static void lut_lift(unsigned char* l, int b, double g)
{
    for (int i = 0; i < 256; ++i) {
        double x = (i - b) / (255.0 - b); if (x < 0.0) x = 0.0;
        double y = 255.0 * std::pow(x, g);
        l[i] = (unsigned char)std::min(255.0, std::max(0.0, std::floor(y + 0.5)));
    }
}

static void lut_hidr(unsigned char* l, int b, double gL, int knee, double gH)
{
    for (int i = 0; i < 256; ++i) {
        double x = (i - b) / (255.0 - b); if (x < 0.0) x = 0.0;
        double y = std::pow(x, gL);
        double k = knee / 255.0, out;
        if (y < k) out = y;
        else out = k + (1.0 - k) * std::pow((y - k) / (1.0 - k), gH);
        l[i] = (unsigned char)std::min(255.0, std::max(0.0, std::floor(out * 255.0 + 0.5)));
    }
}

static void wb_gains(const cv::Mat& small, double strength, double& gr, double& gg, double& gb)
{
    cv::Scalar mb = cv::mean(small);
    double b = std::max(mb[0], 1e-3), g = std::max(mb[1], 1e-3), r = std::max(mb[2], 1e-3);
    double m = (b + g + r) / 3.0;
    gr = std::min(1.25, std::max(0.80, 1.0 + (m / r - 1.0) * strength));
    gg = std::min(1.25, std::max(0.80, 1.0 + (m / g - 1.0) * strength));
    gb = std::min(1.25, std::max(0.80, 1.0 + (m / b - 1.0) * strength));
}

static void lut_gain(unsigned char* l, double gain)
{
    unsigned char src[256];
    for (int i = 0; i < 256; ++i) src[i] = l[i];
    for (int i = 0; i < 256; ++i) {
        int j = (int)(i * gain + 0.5);
        if (j < 0) j = 0;
        if (j > 255) j = 255;
        l[i] = src[j];
    }
}

static void lut_stretch(const cv::Mat& small, unsigned char* l, double plo = 3.0, double phi = 97.0)
{
    cv::Mat gray;
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    std::vector<unsigned char> v(gray.data, gray.data + gray.total());
    int n = (int)v.size();
    size_t i1 = (size_t)((plo / 100.0) * (n - 1));
    size_t i2 = (size_t)((phi / 100.0) * (n - 1));
    std::nth_element(v.begin(), v.begin() + i1, v.end());
    double lo = v[i1];
    std::nth_element(v.begin(), v.begin() + i2, v.end());
    double hi = v[i2];
    if (hi - lo < 8.0) hi = lo + 8.0;
    for (int i = 0; i < 256; ++i) {
        double x = (i - lo) / (hi - lo);
        if (x < 0.0) x = 0.0;
        if (x > 1.0) x = 1.0;
        l[i] = (unsigned char)(x * 255.0 + 0.5);
    }
}

// legacy=true: 改动前参数; false: 本次柔和后参数
static void build_scene(const cv::Mat& small, int sc, bool legacy,
                        unsigned char* lr, unsigned char* lg, unsigned char* lb)
{
    switch (sc) {
    case 0:
        lut_identity(lr); lut_identity(lg); lut_identity(lb);
        break;
    case 1: {
        double gr, gg, gb;
        if (legacy) {
            wb_gains(small, 0.45, gr, gg, gb);
            lut_lift(lr, 12, 0.42); lut_lift(lg, 12, 0.42); lut_lift(lb, 12, 0.42);
        } else {
            wb_gains(small, 0.22, gr, gg, gb);
            lut_lift(lr, 10, 0.58); lut_lift(lg, 10, 0.58); lut_lift(lb, 10, 0.58);
        }
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 2: {
        double gr, gg, gb;
        if (legacy) {
            wb_gains(small, 0.35, gr, gg, gb);
            lut_lift(lr, 9, 0.52); lut_lift(lg, 9, 0.52); lut_lift(lb, 9, 0.52);
        } else {
            wb_gains(small, 0.0, gr, gg, gb);
            lut_lift(lr, 8, 0.58); lut_lift(lg, 8, 0.58); lut_lift(lb, 8, 0.58);
        }
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 6: {
        double gr, gg, gb;
        if (legacy) {
            wb_gains(small, 0.35, gr, gg, gb);
            lut_lift(lr, 9, 0.45); lut_lift(lg, 9, 0.45); lut_lift(lb, 9, 0.45);
        } else {
            wb_gains(small, 0.0, gr, gg, gb);
            lut_lift(lr, 8, 0.52); lut_lift(lg, 8, 0.52); lut_lift(lb, 8, 0.52);
        }
        lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb);
    } break;
    case 3: {
        const double gL = legacy ? 0.72 : 0.80;
        const double gH = legacy ? 1.9 : 1.60;
        const int    kn = legacy ? 150 : 160;
        lut_hidr(lr, 6, gL, kn, gH);
        lut_hidr(lg, 6, gL, kn, gH);
        lut_hidr(lb, 6, gL, kn, gH);
    } break;
    case 5: {
        const double gL = legacy ? 0.72 : 0.82;
        const double gH = legacy ? 1.9 : 1.50;
        const int    kn = legacy ? 150 : 160;
        lut_hidr(lr, 6, gL, kn, gH);
        lut_hidr(lg, 6, gL, kn, gH);
        lut_hidr(lb, 6, gL, kn, gH);
    } break;
    case 4: {
        if (legacy) {
            double gr, gg, gb; wb_gains(small, 0.70, gr, gg, gb);
            std::vector<cv::Mat> ch;
            cv::split(small, ch);
            ch[0].convertTo(ch[0], CV_8U, gb);
            ch[1].convertTo(ch[1], CV_8U, gg);
            ch[2].convertTo(ch[2], CV_8U, gr);
            cv::merge(ch, small);
        }
        lut_stretch(small, lr, legacy ? 3.0 : 2.5, legacy ? 97.0 : 97.5);
        if (!legacy)
            for (int i = 0; i < 256; ++i)
                lr[i] = (unsigned char)(255.0 * std::pow(lr[i] / 255.0, 0.88) + 0.5);
        for (int i = 0; i < 256; ++i) { lg[i] = lr[i]; lb[i] = lr[i]; }
    } break;
    default:
        lut_identity(lr); lut_identity(lg); lut_identity(lb);
        break;
    }
}

static cv::Mat apply_lut(const cv::Mat& bgr,
                         const unsigned char* lr, const unsigned char* lg, const unsigned char* lb)
{
    cv::Mat ch[3], out;
    cv::split(bgr, ch);
    cv::Mat lutb(1, 256, CV_8U, (void*)lb);
    cv::Mat lutg(1, 256, CV_8U, (void*)lg);
    cv::Mat lutr(1, 256, CV_8U, (void*)lr);
    cv::LUT(ch[0], lutb, ch[0]);
    cv::LUT(ch[1], lutg, ch[1]);
    cv::LUT(ch[2], lutr, ch[2]);
    cv::merge(ch, 3, out);
    return out;
}

static void label(cv::Mat& m, const char* s, const cv::Scalar& col)
{
    cv::putText(m, s, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
    cv::putText(m, s, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.7, col, 1);
}

int main(int argc, char** argv)
{
    if (argc < 5) { printf("usage: %s <img|video> <out_dir> <scene|all|info> <tag> [t_sec]\n", argv[0]); return 1; }
    const std::string input = argv[1];
    const std::string out_dir = argv[2];
    const std::string mode = argv[3];
    const std::string tag = argv[4];
    const double t_sec = (argc > 5) ? atof(argv[5]) : 0.0;
    system(("mkdir -p \"" + out_dir + "\"").c_str());

    cv::Mat img = cv::imread(input);
    if (img.empty()) {
        cv::VideoCapture cap(input);
        if (!cap.isOpened()) { printf("open fail: %s\n", input.c_str()); return 1; }
        if (mode == "info") {
            const double fps = cap.get(cv::CAP_PROP_FPS);
            const double n = cap.get(cv::CAP_PROP_FRAME_COUNT);
            printf("video: %dx%d fps=%.2f frames=%.0f dur=%.1fs\n",
                   (int)cap.get(cv::CAP_PROP_FRAME_WIDTH), (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT),
                   fps, n, (fps > 0.0 ? n / fps : 0.0));
            return 0;
        }
        cap.set(cv::CAP_PROP_POS_MSEC, t_sec * 1000.0);
        if (!cap.read(img) || img.empty()) { printf("grab fail t=%.1f\n", t_sec); return 1; }
    } else if (mode == "info") {
        printf("image: %dx%d\n", img.cols, img.rows);
        return 0;
    }
    cv::resize(img, img, cv::Size(640, 360));
    cv::Mat small;
    cv::resize(img, small, cv::Size(320, 180), 0, 0, cv::INTER_NEAREST);

    static unsigned char lr[256], lg[256], lb[256];

    if (mode == "all") {
        const int scs[5] = { 0, 1, 2, 4, 5 };
        const char* names[5] = { "ORIG", "NIGHT(1) NEW", "TUNNEL(2)", "FOG(4) NEW", "BACKLIGHT(5) NEW" };
        std::vector<cv::Mat> panels;
        for (int k = 0; k < 5; ++k) {
            build_scene(small, scs[k], false, lr, lg, lb);
            cv::Mat out = apply_lut(img, lr, lg, lb);
            label(out, names[k], cv::Scalar(80, 240, 255));
            panels.push_back(out);
        }
        cv::Mat montage;
        cv::hconcat(panels, montage);
        const std::string fn = out_dir + "/" + tag + ".png";
        cv::imwrite(fn, montage);
        printf("saved %s\n", fn.c_str());
        return 0;
    }

    const int sc = atoi(mode.c_str());
    const char* sname = (sc == 1) ? "NIGHT(1)" : (sc == 2) ? "TUNNEL(2)" : (sc == 3) ? "EXIT(3)"
                     : (sc == 4) ? "FOG(4)" : (sc == 5) ? "BACKLIGHT(5)" : (sc == 6) ? "ENTER(6)" : "ORIG";

    // ---- 三栏对比: 原图 | 旧曲线 | 新曲线 ----
    {
        std::vector<cv::Mat> panels;
        {
            cv::Mat a = img.clone();
            label(a, "ORIG", cv::Scalar(200, 210, 225));
            panels.push_back(a);
        }
        build_scene(small, sc, true, lr, lg, lb);
        cv::Mat oldm = apply_lut(img, lr, lg, lb);
        {
            char t[64]; snprintf(t, sizeof(t), "OLD %s", sname);
            label(oldm, t, cv::Scalar(80, 160, 255));
        }
        panels.push_back(oldm);
        build_scene(small, sc, false, lr, lg, lb);
        cv::Mat newm = apply_lut(img, lr, lg, lb);
        {
            char t[64]; snprintf(t, sizeof(t), "NEW %s", sname);
            label(newm, t, cv::Scalar(80, 240, 140));
        }
        panels.push_back(newm);
        cv::Mat montage;
        cv::hconcat(panels, montage);
        const std::string fn = out_dir + "/" + tag + "_oldnew.png";
        cv::imwrite(fn, montage);
        printf("saved %s\n", fn.c_str());
    }

    // ---- 渐入轨迹条: 原图 -> 新曲线 的 0/25/50/75/100% 混合 ----
    {
        unsigned char nr[256], ng[256], nb[256];
        build_scene(small, sc, false, nr, ng, nb);
        std::vector<cv::Mat> panels;
        const double frs[5] = { 0.0, 0.25, 0.5, 0.75, 1.0 };
        for (int k = 0; k < 5; ++k) {
            unsigned char br[256], bg[256], bb[256];
            for (int i = 0; i < 256; ++i) {
                br[i] = (unsigned char)((1.0 - frs[k]) * i + frs[k] * nr[i] + 0.5);
                bg[i] = (unsigned char)((1.0 - frs[k]) * i + frs[k] * ng[i] + 0.5);
                bb[i] = (unsigned char)((1.0 - frs[k]) * i + frs[k] * nb[i] + 0.5);
            }
            cv::Mat m = apply_lut(img, br, bg, bb);
            char t[64]; snprintf(t, sizeof(t), "FADE %d%%", (int)(frs[k] * 100 + 0.5));
            label(m, t, cv::Scalar(80, 240, 255));
            panels.push_back(m);
        }
        cv::Mat strip;
        cv::hconcat(panels, strip);
        const std::string fn = out_dir + "/" + tag + "_fade.png";
        cv::imwrite(fn, strip);
        printf("saved %s\n", fn.c_str());
    }

    // ---- 曲线图: 旧(暗) vs 新(亮), 场景 1/4/5 变化, 2 代表未变 ----
    {
        cv::Mat chart(300, 460, CV_8UC3, cv::Scalar(16, 20, 28));
        const cv::Scalar cols[5] = { cv::Scalar(240, 200, 80), cv::Scalar(80, 80, 240),
                                     cv::Scalar(80, 180, 255), cv::Scalar(230, 90, 230),
                                     cv::Scalar(140, 220, 140) };
        const int scs[5] = { 1, 4, 5, 2, 3 };
        const char* cname[5] = { "yellow 1-night", "blue 4-fog", "orange 5-backlight",
                                 "gray 2-tunnel", "green 3-exit" };
        cv::line(chart, cv::Point(8, 286), cv::Point(262, 286), cv::Scalar(90, 100, 115), 1);
        cv::line(chart, cv::Point(8, 286), cv::Point(8, 8), cv::Scalar(90, 100, 115), 1);
        for (int k = 0; k < 5; ++k) {
            unsigned char a[256];
            build_scene(small, scs[k], true, lr, lg, lb);
            for (int i = 0; i < 256; ++i) a[i] = lr[i];
            for (int i = 1; i < 256; ++i)     // 旧: 暗
                cv::line(chart, cv::Point(8 + (i - 1), 286 - a[i - 1]),
                                cv::Point(8 + i, 286 - a[i]),
                                cv::Scalar(cols[k][0] / 2.2, cols[k][1] / 2.2, cols[k][2] / 2.2), 1);
            build_scene(small, scs[k], false, lr, lg, lb);
            for (int i = 1; i < 256; ++i)     // 新: 亮
                cv::line(chart, cv::Point(8 + (i - 1), 286 - lr[i - 1]),
                                cv::Point(8 + i, 286 - lr[i]), cols[k], 1, cv::LINE_AA);
        }
        cv::putText(chart, "LUT curves R (dark=old, bright=new)", cv::Point(8, 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 210, 225), 1);
        for (int k = 0; k < 5; ++k) {
            cv::line(chart, cv::Point(278, 36 + 16 * k), cv::Point(302, 36 + 16 * k), cols[k], 2);
            cv::putText(chart, cname[k], cv::Point(308, 40 + 16 * k),
                        cv::FONT_HERSHEY_SIMPLEX, 0.4, cols[k], 1);
        }
        const std::string fn = out_dir + "/" + tag + "_luts.png";
        cv::imwrite(fn, chart);
        printf("saved %s\n", fn.c_str());
    }
    return 0;
}
