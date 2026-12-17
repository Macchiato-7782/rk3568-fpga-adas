// lut_xcheck.cpp : 从 main_sw_test.cpp 原样抽取的曲线函数, 输出 LUT 供与 Python 参考比对
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstring>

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
        if (j < 0) j = 0; if (j > 255) j = 255;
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
        if (x < 0.0) x = 0.0; if (x > 1.0) x = 1.0;
        l[i] = (unsigned char)(x * 255.0 + 0.5);
    }
}

int main(int argc, char** argv)
{
    if (argc < 3) { printf("usage: %s img scene\n", argv[0]); return 1; }
    cv::Mat img = cv::imread(argv[1]);
    if (img.empty()) { printf("read fail\n"); return 1; }
    cv::resize(img, img, cv::Size(1280, 720));
    int sc = atoi(argv[2]);
    static unsigned char lr[256], lg[256], lb[256];
    cv::Mat small;
    cv::resize(img, small, cv::Size(320, 180), 0, 0, cv::INTER_NEAREST);
    switch (sc) {
    case 0: lut_identity(lr); lut_identity(lg); lut_identity(lb); break;
    case 1: { double gr, gg, gb; wb_gains(small, 0.22, gr, gg, gb);
              lut_lift(lr, 10, 0.58); lut_lift(lg, 10, 0.58); lut_lift(lb, 10, 0.58);
              lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb); } break;
    case 2: { double gr, gg, gb; wb_gains(small, 0.0, gr, gg, gb);
              lut_lift(lr, 8, 0.58); lut_lift(lg, 8, 0.58); lut_lift(lb, 8, 0.58);
              lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb); } break;
    case 6: { double gr, gg, gb; wb_gains(small, 0.0, gr, gg, gb);
              lut_lift(lr, 8, 0.52); lut_lift(lg, 8, 0.52); lut_lift(lb, 8, 0.52);
              lut_gain(lr, gr); lut_gain(lg, gg); lut_gain(lb, gb); } break;
    case 3:
        lut_hidr(lr, 6, 0.80, 160, 1.60); lut_hidr(lg, 6, 0.80, 160, 1.60); lut_hidr(lb, 6, 0.80, 160, 1.60);
        break;
    case 5:
        lut_hidr(lr, 6, 0.82, 160, 1.50); lut_hidr(lg, 6, 0.82, 160, 1.50); lut_hidr(lb, 6, 0.82, 160, 1.50);
        break;
    case 4: {
              lut_stretch(small, lr, 2.5, 97.5);
              for (int i = 0; i < 256; ++i) lr[i] = (unsigned char)(255.0 * std::pow(lr[i] / 255.0, 0.88) + 0.5);
              for (int i = 0; i < 256; ++i) { lg[i] = lr[i]; lb[i] = lr[i]; } } break;
    default: lut_identity(lr); lut_identity(lg); lut_identity(lb); break;
    }
    for (int i = 0; i < 256; ++i) printf("%d %d %d %d\n", i, lr[i], lg[i], lb[i]);
    return 0;
}
