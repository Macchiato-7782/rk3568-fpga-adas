//==============================================================================
// lane_test.cpp : 板端车道线图片验证工具
//------------------------------------------------------------------------------
// 用法: ./lane_test <图片路径> [模型路径] [输出路径]
//   默认模型 ./ufldv2_culane_res18_320x1600.rknn, 默认输出 lane_out.png
//   输出: 原始车道线(蓝/橙) + 拟合线(绿=虚线 红=实线 灰=未知) + L/R 虚实文本
//==============================================================================
#include "lane_detect.h"
#include <opencv2/opencv.hpp>
#include <cstdio>

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        printf("usage: ./lane_test <image> [model] [out.png]\n");
        return -1;
    }
    const char* img_path = argv[1];
    const char* model = argc > 2 ? argv[2] : "./ufldv2_culane_res18_320x1600.rknn";
    const char* out = argc > 3 ? argv[3] : "lane_out.png";

    cv::Mat img = cv::imread(img_path);
    if (img.empty()) { printf("read fail: %s\n", img_path); return -1; }

    LaneDetector det;
    if (!det.init(model)) { printf("lane model init fail\n"); return -1; }

    LaneDetectResult res;
    if (!det.detect(img, res)) { printf("detect fail\n"); return -1; }

    cv::Mat vis = img.clone();
    // 原始线 (0,3 外侧 蓝 / 1,2 自车左右 橙)
    for (int i = 0; i < 4; i++)
    {
        const auto& pts = res.lanes[i];
        if (pts.size() < 2) continue;
        cv::Scalar col = (i == 1 || i == 2) ? cv::Scalar(0, 165, 255) : cv::Scalar(255, 0, 0);
        for (size_t p = 1; p < pts.size(); p++)
            cv::line(vis, pts[p - 1], pts[p], col, 2);
    }
    // 拟合线: 虚线绿 / 实线红
    for (int i = 0; i < 2; i++)
    {
        const auto& fit = res.lanes_fit[i];
        if (fit.size() < 2) continue;
        int t = res.lane_type[i];
        cv::Scalar col = (t == LANE_TYPE_DASHED) ? cv::Scalar(0, 255, 0) :
                         (t == LANE_TYPE_SOLID) ? cv::Scalar(0, 0, 255) : cv::Scalar(128, 128, 128);
        for (size_t p = 1; p < fit.size(); p++)
            cv::line(vis, fit[p - 1], fit[p], col, 5);
    }

    const char* TN[3] = { "UNK", "SOLID", "DASH" };
    char txt[64];
    snprintf(txt, sizeof(txt), "L:%s R:%s", TN[res.lane_type[0]], TN[res.lane_type[1]]);
    cv::putText(vis, txt, cv::Point(20, 50), cv::FONT_HERSHEY_SIMPLEX, 1.2,
                cv::Scalar(0, 255, 255), 3);
    cv::imwrite(out, vis);
    printf("saved %s   L:%s R:%s\n", out, TN[res.lane_type[0]], TN[res.lane_type[1]]);
    det.release();
    return 0;
}
