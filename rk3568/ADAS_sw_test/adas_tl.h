//==============================================================================
// adas_tl.h : 红绿灯 HSV 判色 (共享纯函数, PC 可单测)
//  返回: 0未知 1红 2绿 3黄; 可选回传各色像素计数 (D 面板用)
//------------------------------------------------------------------------------
//  detect_tl_color     = 原版判色 (M2 等正常路径; 放宽那批已整体回退, 条件=原值)
//  detect_tl_color_enh = M3/3D 专用增强判色 (独立路径, 不影响原版):
//                        亮核/过曝宽容 + 宽松色相带 + 弱信号宁判未知
//==============================================================================
#ifndef ADAS_TL_H
#define ADAS_TL_H

#include <opencv2/opencv.hpp>

namespace adas {

// 框内 HSV 判色 (BGR 帧)
int detect_tl_color(const cv::Mat& bgr, const cv::Rect& r,
                    int* pnr = nullptr, int* png = nullptr, int* pny = nullptr);

// M3/3D 专用增强判色 (小车摄像头 640x360 小灯/过曝洗色场景; 返回同上)
int detect_tl_color_enh(const cv::Mat& bgr, const cv::Rect& r,
                        int* pnr = nullptr, int* png = nullptr, int* pny = nullptr);

} // namespace adas

#endif // ADAS_TL_H
