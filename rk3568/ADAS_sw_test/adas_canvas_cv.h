//==============================================================================
// adas_canvas_cv.h/.cpp : OpenCV 画布实现 (PC/WSL 验证用, 不支持中文文本)
//==============================================================================
#ifndef ADAS_CANVAS_CV_H
#define ADAS_CANVAS_CV_H

#include "adas_canvas.h"
#include <opencv2/opencv.hpp>

namespace adas {

class CvCanvas : public Canvas {
public:
    explicit CvCanvas(cv::Mat& img) : m_(img) {}

    int width() const override { return m_.cols; }
    int height() const override { return m_.rows; }

    void clear(const Color& c) override { m_.setTo(sc(c)); }

    void fillRect(float x, float y, float w, float h, const Color& c) override;
    void fillRRect(float x, float y, float w, float h, float r, const Color& c) override;
    void strokeRect(float x, float y, float w, float h, const Color& c, float t) override;
    void fillCircle(float cx, float cy, float rad, const Color& c) override;
    void strokeCircle(float cx, float cy, float rad, const Color& c, float t) override;
    void fillPoly(const std::vector<Pt2>& pts, const Color& c) override;
    void line(float x1, float y1, float x2, float y2, const Color& c, float t) override;
    void text(float x, float y, const std::string& s, float size,
              const Color& c, bool bold, int align) override;
    float textWidth(const std::string& s, float size) override;
    void textCenter(float x, float y, float w, float h, const std::string& s,
                    float size, const Color& c, bool bold) override;

    void push() override;
    void pop() override;
    void translate(float dx, float dy) override;

private:
    static cv::Scalar sc(const Color& c) { return cv::Scalar(c.b, c.g, c.r); }
    void blend(const cv::Rect& r, const Color& c);   // 半透明叠色
    void blendMask(const cv::Rect& r, const cv::Mat& mask, const Color& c);
    cv::Mat& m_;
    float ox_ = 0.0f, oy_ = 0.0f;                    // 当前平移量
    std::vector<std::pair<float, float>> xf_;        // push/pop 栈
};

} // namespace adas

#endif // ADAS_CANVAS_CV_H
