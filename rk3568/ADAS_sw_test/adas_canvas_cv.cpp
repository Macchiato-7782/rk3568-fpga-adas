//==============================================================================
// adas_canvas_cv.cpp : OpenCV 画布实现
//==============================================================================
#include "adas_canvas_cv.h"

namespace adas {

static cv::Rect clipr(const cv::Mat& m, float x, float y, float w, float h)
{
    int x0 = (int)x, y0 = (int)y;
    int x1 = (int)(x + w), y1 = (int)(y + h);
    x0 = std::max(0, std::min(x0, m.cols));
    y0 = std::max(0, std::min(y0, m.rows));
    x1 = std::max(0, std::min(x1, m.cols));
    y1 = std::max(0, std::min(y1, m.rows));
    if (x1 <= x0 || y1 <= y0) return cv::Rect(0, 0, 0, 0);
    return cv::Rect(x0, y0, x1 - x0, y1 - y0);
}

// 区域内直接半透明叠色 (对矩形形状)
void CvCanvas::blend(const cv::Rect& r, const Color& c)
{
    if (r.width <= 0 || r.height <= 0) return;
    if (c.a >= 255)
    {
        cv::rectangle(m_, r, sc(c), -1);
        return;
    }
    float k = c.a / 255.0f;
    cv::Mat roi = m_(r);
    cv::Mat ov = roi.clone();
    ov.setTo(sc(c));
    cv::addWeighted(ov, k, roi, 1.0f - k, 0, roi);
}

// 用 mask 限定形状的半透明叠色
void CvCanvas::blendMask(const cv::Rect& r, const cv::Mat& mask, const Color& c)
{
    if (r.width <= 0 || r.height <= 0) return;
    if (c.a >= 255)
    {
        m_(r).setTo(sc(c), mask);
        return;
    }
    float k = c.a / 255.0f;
    cv::Mat roi = m_(r).clone();
    cv::Mat ov = roi.clone();
    ov.setTo(sc(c));
    cv::Mat tmp;
    cv::addWeighted(ov, k, roi, 1.0f - k, 0, tmp);
    tmp.copyTo(m_(r), mask);
}

void CvCanvas::fillRect(float x, float y, float w, float h, const Color& c)
{
    blend(clipr(m_, x + ox_, y + oy_, w, h), c);
}

void CvCanvas::fillRRect(float x, float y, float w, float h, float r, const Color& c)
{
    cv::Rect rc = clipr(m_, x + ox_, y + oy_, w, h);
    if (rc.width <= 0 || rc.height <= 0) return;
    float rr = std::min(r, std::min(w, h) * 0.5f);

    cv::Mat mask(rc.height, rc.width, CV_8UC1, cv::Scalar(0));
    cv::rectangle(mask, cv::Rect((int)rr, 0, std::max(1, mask.cols - 2 * (int)rr), mask.rows),
                  cv::Scalar(255), -1);
    cv::rectangle(mask, cv::Rect(0, (int)rr, mask.cols, std::max(1, mask.rows - 2 * (int)rr)),
                  cv::Scalar(255), -1);
    int ri = (int)rr;
    cv::circle(mask, cv::Point(ri, ri), ri, cv::Scalar(255), -1);
    cv::circle(mask, cv::Point(mask.cols - 1 - ri, ri), ri, cv::Scalar(255), -1);
    cv::circle(mask, cv::Point(ri, mask.rows - 1 - ri), ri, cv::Scalar(255), -1);
    cv::circle(mask, cv::Point(mask.cols - 1 - ri, mask.rows - 1 - ri), ri, cv::Scalar(255), -1);
    blendMask(rc, mask, c);
}

void CvCanvas::strokeRect(float x, float y, float w, float h, const Color& c, float t)
{
    cv::rectangle(m_, cv::Rect((int)(x + ox_), (int)(y + oy_), (int)w, (int)h), sc(c), std::max(1, (int)t));
}

void CvCanvas::fillCircle(float cx, float cy, float rad, const Color& c)
{
    cx += ox_; cy += oy_;
    cv::Rect r((int)(cx - rad), (int)(cy - rad), (int)(2 * rad), (int)(2 * rad));
    cv::Rect rc = clipr(m_, (float)r.x, (float)r.y, (float)r.width, (float)r.height);
    if (rc.width <= 0 || rc.height <= 0) return;
    if (c.a >= 255)
    {
        cv::circle(m_, cv::Point((int)cx, (int)cy), (int)rad, sc(c), -1);
        return;
    }
    cv::Mat mask(rc.height, rc.width, CV_8UC1, cv::Scalar(0));
    cv::circle(mask, cv::Point((int)(cx - rc.x), (int)(cy - rc.y)), (int)rad, cv::Scalar(255), -1);
    blendMask(rc, mask, c);
}

void CvCanvas::strokeCircle(float cx, float cy, float rad, const Color& c, float t)
{
    cv::circle(m_, cv::Point((int)(cx + ox_), (int)(cy + oy_)), (int)rad, sc(c), std::max(1, (int)t));
}

void CvCanvas::fillPoly(const std::vector<Pt2>& pts, const Color& c)
{
    if (pts.size() < 3) return;
    std::vector<cv::Point> cp;
    for (const auto& p : pts) cp.push_back(cv::Point((int)(p.x + ox_), (int)(p.y + oy_)));
    std::vector<std::vector<cv::Point>> cc;
    cc.push_back(cp);
    if (c.a >= 255)
    {
        cv::fillPoly(m_, cc, sc(c));
        return;
    }
    cv::Rect br = cv::boundingRect(cp);
    cv::Rect rc = clipr(m_, (float)br.x, (float)br.y, (float)br.width, (float)br.height);
    if (rc.width <= 0 || rc.height <= 0) return;
    cv::Mat mask(rc.height, rc.width, CV_8UC1, cv::Scalar(0));
    std::vector<cv::Point> shifted;
    for (const auto& p : cp)
        shifted.push_back(cv::Point(p.x - rc.x, p.y - rc.y));
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{shifted}, cv::Scalar(255));
    blendMask(rc, mask, c);
}

void CvCanvas::line(float x1, float y1, float x2, float y2, const Color& c, float t)
{
    cv::line(m_, cv::Point((int)(x1 + ox_), (int)(y1 + oy_)), cv::Point((int)(x2 + ox_), (int)(y2 + oy_)), sc(c),
             std::max(1, (int)t), cv::LINE_AA);
}

void CvCanvas::text(float x, float y, const std::string& s, float size,
                    const Color& c, bool bold, int align)
{
    float scale = size / 22.0f;   // Hershey Simplex 字高约 22*scale
    int thick = bold ? 3 : 2;
    int base = 0;
    cv::Size ts = cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, scale, thick, &base);
    float tx = x;
    if (align == 1) tx -= ts.width * 0.5f;
    else if (align == 2) tx -= ts.width;
    cv::putText(m_, s, cv::Point((int)(tx + ox_), (int)(y + oy_ + ts.height)), cv::FONT_HERSHEY_SIMPLEX,
                scale, sc(c), thick, cv::LINE_AA);
}

float CvCanvas::textWidth(const std::string& s, float size)
{
    float scale = size / 22.0f;
    int base = 0;
    cv::Size ts = cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, scale, 2, &base);
    return (float)ts.width;
}

void CvCanvas::textCenter(float x, float y, float w, float h, const std::string& s,
                          float size, const Color& c, bool bold)
{
    // 用 getTextSize 的实际字高居中 (size 只是字号, 不等于字高)
    float scale = size / 22.0f;
    int thick = bold ? 3 : 2;
    int base = 0;
    cv::Size ts = cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, scale, thick, &base);
    text(x + (w - (float)ts.width) * 0.5f, y + (h - (float)ts.height) * 0.5f,
         s, size, c, bold, 0);
}

// 平移(视角跟随): 偏移量叠到所有图元; push/pop 保存恢复
void CvCanvas::push() { xf_.push_back({ ox_, oy_ }); }
void CvCanvas::pop()
{
    if (!xf_.empty()) { ox_ = xf_.back().first; oy_ = xf_.back().second; xf_.pop_back(); }
}
void CvCanvas::translate(float dx, float dy) { ox_ += dx; oy_ += dy; }

} // namespace adas
