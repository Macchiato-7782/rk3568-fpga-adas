//==============================================================================
// adas_canvas_qt.h/.cpp : Qt 画布实现 (板端正式版, QPainter, 支持中文)
//==============================================================================
#ifndef ADAS_CANVAS_QT_H
#define ADAS_CANVAS_QT_H

#include "adas_canvas.h"

class QPainter;

namespace adas {

class QtCanvas : public Canvas {
public:
    // painter 指向合法 QPainter, (w,h) 为绘制区域尺寸
    //   lineAA: 线/多边形是否抗锯齿(默认关: 大屏上满屏线条的 AA 很贵)
    //   textAA: 文字抗锯齿(默认开, 中文必须要)
    QtCanvas(QPainter* painter, int w, int h, bool lineAA = false, bool textAA = true);

    int width() const override;
    int height() const override;
    void clear(const Color& c) override;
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
    QPainter* p_;
    int w_, h_;
};

} // namespace adas

#endif // ADAS_CANVAS_QT_H
