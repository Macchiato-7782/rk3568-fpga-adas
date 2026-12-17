//==============================================================================
// adas_canvas.h : 绘制抽象层 (Qt/OpenCV 双实现, 供座舱渲染器使用)
//==============================================================================
#ifndef ADAS_CANVAS_H
#define ADAS_CANVAS_H

#include <cstdint>
#include <string>
#include <vector>

namespace adas {

struct Color {
    uint8_t r = 0, g = 0, b = 0, a = 255;
    Color() {}
    Color(uint8_t rr, uint8_t gg, uint8_t bb, uint8_t aa = 255)
        : r(rr), g(gg), b(bb), a(aa) {}
};

struct Pt2 {
    float x = 0, y = 0;
    Pt2() {}
    Pt2(float xx, float yy) : x(xx), y(yy) {}
};

// 抽象画布: 所有绘制均以此接口完成, 与具体后端无关
class Canvas {
public:
    virtual ~Canvas() {}

    virtual int width() const = 0;
    virtual int height() const = 0;
    virtual void clear(const Color& c) = 0;
    virtual void fillRect(float x, float y, float w, float h, const Color& c) = 0;
    virtual void fillRRect(float x, float y, float w, float h, float r, const Color& c) = 0;
    virtual void strokeRect(float x, float y, float w, float h, const Color& c, float t = 1.0f) = 0;
    virtual void fillCircle(float cx, float cy, float rad, const Color& c) = 0;
    virtual void strokeCircle(float cx, float cy, float rad, const Color& c, float t = 1.0f) = 0;
    virtual void fillPoly(const std::vector<Pt2>& pts, const Color& c) = 0;
    virtual void line(float x1, float y1, float x2, float y2, const Color& c, float t = 1.0f) = 0;

    // 文本: (x,y) 为左上角, align: 0=左 1=居中 2=右
    virtual void text(float x, float y, const std::string& s, float size,
                      const Color& c, bool bold = false, int align = 0) = 0;
    virtual float textWidth(const std::string& s, float size) = 0;

    // 矩形内居中文本
    virtual void textCenter(float x, float y, float w, float h, const std::string& s,
                            float size, const Color& c, bool bold = false) = 0;

    // 平移(视角跟随用): push/pop 配对; 调用后所有图元按 (dx,dy) 偏移
    //   默认空实现 = 不支持平移的后端行为不变 (Qt/CV 两个正式后端均已实现)
    virtual void push() {}
    virtual void pop() {}
    virtual void translate(float dx, float dy) { (void)dx; (void)dy; }
};

} // namespace adas

#endif // ADAS_CANVAS_H
