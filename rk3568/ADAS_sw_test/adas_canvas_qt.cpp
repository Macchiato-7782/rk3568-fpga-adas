//==============================================================================
// adas_canvas_qt.cpp : Qt 画布实现
//==============================================================================
#include "adas_canvas_qt.h"

#include <QPainter>
#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QPolygonF>
#include <QRectF>
#include <QString>
#include <QPen>
#include <QBrush>

namespace adas {

static QColor qc(const Color& c)
{
    return QColor(c.r, c.g, c.b, c.a);
}

static QFont fontAt(float size, bool bold)
{
    QFont f(QStringLiteral("Noto Sans CJK SC"));
    f.setStyleHint(QFont::SansSerif);
    f.setPixelSize((int)size);
    f.setBold(bold);
    return f;
}

QtCanvas::QtCanvas(QPainter* painter, int w, int h, bool lineAA, bool textAA)
    : p_(painter), w_(w), h_(h)
{
    p_->setRenderHint(QPainter::Antialiasing, lineAA);        // 线/多边形 AA (默认关, 省大屏开销)
    p_->setRenderHint(QPainter::TextAntialiasing, textAA);    // 文字 AA (保留)
}

int QtCanvas::width() const { return w_; }
int QtCanvas::height() const { return h_; }

void QtCanvas::clear(const Color& c)
{
    p_->fillRect(QRectF(0, 0, w_, h_), qc(c));
}

void QtCanvas::fillRect(float x, float y, float w, float h, const Color& c)
{
    p_->fillRect(QRectF(x, y, w, h), qc(c));
}

void QtCanvas::fillRRect(float x, float y, float w, float h, float r, const Color& c)
{
    p_->setPen(Qt::NoPen);
    p_->setBrush(qc(c));
    p_->drawRoundedRect(QRectF(x, y, w, h), r, r);
}

void QtCanvas::strokeRect(float x, float y, float w, float h, const Color& c, float t)
{
    QPen pen(qc(c), t);
    p_->setPen(pen);
    p_->setBrush(Qt::NoBrush);
    p_->drawRect(QRectF(x, y, w, h));
}

void QtCanvas::fillCircle(float cx, float cy, float rad, const Color& c)
{
    p_->setPen(Qt::NoPen);
    p_->setBrush(qc(c));
    p_->drawEllipse(QPointF(cx, cy), rad, rad);
}

void QtCanvas::strokeCircle(float cx, float cy, float rad, const Color& c, float t)
{
    QPen pen(qc(c), t);
    p_->setPen(pen);
    p_->setBrush(Qt::NoBrush);
    p_->drawEllipse(QPointF(cx, cy), rad, rad);
}

void QtCanvas::fillPoly(const std::vector<Pt2>& pts, const Color& c)
{
    QPolygonF poly;
    for (const auto& p : pts) poly << QPointF(p.x, p.y);
    p_->setPen(Qt::NoPen);
    p_->setBrush(qc(c));
    p_->drawPolygon(poly);
}

void QtCanvas::line(float x1, float y1, float x2, float y2, const Color& c, float t)
{
    QPen pen(qc(c), t, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p_->setPen(pen);
    p_->drawLine(QPointF(x1, y1), QPointF(x2, y2));
}

void QtCanvas::text(float x, float y, const std::string& s, float size,
                    const Color& c, bool bold, int align)
{
    QFont f = fontAt(size, bold);
    p_->setFont(f);
    p_->setPen(qc(c));
    QFontMetricsF fm(f);
    float tw = (float)fm.horizontalAdvance(QString::fromStdString(s));
    float tx = x;
    if (align == 1) tx -= tw * 0.5f;
    else if (align == 2) tx -= tw;
    p_->drawText(QPointF(tx, y + fm.ascent()), QString::fromStdString(s));
}

float QtCanvas::textWidth(const std::string& s, float size)
{
    QFont f = fontAt(size, false);
    QFontMetricsF fm(f);
    return (float)fm.horizontalAdvance(QString::fromStdString(s));
}

void QtCanvas::textCenter(float x, float y, float w, float h, const std::string& s,
                          float size, const Color& c, bool bold)
{
    // 按"墨迹包围盒"居中 (不能用 size 当行高: 中文字体 ascent≈1.16em, 行高≈1.48em,
    // 否则大号数字/文字会明显偏下)
    QFont f = fontAt(size, bold);
    p_->setFont(f);
    p_->setPen(qc(c));
    const QString qs = QString::fromStdString(s);
    QFontMetricsF fm(f);
    QRectF br = fm.boundingRect(qs);          // 相对基线原点的墨迹盒
    p_->drawText(QPointF(x + (w - br.width()) * 0.5f - br.left(),
                         y + (h - br.height()) * 0.5f - br.top()), qs);
}

// 平移(视角跟随): QPainter save/restore + translate
void QtCanvas::push() { p_->save(); }
void QtCanvas::pop()  { p_->restore(); }
void QtCanvas::translate(float dx, float dy) { p_->translate(dx, dy); }

} // namespace adas
