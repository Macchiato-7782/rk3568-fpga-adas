//==============================================================================
// ui_shell.h : 总控 UI 外壳 (科技感主题 + 顶栏模式切换 + 视图控件 + 智驾启动 + 过渡动画)
//   仅头文件、单 TU 使用; 不使用 Q_OBJECT (不依赖 moc, 与本工程既有风格一致)
//==============================================================================
#ifndef ADAS_UI_SHELL_H
#define ADAS_UI_SHELL_H

#include <QWidget>
#include <QImage>
#include <QPixmap>
#include <QPainter>
#include <QPainterPath>
#include <QLinearGradient>
#include <QRadialGradient>
#include <QColor>
#include <QFont>
#include <QFontMetrics>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QResizeEvent>
#include <QPolygonF>
#include <QStringList>
#include <QVariantAnimation>
#include <QAbstractAnimation>
#include <QEasingCurve>
#include <functional>
#include <cmath>
#include <cstdio>

#include "adas_canvas_qt.h"
#include "adas_bev.h"
#include "ui_glbase.h"
#include "adas_chase.h"

namespace adas { namespace ui {

//------------------------------------------------------------------------------
// 主题色 / 字体 / 绘制原语
//------------------------------------------------------------------------------
struct C {
    static QColor bg()      { return QColor(6, 10, 17); }
    static QColor bg2()     { return QColor(10, 16, 26); }
    static QColor panel()   { return QColor(15, 23, 36); }
    static QColor panelHi() { return QColor(22, 33, 50); }
    static QColor line()    { return QColor(38, 54, 74); }
    static QColor cyan()    { return QColor(34, 211, 238); }
    static QColor cyanHi()  { return QColor(140, 244, 255); }
    static QColor green()   { return QColor(52, 211, 153); }
    static QColor amber()   { return QColor(245, 158, 11); }
    static QColor red()     { return QColor(239, 68, 68); }
    static QColor text()    { return QColor(228, 235, 245); }
    static QColor dim()     { return QColor(112, 130, 152); }
    static QColor dimmer()  { return QColor(70, 85, 105); }
};

inline QFont uiFont(int px, bool bold = false) {
    QFont f;                        // 不指定族, 保证中文可显
    f.setPixelSize(px);
    f.setBold(bold);
    f.setStyleHint(QFont::TypeWriter);
    return f;
}
inline QFont uiFontSp(int px, bool bold, qreal sp) {
    QFont f = uiFont(px, bold);
    f.setLetterSpacing(QFont::AbsoluteSpacing, sp);
    return f;
}

inline void grid(QPainter& p, const QRectF& r, qreal step, const QColor& col) {
    p.save();
    p.setPen(QPen(col, 1));
    for (qreal x = r.left(); x <= r.right(); x += step)
        p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()));
    for (qreal y = r.top(); y <= r.bottom(); y += step)
        p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y));
    p.restore();
}

// 发光圆角面板 (fill 支持纯色或渐变)
inline void glowPanel(QPainter& p, const QRectF& r, qreal rad, const QBrush& fill,
                      const QColor& glow, qreal glowW = 10) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    for (int i = (int)glowW; i >= 1; --i) {
        QColor g = glow;
        g.setAlpha((int)(glow.alpha() * (i / glowW) * 0.20));
        p.setPen(QPen(g, i * 2.0));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(r.adjusted(-i, -i, i, i), rad + i, rad + i);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(fill);
    p.drawRoundedRect(r, rad, rad);
    p.restore();
}

// HUD 四角括号
inline void brackets(QPainter& p, const QRectF& r, qreal len, const QColor& col, qreal w = 2.0) {
    p.save();
    p.setPen(QPen(col, w, Qt::SolidLine, Qt::FlatCap));
    p.drawLine(QPointF(r.left(),  r.top()),    QPointF(r.left() + len, r.top()));
    p.drawLine(QPointF(r.left(),  r.top()),    QPointF(r.left(), r.top() + len));
    p.drawLine(QPointF(r.right(), r.top()),    QPointF(r.right() - len, r.top()));
    p.drawLine(QPointF(r.right(), r.top()),    QPointF(r.right(), r.top() + len));
    p.drawLine(QPointF(r.left(),  r.bottom()), QPointF(r.left() + len, r.bottom()));
    p.drawLine(QPointF(r.left(),  r.bottom()), QPointF(r.left(), r.bottom() - len));
    p.drawLine(QPointF(r.right(), r.bottom()), QPointF(r.right() - len, r.bottom()));
    p.drawLine(QPointF(r.right(), r.bottom()), QPointF(r.right(), r.bottom() - len));
    p.restore();
}

//------------------------------------------------------------------------------
// 顶栏: 品牌 + 分段模式切换(动画高亮) + 状态
//------------------------------------------------------------------------------
class TopBar : public QWidget {
public:
    explicit TopBar(QWidget* parent = nullptr) : QWidget(parent) {
        setFixedHeight(58);
        items_ << QStringLiteral("M1 全景视图")
               << QStringLiteral("M2 网流演示")
               << QStringLiteral("M3 智能驾驶");
        anim_ = new QVariantAnimation(this);
        anim_->setDuration(340);
        anim_->setEasingCurve(QEasingCurve::OutCubic);
        connect(anim_, &QVariantAnimation::valueChanged, this,
                [this](const QVariant& v) { hl_ = v.toReal(); update(); });
    }
    std::function<void(int)> onSelect;
    void setStatus(const QString& s) { status_ = s; update(); }
    void setActive(int i) {
        if (i < 0 || i >= items_.size()) return;
        cur_ = i;
        anim_->stop();
        anim_->setStartValue(hl_);
        anim_->setEndValue((qreal)i);
        anim_->start();
        update();
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const int W = width(), H = height();
        QLinearGradient g(0, 0, 0, H);
        g.setColorAt(0, C::panelHi());
        g.setColorAt(1, C::bg2());
        p.fillRect(0, 0, W, H, g);
        p.setPen(QPen(QColor(34, 211, 238, 130), 2));
        p.drawLine(0, 1, W, 1);
        p.setPen(QPen(C::line(), 1));
        p.drawLine(0, H - 1, W, H - 1);

        // 品牌
        p.setPen(C::cyan());
        p.setFont(uiFontSp(18, true, 3.0));
        p.drawText(QRectF(24, 0, 200, H), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("ADAS"));
        p.setPen(C::dim());
        p.setFont(uiFontSp(11, false, 2.0));
        p.drawText(QRectF(92, 0, 300, H), Qt::AlignVCenter | Qt::AlignLeft,
                   QStringLiteral("CONTROL CONSOLE"));

        // 分段(自适应宽度: 给右侧状态区留 330px, 窄屏下也不会遮挡 FPS)
        const qreal gap = 12, segH = 38;
        const qreal segW = qBound(110.0,
                                  (W - 660.0 - (items_.size() - 1) * gap) / items_.size(),
                                  180.0);
        const qreal totW = items_.size() * segW + (items_.size() - 1) * gap;
        const qreal x0 = (W - totW) / 2.0, y0 = (H - segH) / 2.0;
        {
            QRectF hr(x0 + hl_ * (segW + gap), y0, segW, segH);
            glowPanel(p, hr, 9, QColor(17, 30, 44), QColor(34, 211, 238, 220), 10);
            p.setPen(QPen(C::cyan(), 1.6));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(hr, 9, 9);
        }
        for (int i = 0; i < items_.size(); ++i) {
            QRectF r(x0 + i * (segW + gap), y0, segW, segH);
            const bool on = (std::fabs(hl_ - i) < 0.5);
            QRectF nz(r.left() + 13, r.top() + 10, 18, 18);
            p.setPen(on ? C::cyan() : C::dimmer());
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(nz, 4, 4);
            p.setFont(uiFont(11, true));
            p.drawText(nz, Qt::AlignCenter, QString::number(i + 1));
            p.setPen(on ? C::text() : C::dim());
            p.setFont(uiFontSp(13, on, 1.0));
            p.drawText(r.adjusted(34, 0, 0, 0), Qt::AlignVCenter | Qt::AlignLeft, items_[i]);
        }
        // 右侧状态
        p.setFont(uiFont(11));
        p.setPen(C::green());
        p.drawText(QRectF(W - 330, 0, 314, H), Qt::AlignVCenter | Qt::AlignRight,
                   status_.isEmpty() ? QStringLiteral("● LINK OK") : status_);
    }
    void mousePressEvent(QMouseEvent* e) override {
        const qreal gap = 12, segH = 38;
        const qreal segW = qBound(110.0,
                                  (width() - 660.0 - (items_.size() - 1) * gap) / items_.size(),
                                  180.0);
        const qreal totW = items_.size() * segW + (items_.size() - 1) * gap;
        const qreal x0 = (width() - totW) / 2.0, y0 = (height() - segH) / 2.0;
        for (int i = 0; i < items_.size(); ++i) {
            QRectF r(x0 + i * (segW + gap), y0, segW, segH);
            if (r.contains(e->pos())) { if (onSelect) onSelect(i); break; }
        }
    }
private:
    QStringList items_;
    int cur_ = 1;
    qreal hl_ = 1.0;
    QString status_;
    QVariantAnimation* anim_ = nullptr;
};

//------------------------------------------------------------------------------
// 帧显示控件: 高质感边框 + 标题胶囊
//------------------------------------------------------------------------------
class FrameView : public AdasViewBase {
public:
    explicit FrameView(const QString& title = QString(), const QString& sub = QString(),
                       QWidget* parent = nullptr)
        : AdasViewBase(parent), title_(title), sub_(sub) {}
    void setImage(const QImage& img) { img_ = img; update(); }
    // 推理叠加: 车道线 + 检测框(带类别标签/置信度), 默认关
    //   tsec: 动画时基 (红绿灯框锁存/闪烁用; <0 表示不变)
    void setInferOverlay(const std::vector<adas::DetBox>& d,
                         const std::vector<std::vector<adas::Pt2>>& lanes,
                         const int lt[2], bool show, float tsec = -1.0f) {
        dets_ = d; lanes_ = lanes;
        lt_[0] = lt ? lt[0] : 0; lt_[1] = lt ? lt[1] : 0;
        show_dets_ = show;
        if (tsec >= 0.0f) tsec_ = tsec;
        update();
    }
protected:
    ADAS_VIEW_PAINT() {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setRenderHint(QPainter::SmoothPixmapTransform, false);   // 放大用最近邻(大屏最省)
        const QRectF full(0, 0, width(), height());
        p.fillRect(full, C::bg());                                 // 去掉满屏网格(实测更省)
        const QRectF dst = imageRect();
        if (!img_.isNull()) p.drawImage(dst, img_);
        if (show_dets_) drawInfer(p, dst);
        QRectF fr = full.adjusted(6, 6, -6, -6);
        brackets(p, fr, 26, QColor(34, 211, 238, 180), 2.0);
        if (!title_.isEmpty()) {
            p.setRenderHint(QPainter::Antialiasing, true);         // 小面积圆角胶囊: 保留 AA
            p.setFont(uiFontSp(12, true, 1.0));
            qreal tw = p.fontMetrics().horizontalAdvance(title_) + 26;
            QRectF chip(fr.left() + 12, fr.top() + 12, tw, 26);
            glowPanel(p, chip, 6, QColor(11, 20, 31, 225), QColor(34, 211, 238, 120), 8);
            p.setPen(C::cyanHi());
            p.drawText(chip, Qt::AlignCenter, title_);
            p.setRenderHint(QPainter::Antialiasing, false);
            if (!sub_.isEmpty()) {
                p.setPen(C::dim());
                p.setFont(uiFont(11));
                p.drawText(QRectF(chip.right() + 10, chip.top(), 460, chip.height()),
                           Qt::AlignVCenter | Qt::AlignLeft, sub_);
            }
        }
    }
private:
    QRectF imageRect() const {
        QRectF full(0, 0, width(), height());
        if (img_.isNull()) return full;
        QSizeF sz = img_.size();
        sz.scale(full.size(), Qt::KeepAspectRatio);
        QRectF d(0, 0, sz.width(), sz.height());
        d.moveCenter(full.center());
        return d;
    }
    void drawInfer(QPainter& p, const QRectF& dst) {
        // 红绿灯框锁存: 检测消失后保持 5s; 检测中=闪烁框, 锁存期=暗框
        bool tl_now = false;
        for (const auto& b : dets_) if (b.cat == 4) { tl_now = true; break; }
        if (tl_now) {
            tl_keep_.clear();
            for (const auto& b : dets_) if (b.cat == 4) tl_keep_.push_back(b);
            tl_keep_t_ = tsec_;
        }
        const float tl_age   = tsec_ - tl_keep_t_;
        const bool  tl_hold  = tl_age < 5.0f;      // 锁存期 (含本帧)
        const bool  tl_fresh = tl_age < 0.30f;     // 本帧检测中

        // 车道线: 0外左 1内左 2内右 3外右
        //   默认虚线(绿); 检测到红绿灯/锁存期内 -> 实线(红) —— 与右列/3D 同规则
        for (int i = 0; i < 4 && i < (int)lanes_.size(); ++i) {
            const bool inner = (i == 1 || i == 2);
            const bool solid = inner && tl_hold;
            QColor lc = !inner ? QColor(120, 145, 170, 200)
                      : solid  ? QColor(239, 99, 99, 235)
                               : QColor(52, 211, 153, 235);
            p.setPen(QPen(lc, std::max(2.0, dst.width() / 320.0)));
            const auto& pts = lanes_[i];
            for (size_t j = 1; j < pts.size(); ++j) {
                if (!solid && (j % 2 == 0)) continue;   // 虚线: 隔段画
                p.drawLine(QPointF(dst.left() + pts[j-1].x / (float)iew_ * dst.width(),
                                   dst.top()  + pts[j-1].y / (float)ieh_ * dst.height()),
                           QPointF(dst.left() + pts[j].x / (float)iew_ * dst.width(),
                                   dst.top()  + pts[j].y / (float)ieh_ * dst.height()));
            }
        }
        // 检测框 + 类别标签 (红绿灯单独画: 锁存 + 闪烁)
        const bool blink = fmodf(tsec_, 0.5f) < 0.30f;
        p.setFont(uiFont(10, true));
        auto drawOne = [&](const adas::DetBox& b, int alpha) {
            QRectF r(dst.left() + b.x / (float)iew_ * dst.width(),
                     dst.top()  + b.y / (float)ieh_ * dst.height(),
                     b.w / (float)iew_ * dst.width(),
                     b.h / (float)ieh_ * dst.height());
            QColor bc = (b.cat == 4) ? QColor(90, 220, 130)
                      : (b.cat == 2) ? QColor(60, 214, 190)
                      : (b.cat == 1) ? QColor(245, 176, 40)
                                     : QColor(255, 92, 60);
            bc.setAlpha(alpha);
            p.setPen(QPen(bc, 2));
            p.setBrush(Qt::NoBrush);
            p.drawRect(r);
            if (!b.label.empty()) {
                const QString lb = QString::fromStdString(b.label);
                const qreal tw = p.fontMetrics().horizontalAdvance(lb) + 10;
                QRectF chip(r.left(), std::max(dst.top(), r.top() - 18.0), tw, 16);
                p.setPen(Qt::NoPen);
                p.setBrush(QColor(bc.red(), bc.green(), bc.blue(), alpha >= 255 ? 215 : 130));
                p.drawRoundedRect(chip, 3, 3);
                p.setPen(QColor(10, 14, 20));
                p.drawText(chip, Qt::AlignCenter, lb);
                p.setPen(QPen(bc, 2));
            }
        };
        for (const auto& b : dets_) {
            if (b.cat == 4) continue;
            drawOne(b, 255);
        }
        if (tl_hold) {
            for (const auto& b : tl_keep_)
                drawOne(b, tl_now ? 255 : 120);        // 锁存期: 暗框保持
            if (tl_fresh && blink) {                   // 检测中: 闪烁外框 (2Hz)
                for (const auto& b : tl_keep_) {
                    QRectF r(dst.left() + b.x / (float)iew_ * dst.width() - 3,
                             dst.top()  + b.y / (float)ieh_ * dst.height() - 3,
                             b.w / (float)iew_ * dst.width() + 6,
                             b.h / (float)ieh_ * dst.height() + 6);
                    p.setPen(QPen(QColor(52, 211, 153, 235), 3));
                    p.setBrush(Qt::NoBrush);
                    p.drawRect(r);
                }
            }
        }
    }
    QImage img_;
    QString title_, sub_;
    std::vector<adas::DetBox> dets_;
    std::vector<std::vector<adas::Pt2>> lanes_;
    int lt_[2] = { 0, 0 };
    bool show_dets_ = false;
    int iew_ = 640, ieh_ = 360;
    float tsec_ = 0.0f;                              // 动画时基 (红绿灯框锁存/闪烁)
    std::vector<adas::DetBox> tl_keep_;              // 红绿灯框锁存
    float tl_keep_t_ = -1e9f;                        // 上次检测到红绿灯框的时刻
};

//------------------------------------------------------------------------------
// 发光按钮 (悬停/按下动画) —— "智驾启动"
//------------------------------------------------------------------------------
class GlowButton : public QWidget {
public:
    explicit GlowButton(const QString& text, QWidget* parent = nullptr)
        : QWidget(parent), text_(text) {
        setCursor(Qt::PointingHandCursor);
        an_ = new QVariantAnimation(this);
        an_->setDuration(170);
        an_->setEasingCurve(QEasingCurve::OutCubic);
        connect(an_, &QVariantAnimation::valueChanged, this,
                [this](const QVariant& v) { t_ = v.toReal(); update(); });
    }
    std::function<void()> onClick;
protected:
    void enterEvent(QEvent*) override { anim(1.0); }
    void leaveEvent(QEvent*) override { anim(0.0); }
    void mousePressEvent(QMouseEvent*) override { press_ = true; update(); }
    void mouseReleaseEvent(QMouseEvent* e) override {
        const bool was = press_;
        press_ = false;
        update();
        if (was && rect().contains(e->pos()) && onClick) onClick();
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        QRectF r = rect().adjusted(4, 4, -4, -4);
        const qreal k = t_;
        QColor glow = C::cyan();
        glow.setAlpha((int)(70 + 130 * k));
        QLinearGradient g(r.topLeft(), r.bottomRight());
        g.setColorAt(0, QColor(27, 52, 74, 238));
        g.setColorAt(1, QColor(13, 25, 39, 238));
        glowPanel(p, r, 13, g, glow, 13 + 7 * k);
        p.setPen(QPen(QColor(34, 211, 238, (int)(150 + 100 * k)), 2.0));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(r, 13, 13);
        const int fs = (int)std::max(12.0f, std::min(21.0f, height() * 0.40f));
        p.setPen(k > 0.5 ? C::cyanHi() : C::text());
        p.setFont(uiFontSp(fs, true, fs * 0.12f));
        p.drawText(r.adjusted(0, 0, -26, 0), Qt::AlignCenter, text_);
        QPolygonF a;
        const qreal ax = r.right() - std::max(20.0, height() * 0.45), ay = r.center().y();
        const qreal asz = std::max(6.0, height() * 0.12);
        a << QPointF(ax, ay - asz) << QPointF(ax + asz * 1.5, ay) << QPointF(ax, ay + asz);
        p.setPen(Qt::NoPen);
        p.setBrush(k > 0.5 ? C::cyanHi() : C::dim());
        p.drawPolygon(a);
    }
private:
    void anim(qreal to) { an_->stop(); an_->setStartValue(t_); an_->setEndValue(to); an_->start(); }
    QString text_;
    qreal t_ = 0.0;
    bool press_ = false;
    QVariantAnimation* an_ = nullptr;
};

//------------------------------------------------------------------------------
// 图像增强设置面板 (M1 页; "增强设置"按钮开关, 默认收起)
//   每路: [关闭][自动][手动] + 手动档位(原图/夜间/隧道/大雾/逆光)
//------------------------------------------------------------------------------
class EnhPanel : public QWidget {
public:
    explicit EnhPanel(QWidget* parent = nullptr) : QWidget(parent) {
        setFixedWidth(336);
        for (int i = 0; i < 3; ++i) { ctl_[i] = 0; man_[i] = 1; sc_[i] = -1; }
    }
    std::function<void(int, int, int)> onSet;   // (stream, ctl, manual)
    void setScene(int s, int sc) {
        if (s < 0 || s > 2) return;
        if (sc_[s] != sc) { sc_[s] = sc; update(); }
    }
    void syncState(int s, int c, int m) {
        if (s < 0 || s > 2) return;
        if (ctl_[s] != c || man_[s] != m) { ctl_[s] = c; man_[s] = m; update(); }
    }
protected:
    void mousePressEvent(QMouseEvent* e) override {
        const QPointF pt = e->localPos();
        for (int i = 0; i < 3; ++i) {
            for (int b = 0; b < 3; ++b)
                if (btnR(i, b).contains(pt)) { setCtl(i, b); return; }
            if (ctl_[i] == 2)
                for (int c = 0; c < 5; ++c)
                    if (chipR(i, c).contains(pt)) { man_[i] = c; if (onSet) onSet(i, 2, c); update(); return; }
        }
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const QRectF r = rect().adjusted(0, 0, -1, -1);
        QLinearGradient g(r.topLeft(), r.bottomRight());
        g.setColorAt(0, QColor(17, 28, 43, 244));
        g.setColorAt(1, QColor(10, 17, 27, 244));
        glowPanel(p, r, 14, g, C::cyan(), 10);
        p.setPen(QPen(QColor(34, 211, 238, 70), 1.5));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(r, 14, 14);
        p.setPen(C::text());
        p.setFont(uiFont(17, true));
        p.drawText(QPointF(20, 34), QString::fromUtf8("\u56fe\u50cf\u589e\u5f3a\u8bbe\u7f6e"));
        p.setPen(C::dim());
        p.setFont(uiFont(11, false));
        p.drawText(QPointF(20, 54), QString::fromUtf8("\u6bcf\u8def\u72ec\u7acb \u00b7 \u81ea\u52a8/\u624b\u52a8 \u00b7 \u9ed8\u8ba4\u5173\u95ed"));
        for (int i = 0; i < 3; ++i) {
            const qreal y = rowY(i);
            const qreal h = (ctl_[i] == 2 ? 134.0 : 98.0);
            p.setPen(QPen(QColor(44, 62, 84, 160), 1.0));
            p.setBrush(QColor(13, 22, 34, 205));
            p.drawRoundedRect(QRectF(8, y, width() - 16, h), 10, 10);
            p.setPen(ctl_[i] ? C::text() : QColor(150, 165, 185));
            p.setFont(uiFont(14, true));
            p.drawText(QPointF(24, y + 26), QString::fromUtf8(nName(i)));
            p.setPen(C::dim());
            p.setFont(uiFont(11, false));
            p.drawText(QPointF(24, y + 44), QString::fromUtf8(nSub(i)));
            const QColor dot = (ctl_[i] == 1) ? C::cyan()
                             : (ctl_[i] == 2 ? QColor(94, 234, 212) : QColor(70, 84, 100));
            p.setPen(Qt::NoPen);
            p.setBrush(dot);
            p.drawEllipse(QPointF(width() - 24, y + 21), 5, 5);
            p.setPen(C::dim());
            p.setFont(uiFont(12, false));
            p.drawText(QRectF(120, y + 8, width() - 156, 22), Qt::AlignRight | Qt::AlignVCenter, curText(i));
            for (int b = 0; b < 3; ++b) {
                const QRectF rr = btnR(i, b);
                const bool on = (ctl_[i] == b);
                QLinearGradient bg(rr.topLeft(), rr.bottomRight());
                if (on) { bg.setColorAt(0, QColor(27, 52, 74, 240)); bg.setColorAt(1, QColor(13, 25, 39, 240)); }
                else    { bg.setColorAt(0, QColor(18, 28, 41, 220)); bg.setColorAt(1, QColor(12, 19, 30, 220)); }
                p.setBrush(bg);
                p.setPen(QPen(on ? QColor(34, 211, 238, 235) : QColor(56, 76, 99, 170), on ? 2.0 : 1.2));
                p.drawRoundedRect(rr, 17, 17);
                p.setPen(on ? C::cyanHi() : C::dim());
                p.setFont(uiFont(13, on));
                p.drawText(rr, Qt::AlignCenter, QString::fromUtf8(nBtn(b)));
            }
            if (ctl_[i] == 2) {
                for (int c = 0; c < 5; ++c) {
                    const QRectF cr = chipR(i, c);
                    const bool on = (man_[i] == c);
                    p.setBrush(on ? QColor(17, 40, 56, 240) : QColor(15, 23, 35, 220));
                    p.setPen(QPen(on ? QColor(34, 211, 238, 230) : QColor(52, 70, 92, 170), on ? 1.8 : 1.0));
                    p.drawRoundedRect(cr, 14, 14);
                    p.setPen(on ? C::cyanHi() : C::dim());
                    p.setFont(uiFont(12, on));
                    p.drawText(cr, Qt::AlignCenter, QString::fromUtf8(nChip(c)));
                }
            }
        }
    }
private:
    static const char* nName(int i) {
        static const char* v[3] = {
            "\u53f3\u4e0b\u00b7\u4ee5\u592a\u7f51\u53e3",  // 右下·以太网口
            "\u53f3\u4e0a\u00b7\u524d\u89c6",             // 右上·前视
            "\u5de6\u4e0b\u00b7\u540e\u89c6"              // 左下·后视
        };
        return (i >= 0 && i < 3) ? v[i] : v[0];
    }
    static const char* nSub(int i) {
        static const char* v[3] = {
            "M2 \u4ee5\u592a\u7f51\u955c\u50cf",           // M2 以太网镜像
            "M1 \u53f3\u4e0a + M3 \u524d\u89c6",           // M1 右上 + M3 前视
            "M1 \u5de6\u4e0b + M3 \u540e\u89c6"            // M1 左下 + M3 后视
        };
        return (i >= 0 && i < 3) ? v[i] : v[0];
    }
    static const char* nBtn(int b) {
        static const char* v[3] = { "\u5173\u95ed", "\u81ea\u52a8", "\u624b\u52a8" };
        return (b >= 0 && b < 3) ? v[b] : v[0];
    }
    static const char* nChip(int c) {
        static const char* v[5] = { "\u539f\u56fe", "\u591c\u95f4", "\u96a7\u9053", "\u5927\u96fe", "\u9006\u5149" };
        return (c >= 0 && c < 5) ? v[c] : v[0];
    }
    static const char* nScene(int sc) {
        static const char* v[7] = {
            "\u767d\u5929", "\u591c\u95f4", "\u96a7\u9053\u4e2d",
            "\u51fa\u96a7\u9053", "\u5927\u96fe", "\u9006\u5149", "\u8fdb\u96a7\u9053"
        };
        return (sc >= 0 && sc < 7) ? v[sc] : v[0];
    }
    QString curText(int i) const {
        const char* t;
        if (ctl_[i] == 0)      t = "\u5173\u95ed";                                  // 关闭
        else if (ctl_[i] == 1) t = nScene(sc_[i]);
        else                   t = nChip((man_[i] >= 0 && man_[i] < 5) ? man_[i] : 0);
        return QString::fromUtf8("\u5f53\u524d: ") + QString::fromUtf8(t);          // "当前: "
    }
    qreal rowY(int row) const {
        qreal y = 66;
        for (int i = 0; i < row && i < 3; ++i) y += (ctl_[i] == 2 ? 144.0 : 108.0);
        return y;
    }
    QRectF btnR(int i, int b) const { return QRectF(24 + b * 100, rowY(i) + 62, 92, 34); }
    QRectF chipR(int i, int c) const { return QRectF(24 + c * 58, rowY(i) + 104, 52, 28); }
    void setCtl(int i, int b) {
        if (ctl_[i] == b) return;
        ctl_[i] = b;
        if (onSet) onSet(i, b, man_[i]);
        update();
    }
    int ctl_[3], man_[3], sc_[3];
};

//------------------------------------------------------------------------------
// 音量控制胶囊 (M1 页: 图像增强按钮下方; [-] 拖动条 [+] 调播放音量)
//------------------------------------------------------------------------------
class VolChip : public QWidget {
public:
    explicit VolChip(QWidget* parent = nullptr) : QWidget(parent) {
        setFixedSize(138, 38);
        setCursor(Qt::PointingHandCursor);
    }
    std::function<void(int)> onSet;          // 0..100
    int val() const { return val_; }
    void setVal(int v, bool notify = true) {
        v = std::max(0, std::min(100, v));
        if (v == val_) { update(); return; }
        val_ = v;
        update();
        if (notify && onSet) onSet(val_);
    }
protected:
    void mousePressEvent(QMouseEvent* e) override {
        const QPointF pt = e->localPos();
        if (minusR().contains(pt)) { setVal(val_ - 5); return; }
        if (plusR().contains(pt))  { setVal(val_ + 5); return; }
        setFromX(pt.x());          // 其余区域: 点哪设哪(按位置)
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (e->buttons() & Qt::LeftButton) {
            const QPointF pt = e->localPos();
            if (pt.x() > minusR().right() && pt.x() < plusR().left()) setFromX(pt.x());
        }
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const QRectF r = rect().adjusted(1, 1, -1, -1);
        glowPanel(p, r, 19, QColor(13, 20, 30, 225), C::dimmer(), 3);
        p.setPen(C::dim());
        p.setFont(uiFont(13, false));
        p.drawText(minusR(), Qt::AlignCenter, QString::fromUtf8("\u2212"));   // −
        p.drawText(plusR(), Qt::AlignCenter, "+");
        const QRectF br = barR();
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(30, 44, 60, 230));
        p.drawRoundedRect(br, br.height() * 0.5, br.height() * 0.5);
        QRectF fill = br;
        fill.setWidth(br.width() * val_ / 100.0);
        if (fill.width() > 1.0) {
            p.setBrush(C::cyan());
            p.drawRoundedRect(fill, fill.height() * 0.5, fill.height() * 0.5);
        }
        p.setPen(C::text());
        p.setFont(uiFont(10, true));
        p.drawText(QRectF(br.left(), 3, br.width(), 13), Qt::AlignCenter,
                   QString::fromUtf8("\u97f3\u91cf %1%").arg(val_));   // 音量 N%
    }
private:
    QRectF minusR() const { return QRectF(5, 6, 24, 26); }
    QRectF plusR()  const { return QRectF(width() - 29, 6, 24, 26); }
    QRectF barR()   const { return QRectF(34, 24, width() - 68, 8); }
    void setFromX(qreal x) {
        const QRectF br = barR();
        const qreal t = std::max(0.0, std::min(1.0, (x - br.left()) / br.width()));
        setVal((int)qRound(t * 100.0));
    }
    int val_ = 60;
};

//------------------------------------------------------------------------------
// M1 页: 2x2 合成图 + 可收起的图像增强设置面板
//------------------------------------------------------------------------------
class M1Page : public QWidget {
public:
    explicit M1Page(QWidget* parent = nullptr) : QWidget(parent) {
        view_ = new FrameView(QString(), QString(), this);
        panel_ = new EnhPanel(this);
        panel_->hide();
        btn_ = new GlowButton(QString::fromUtf8("\u56fe\u50cf\u589e\u5f3a"), this);   // 图像增强
        btn_->setFixedSize(138, 38);
        btn_->onClick = [this]() { togglePanel(); };
        vol_ = new VolChip(this);                                                     // 音量(按钮下方)
        vol_->onSet = [this](int v) { if (onVolume) onVolume(v); };
    }
    FrameView* view() { return view_; }
    EnhPanel* panel() { return panel_; }
    VolChip*  vol() { return vol_; }
    std::function<void(int)> onVolume;   // 音量回调 (0..100)
protected:
    void resizeEvent(QResizeEvent*) override {
        view_->setGeometry(rect());
        btn_->move(width() - 154, 12);
        vol_->move(width() - 154, 58);
        panel_->setGeometry(width() - 352, 104, 336, std::max(240, height() - 122));
        panel_->raise();
        vol_->raise();
        btn_->raise();
    }
private:
    void togglePanel() {
        const bool show = !panel_->isVisible();
        panel_->setVisible(show);
        if (show) panel_->raise();
        vol_->raise();
        btn_->raise();
    }
    FrameView* view_;
    EnhPanel* panel_;
    GlowButton* btn_;
    VolChip* vol_;
};

//------------------------------------------------------------------------------
// 小开关胶囊 (推理叠加开关等)
//------------------------------------------------------------------------------
class ToggleChip : public QWidget {
public:
    explicit ToggleChip(const QString& text, QWidget* parent = nullptr)
        : QWidget(parent), text_(text) {
        setCursor(Qt::PointingHandCursor);
        setFixedSize(76, 26);
    }
    bool on() const { return on_; }
    std::function<void(bool)> onToggle;
protected:
    void mousePressEvent(QMouseEvent*) override {
        on_ = !on_;
        update();
        if (onToggle) onToggle(on_);
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        QRectF r = rect().adjusted(1, 1, -1, -1);
        const qreal rad = r.height() * 0.5;
        QColor ac = on_ ? C::cyan() : C::dimmer();
        glowPanel(p, r, rad, on_ ? QColor(17, 40, 56, 238) : QColor(13, 20, 30, 225), ac, on_ ? 9 : 3);
        p.setPen(on_ ? C::cyanHi() : C::dim());
        p.setFont(uiFont(11, on_));
        p.drawText(r, Qt::AlignCenter, text_);
    }
private:
    QString text_;
    bool on_ = false;
};

//------------------------------------------------------------------------------
// 鸟瞰感知视图 (前后视真实渲染)
//------------------------------------------------------------------------------
class BevView : public AdasViewBase {
public:
    explicit BevView(QWidget* parent = nullptr) : AdasViewBase(parent) {}
    void setData(const adas::Output& o,
                 const std::vector<adas::DetBox>& fd,
                 const std::vector<std::vector<adas::Pt2>>& fl,
                 const std::vector<adas::DetBox>& rd,
                 const std::vector<std::vector<adas::Pt2>>& rl,
                 const int lt[2],
                 const adas::BevCalib& cal, float tsec, int iw, int ih) {
        o_ = o; fd_ = fd; fl_ = fl; rd_ = rd; rl_ = rl;
        lt_[0] = lt ? lt[0] : 0; lt_[1] = lt ? lt[1] : 0;
        cal_ = cal; tsec_ = tsec; iw_ = iw; ih_ = ih;
        update();
    }
    void setForward(bool v) { fwd_ = v; update(); }     // true: 前方透视+后方带(M3 右列)
    void setWarn(const QString& s, float tsec) { warn_ = s; wt_ = tsec; update(); }   // 报警横幅
protected:
    ADAS_VIEW_PAINT() {
        QPainter p(this);
        adas::QtCanvas cv(&p, width(), height());
        if (fwd_)
            adas::render_map_fwd(cv, o_, fd_, fl_, lt_, rd_, cal_, tsec_, iw_, ih_);
        else
            adas::render_bev(cv, o_, fd_, fl_, rd_, rl_, cal_, tsec_, iw_, ih_);
        // 报警横幅(闪烁)
        if (!warn_.isEmpty()) {
            const bool on = fmodf(wt_, 0.7f) < 0.45f;
            QRectF r(10, height() * 0.12, width() - 20.0, 30);   // 下移: 不遮压顶部红绿灯/限速牌徽标
            p.setRenderHint(QPainter::Antialiasing, true);
            p.setPen(Qt::NoPen);
            p.setBrush(on ? QColor(198, 44, 44, 235) : QColor(120, 30, 30, 235));
            p.drawRoundedRect(r, 7, 7);
            p.setPen(QColor(255, 255, 255));
            p.setFont(uiFont(13, true));
            p.drawText(r, Qt::AlignCenter, warn_);
            p.setRenderHint(QPainter::Antialiasing, false);
        }
    }
private:
    adas::Output o_;
    std::vector<adas::DetBox> fd_, rd_;
    std::vector<std::vector<adas::Pt2>> fl_, rl_;
    int lt_[2] = { 0, 0 };
    QString warn_;
    float wt_ = 0.0f;
    adas::BevCalib cal_;
    float tsec_ = 0.0f;
    int iw_ = 640, ih_ = 360;
    bool fwd_ = false;
};

//------------------------------------------------------------------------------
// 第三人称感知视图 (全屏; appear 0..1 出场动画)
//------------------------------------------------------------------------------
class ChaseView : public AdasViewBase {
public:
    explicit ChaseView(QWidget* parent = nullptr) : AdasViewBase(parent) {
        an_ = new QVariantAnimation(this);
        an_->setDuration(1500);
        an_->setEasingCurve(QEasingCurve::OutCubic);
        connect(an_, &QVariantAnimation::valueChanged, this,
                [this](const QVariant& v) { appear_ = v.toReal(); update(); });
        connect(an_, &QVariantAnimation::finished, this, [this]() { running_ = false; if (onDone) onDone(); });
    }
    void setData(const adas::Output& o,
                 const std::vector<adas::DetBox>& fd,
                 const std::vector<std::vector<adas::Pt2>>& fl,
                 const std::vector<adas::DetBox>& rd,
                 const std::vector<std::vector<adas::Pt2>>& rl,
                 const int lt[2],
                 const adas::BevCalib& cal, float tsec) {
        o_ = o; fd_ = fd; fl_ = fl; rd_ = rd; rl_ = rl;
        lt_[0] = lt ? lt[0] : 0; lt_[1] = lt ? lt[1] : 0;
        cal_ = cal; tsec_ = tsec;
        update();
    }
    void start() {
        running_ = true;
        an_->stop();
        an_->setStartValue(0.0);
        an_->setEndValue(1.0);
        an_->start();
    }
    void settle() { running_ = false; an_->stop(); appear_ = 1.0; update(); }
    std::function<void()> onDone;
protected:
    ADAS_VIEW_PAINT() {
        QPainter p(this);
        adas::QtCanvas cv(&p, width(), height(), true, true);   // 3D: 圆角模型需要 AA
        adas::render_chase(cv, o_, fd_, fl_, rd_, rl_, lt_, cal_, tsec_,
                           running_ ? appear_ : 1.0f, 640, 360);
    }
private:
    adas::Output o_;
    std::vector<adas::DetBox> fd_, rd_;
    std::vector<std::vector<adas::Pt2>> fl_, rl_;
    int lt_[2] = { 0, 0 };
    adas::BevCalib cal_;
    float tsec_ = 0.0f;
    float appear_ = 1.0f;
    bool  running_ = false;
    QVariantAnimation* an_ = nullptr;
};

//------------------------------------------------------------------------------
// M3 页: 左列(70%) 前目/后目(各带"推理"开关) + 右列(30%) 车道鸟瞰 + 顶部小启动按钮
//------------------------------------------------------------------------------
class MonoPage : public QWidget {
public:
    explicit MonoPage(QWidget* parent = nullptr) : QWidget(parent) {
        front_  = new FrameView(QStringLiteral("前视 · cmos2"), QStringLiteral("FORWARD"), this);
        rear_   = new FrameView(QStringLiteral("后视 · cmos4"), QStringLiteral("REAR"), this);
        bay_    = new BevView(this);
        bay_->setForward(true);                        // M3 右列: 前方透视 + 后方带
        btn_    = new GlowButton(QStringLiteral("智驾启动"), this);
        chip_f_ = new ToggleChip(QStringLiteral("推理"), this);
        chip_r_ = new ToggleChip(QStringLiteral("推理"), this);
    }
    FrameView*  front() { return front_; }
    FrameView*  rear()  { return rear_; }
    BevView*    bev()   { return bay_; }
    GlowButton* button() { return btn_; }
    ToggleChip* chipFront() { return chip_f_; }
    ToggleChip* chipRear()  { return chip_r_; }
    // 右列宽(供主窗判断是否用 70:30)
    int rightW() const { return (int)(width() * 0.30); }
    // 鸟瞰里"自车"在 ref 坐标系的位置(过渡光波起点)
    QPoint egoPointIn(QWidget* ref) const {
        if (!bay_) return QPoint(0, 0);
        QPoint tl = bay_->mapTo(ref, QPoint(0, 0));
        return QPoint(tl.x() + bay_->width() / 2, tl.y() + (int)(bay_->height() * 0.52f));
    }
protected:
    void resizeEvent(QResizeEvent*) override {
        const int m = 8, gap = 8;
        const int wl = (int)(width() * 0.70) - m - gap / 2;
        const int xr = m + wl + gap;
        const int wr = width() - xr - m;
        const int hh = (height() - gap - 2 * m) / 2;
        front_->setGeometry(m, m, wl, hh);
        rear_->setGeometry(m, m + hh + gap, wl, hh);
        chip_f_->setGeometry(m + wl - chip_f_->width() - 14, m + 12,
                             chip_f_->width(), chip_f_->height());
        chip_r_->setGeometry(m + wl - chip_r_->width() - 14, m + hh + gap + 12,
                             chip_r_->width(), chip_r_->height());
        chip_f_->raise();
        chip_r_->raise();
        const int bh = 44;
        const int bw = std::max(140, std::min(240, wr - 28));
        btn_->setGeometry(xr + (wr - bw) / 2, m + 6, bw, bh);
        bay_->setGeometry(xr, m + bh + 12, wr, height() - 2 * m - bh - 12);
        btn_->raise();
    }
private:
    FrameView*  front_;
    FrameView*  rear_;
    BevView*    bay_;
    GlowButton* btn_;
    ToggleChip* chip_f_;
    ToggleChip* chip_r_;
};

//------------------------------------------------------------------------------
// 现场标定页: 前/后视相机"车辆中心线"手动对齐 + 实时鸟瞰预览
//   Tab/↑↓ 选择参数;  ←→ 调整(Shift 粗调);  S 保存;  Esc/C 返回
//------------------------------------------------------------------------------
class CalibPage : public AdasViewBase {
public:
    explicit CalibPage(QWidget* parent = nullptr) : AdasViewBase(parent) {
        setFocusPolicy(Qt::StrongFocus);
    }
    std::function<void()> onClose;
    std::function<void()> onSave;
    adas::BevCalib& calib() { return cal_; }
    void setImages(const QImage& f, const QImage& r) { fimg_ = f; rimg_ = r; update(); }
    void setBevData(const adas::Output& o,
                    const std::vector<adas::DetBox>& fd,
                    const std::vector<std::vector<adas::Pt2>>& fl,
                    const std::vector<adas::DetBox>& rd,
                    const std::vector<std::vector<adas::Pt2>>& rl,
                    float tsec, int iw, int ih) {
        o_ = o; fd_ = fd; fl_ = fl; rd_ = rd; rl_ = rl; tsec_ = tsec; iw_ = iw; ih_ = ih;
        update();
    }
protected:
    enum { N_PARAM = 12 };
    float* paramAt(int i) {
        switch (i) {
            case 0: return &cal_.front_cx;
            case 1: return &cal_.front_slope;
            case 2: return &cal_.front_scale;
            case 3: return &cal_.front_horizon;
            case 4: return &cal_.front_reach;
            case 5: return &cal_.rear_cx;
            case 6: return &cal_.rear_slope;
            case 7: return &cal_.rear_scale;
            case 8: return &cal_.rear_horizon;
            case 9: return &cal_.rear_reach;
            case 10: return &cal_.dist_k;          // 距离增益 (3D/M3右列/标定预览共用)
            default: return &cal_.dist_range;       // 显示最远距离 m
        }
    }
    float stepAt(int i) const {
        switch (i) {
            case 1: case 6: return 1.0f;      // slope(像素)
            case 2: case 7: return 0.01f;     // scale
            case 3: case 8: return 0.005f;    // horizon
            case 4: case 9: return 0.02f;     // reach
            case 10: return 0.02f;            // dist_k
            case 11: return 1.0f;             // dist_range (米)
            default:        return 2.0f;      // cx(像素)
        }
    }
    const char* nameAt(int i) const {
        switch (i) {
            case 0: return "前视 中心列 cx";
            case 1: return "前视 倾斜 slope";
            case 2: return "前视 横向 scale";
            case 3: return "前视 地平线 horizon";
            case 4: return "前视 远近 reach";
            case 5: return "后视 中心列 cx";
            case 6: return "后视 倾斜 slope";
            case 7: return "后视 横向 scale";
            case 8: return "后视 地平线 horizon";
            case 9: return "后视 远近 reach";
            case 10: return "距离增益 K (3D/右列)";
            default: return "显示最远距离 m";
        }
    }
    void drawCam(QPainter& p, const QRectF& r, const QImage& img, bool rear, const QString& title) {
        p.fillRect(r, QColor(8, 13, 21));
        QRectF dst = r;
        if (!img.isNull()) {
            QSizeF sz = img.size();
            sz.scale(r.size(), Qt::KeepAspectRatio);
            dst = QRectF(0, 0, sz.width(), sz.height());
            dst.moveCenter(r.center());
            p.setRenderHint(QPainter::SmoothPixmapTransform, true);
            p.drawImage(dst, img);
            // 中心线叠加 (随深度; 可直接横向拖动改 cx)
            const float hz = rear ? cal_.rear_horizon : cal_.front_horizon;
            QPolygonF ln;
            const int N = 48;
            for (int k = 0; k <= N; ++k) {
                const float v = (float)k / N;
                float d = (v - hz) / (1.0f - hz);
                if (d < 0) d = 0; if (d > 1) d = 1;
                float u = adas::bev_center_u(cal_, rear, d, (float)iw_);
                ln << QPointF(dst.left() + (u / iw_) * dst.width(),
                              dst.top() + v * dst.height());
            }
            p.setPen(QPen(QColor(255, 210, 90, 235), 2));
            p.drawPolyline(ln);
            if (!ln.isEmpty()) {
                p.setPen(QPen(QColor(255, 210, 90), 2));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(ln.last(), 6, 6);
            }
        }
        if (rear) rdst_ = dst; else fdst_ = dst;
        p.setPen(QPen(QColor(34, 211, 238, 160), 2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(r);
        p.setPen(C::cyanHi());
        p.setFont(uiFontSp(13, true, 1.0));
        p.drawText(r.adjusted(10, 6, 0, 0), Qt::AlignTop | Qt::AlignLeft, title);
    }

    // 在相机画面上横向拖动 -> 直接设中心列 cx
    void applyDrag(const QPoint& pt) {
        const bool rear = (drag_rear_ == 1);
        const QRectF dst = rear ? rdst_ : fdst_;
        if (dst.width() < 1) return;
        float u = (pt.x() - dst.left()) / dst.width() * (float)iw_;
        if (u < 0) u = 0; if (u > (float)iw_) u = (float)iw_;
        if (rear) { cal_.rear_cx = u;  sel_ = 5; }
        else      { cal_.front_cx = u; sel_ = 0; }
        update();
    }
    void mousePressEvent(QMouseEvent* e) override {
        drag_rear_ = fdst_.contains(e->pos()) ? 0 : (rdst_.contains(e->pos()) ? 1 : -1);
        if (drag_rear_ >= 0) applyDrag(e->pos());
    }
    void mouseMoveEvent(QMouseEvent* e) override { if (drag_rear_ >= 0) applyDrag(e->pos()); }
    void mouseReleaseEvent(QMouseEvent*) override { drag_rear_ = -1; }
    ADAS_VIEW_PAINT() {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const int W = width(), H = height();
        p.fillRect(rect(), C::bg());
        grid(p, QRectF(0, 0, W, H), 40, QColor(26, 40, 58, 90));

        const QRectF pan(12, 12, 396, (qreal)H - 24);
        const QRectF rf(420, 12, 420, 292);
        const QRectF rr(852, 12, 416, 292);
        const QRectF rb(420, 316, 848, (qreal)H - 328);

        // 参数面板
        glowPanel(p, pan, 10, QColor(13, 21, 32, 240), QColor(34, 211, 238, 90), 9);
        p.setPen(C::cyanHi());
        p.setFont(uiFontSp(15, true, 2.0));
        p.drawText(pan.adjusted(16, 14, 0, 0), Qt::AlignTop | Qt::AlignLeft,
                   QStringLiteral("相机标定 · CALIBRATION"));
        p.setPen(C::dim());
        p.setFont(uiFont(11));
        p.drawText(pan.adjusted(16, 40, -10, 0), Qt::AlignTop | Qt::AlignLeft,
                   QStringLiteral("把黄线拖到“车正后方中心线”\n(Tab/↑↓ 选参数, ←→ 调, Shift 粗调)"));
        for (int i = 0; i < N_PARAM; ++i) {
            const bool on = (i == sel_);
            QRectF row(pan.left() + 10, pan.top() + 80 + i * 42, pan.width() - 20, 40);
            if (on) glowPanel(p, row, 7, QColor(20, 36, 52, 230), QColor(34, 211, 238, 170), 8);
            p.setPen(on ? C::text() : C::dim());
            p.setFont(uiFont(13, on));
            p.drawText(row.adjusted(10, 0, 0, 0), Qt::AlignVCenter | Qt::AlignLeft, nameAt(i));
            p.setPen(on ? C::cyanHi() : C::dim());
            p.setFont(uiFont(13, true));
            char b[32]; snprintf(b, sizeof(b), "%.3f", *paramAt(i));
            p.drawText(row.adjusted(0, 0, -12, 0), Qt::AlignVCenter | Qt::AlignRight, b);
        }
        p.setPen(C::dim());
        p.setFont(uiFont(11));
        p.drawText(pan.adjusted(16, 0, -10, -16), Qt::AlignBottom | Qt::AlignLeft,
                   QStringLiteral("S 保存到 bev_calib.ini   Esc/C 返回"));

        // 前后相机 + 中心线
        drawCam(p, rf, fimg_, false, QStringLiteral("前视 · cmos2"));
        drawCam(p, rr, rimg_, true,  QStringLiteral("后视 · cmos4 (偏左, 中心线偏右)"));

        // 鸟瞰预览
        p.save();
        p.setClipRect(rb);
        adas::QtCanvas cv(&p, (int)rb.width(), (int)rb.height());
        p.translate(rb.topLeft());
        adas::render_bev(cv, o_, fd_, fl_, rd_, rl_, cal_, tsec_, iw_, ih_);
        p.restore();
        p.setPen(QPen(QColor(34, 211, 238, 140), 2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(rb);
    }
    bool focusNextPrevChild(bool) override { return false; }   // Tab 留给参数切换
    void keyPressEvent(QKeyEvent* e) override {
        const bool coarse = (e->modifiers() & Qt::ShiftModifier);
        switch (e->key()) {
            case Qt::Key_Tab:
            case Qt::Key_Down: sel_ = (sel_ + 1) % N_PARAM; break;
            case Qt::Key_Up:   sel_ = (sel_ + N_PARAM - 1) % N_PARAM; break;
            case Qt::Key_Left:  *paramAt(sel_) -= stepAt(sel_) * (coarse ? 10.0f : 1.0f); break;
            case Qt::Key_Right: *paramAt(sel_) += stepAt(sel_) * (coarse ? 10.0f : 1.0f); break;
            case Qt::Key_S:     if (onSave) onSave(); break;
            case Qt::Key_C:
            case Qt::Key_Escape: if (onClose) onClose(); return;
            default: break;
        }
        update();
    }
private:
    adas::BevCalib cal_;
    QImage fimg_, rimg_;
    adas::Output o_;
    std::vector<adas::DetBox> fd_, rd_;
    std::vector<std::vector<adas::Pt2>> fl_, rl_;
    float tsec_ = 0.0f;
    int iw_ = 640, ih_ = 360;
    int sel_ = 5;             // 默认选中 rear_cx
    QRectF fdst_, rdst_;
    int drag_rear_ = -1;
};

//------------------------------------------------------------------------------
// 过渡动画层: 抓屏 -> 缩放淡出 + 扫描线 + 中心环 -> 回调切页 -> 收尾
//------------------------------------------------------------------------------
class SweepOverlay : public QWidget {
public:
    explicit SweepOverlay(QWidget* parent) : QWidget(parent) {
        hide();
        setAttribute(Qt::WA_TransparentForMouseEvents, true);
        an_ = new QVariantAnimation(this);
        an_->setDuration(1650);                      // 放长, 保证视觉完整
        an_->setEasingCurve(QEasingCurve::InOutCubic);
        connect(an_, &QVariantAnimation::valueChanged, this, [this](const QVariant& v) {
            k_ = v.toReal();
            if (!mid_done_ && k_ >= 0.62) { mid_done_ = true; if (mid_) mid_(); }
            update();
        });
        connect(an_, &QVariantAnimation::finished, this, [this]() {
            hide();
            if (done_) done_();
        });
    }
    void setOrigin(const QPoint& p) { origin_ = p; }
    void run(QWidget* src, std::function<void()> mid, std::function<void()> done) {
        if (an_->state() == QAbstractAnimation::Running) return;   // 防重入(连点)
        px_ = src->grab();
        mid_ = mid; done_ = done;
        mid_done_ = false; k_ = 0.0;
        if (origin_.isNull()) origin_ = QPoint(src->width() / 2, (int)(src->height() * 0.6));
        setGeometry(src->rect());
        raise(); show();
        an_->stop();
        an_->setStartValue(0.0);
        an_->setEndValue(1.0);
        an_->start();
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const QRectF full(0, 0, width(), height());
        const float diag = std::sqrt((float)(width() * width() + height() * height()));
        const QPointF O(origin_);

        // ---- 1) 抓屏: 轻微放大 + 渐隐 ----
        if (!px_.isNull()) {
            p.save();
            p.setOpacity(std::max(0.0, 1.0 - k_ * 1.25));
            const qreal s = 1.0 + 0.07 * k_;
            p.translate(full.center());
            p.scale(s, s);
            p.translate(-full.center());
            p.setRenderHint(QPainter::SmoothPixmapTransform, true);
            p.drawPixmap(0, 0, px_.scaled(size(), Qt::KeepAspectRatioByExpanding, Qt::SmoothTransformation));
            p.restore();
        }
        // 底色(让收尾平滑过渡到第三人称视图)
        {
            qreal op = std::max(0.0, std::min(1.0, (k_ - 0.30) / 0.45));
            p.setOpacity(op * 0.92);
            p.fillRect(full, C::bg());
            p.setOpacity(1.0);
        }

        // ---- 2) 感知光波: 从自车位置扩散的环 ----
        if (k_ < 0.62) {
            const float kk = (float)k_ / 0.62f;
            for (int i = 0; i < 4; ++i) {
                float t = kk - i * 0.17f;
                if (t <= 0.0f || t > 1.0f) continue;
                float rad = t * diag * 0.55f;
                QColor rc = C::cyan();
                rc.setAlpha((int)(210 * (1.0f - t) * (1.0f - t)));
                p.setPen(QPen(rc, 3.0 - 2.0 * t));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(O, rad, rad);
                QColor r2 = C::cyanHi();
                r2.setAlpha((int)(120 * (1.0f - t)));
                p.setPen(QPen(r2, 1.0));
                p.drawEllipse(O, rad * 0.94, rad * 0.94);
            }
        }
        // ---- 3) 数据流汇聚: 渐细光尾飞向自车 ----
        if (k_ > 0.18f && k_ < 0.90f) {
            const float kk = ((float)k_ - 0.18f) / 0.72f;
            const float env = std::sin(3.14159f * kk);
            const int N = 30;
            for (int i = 0; i < N; ++i) {
                const float ang = i * 0.2094f + (float)k_ * 1.4f;
                const float rr = diag * (1.0f - kk) * (0.28f + 0.55f * ((i % 4) / 3.0f));
                const float x = (float)O.x() + std::cos(ang) * rr;
                const float y = (float)O.y() + std::sin(ang) * rr * 0.62f;
                const float len = 14.0f + 72.0f * kk;
                for (int s2 = 0; s2 < 3; ++s2) {
                    const float a0 = (float)s2 / 3.0f, a1 = (float)(s2 + 1) / 3.0f;
                    QColor lc = C::cyanHi();
                    lc.setAlpha((int)(210 * env * (1.0f - a0)));
                    p.setPen(QPen(lc, 1.8 - 0.4 * s2));
                    p.drawLine(QPointF(x + std::cos(ang) * len * a0, y + std::sin(ang) * len * a0),
                               QPointF(x + std::cos(ang) * len * a1, y + std::sin(ang) * len * a1));
                }
            }
        }
        // ---- 4) 中心光核(过曝感) ----
        {
            float g = 1.0f - std::fabs((float)k_ - 0.46f) * 2.6f;
            if (g > 0.0f) {
                QRadialGradient rg(O, 300);
                rg.setColorAt(0.0, QColor(230, 252, 255, (int)(230 * g)));
                rg.setColorAt(0.35, QColor(34, 211, 238, (int)(110 * g)));
                rg.setColorAt(1.0, QColor(34, 211, 238, 0));
                p.setPen(Qt::NoPen);
                p.setBrush(rg);
                p.drawEllipse(O, 300, 300);
            }
        }
        // ---- 5) 文案 ----
        {
            int a = (int)(255 * std::max(0.0f, std::min(1.0f, (float)k_ / 0.25f)) *
                          std::max(0.0f, 1.0f - (float)(k_ - 0.62) / 0.30f));
            p.setPen(QColor(140, 244, 255, a));
            p.setFont(uiFontSp(21, true, 5.0));
            p.drawText(full, Qt::AlignCenter, QStringLiteral("启动智能驾驶"));
            p.setPen(QColor(120, 140, 165, a));
            p.setFont(uiFont(11));
            p.drawText(QRectF(0, height() - 46, width(), 24), Qt::AlignHCenter,
                       QStringLiteral("INITIALIZING AUTONOMOUS MODE ..."));
        }
    }
private:
    QPixmap px_;
    QPoint  origin_;
    qreal   k_ = 0.0;
    bool    mid_done_ = false;
    QVariantAnimation* an_ = nullptr;
    std::function<void()> mid_, done_;
};

} } // namespace adas::ui

#endif // ADAS_UI_SHELL_H
