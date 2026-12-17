//==============================================================================
// ui_probe.cpp : eglfs / GL 显示探针 (定位"大屏黑屏"根因)
//------------------------------------------------------------------------------
//  用法(板子上):
//    QT_QPA_PLATFORM=eglfs QT_QPA_EGLFS_INTEGRATION=eglfs_kms ./ui_probe raster 8
//    QT_QPA_PLATFORM=eglfs QT_QPA_EGLFS_INTEGRATION=eglfs_kms ./ui_probe mixed  8
//    QT_QPA_PLATFORM=eglfs QT_QPA_EGLFS_INTEGRATION=eglfs_kms ./ui_probe gl     8
//
//  三模式含义:
//    raster = 顶层普通 QWidget (CPU 光栅)          -> 测"屏选择/模式设置"是否正确
//    mixed  = 顶层光栅 + 子控件 QOpenGLWidget      -> 复现当前 adas_gl 的架构
//    gl     = 顶层就是 QOpenGLWidget (整窗 GL 面)  -> 测"单 GL 画布"方案是否可行
//
//  判读(每个模式都会往终端打 fps):
//    raster 有画面      -> eglfs 选屏/模式没问题
//    raster 黑屏        -> 屏选错了(用 QT_QPA_EGLFS_KMS_CONFIG 指定 HDMI)
//    mixed  黑屏但打fps -> 当前 adas_gl 架构在 eglfs 下合成失败 (需改成 gl 那种架构)
//    gl     有画面      -> "单 GL 画布" 方案可行, 值得重构
//==============================================================================
#include <QApplication>
#include <QWidget>
#include <QOpenGLWidget>
#include <QPainter>
#include <QScreen>
#include <QTimer>
#include <QElapsedTimer>
#include <QFont>
#include <cstdio>
#include <cstring>

//------------------------------------------------------------------------------
// 每秒往终端打一次实测 fps (即使屏幕全黑, 这个数据也能告诉我们是否在出帧)
//------------------------------------------------------------------------------
struct Fps {
    const char* tag;
    int frames = 0;
    QElapsedTimer t;
    double fps = 0.0;
    explicit Fps(const char* tg) : tag(tg) {}
    void tick() {
        if (!t.isValid()) t.start();
        frames++;
        if (t.elapsed() >= 1000) {
            fps = frames * 1000.0 / t.elapsed();
            std::fprintf(stderr, "[probe] %-14s fps=%.1f\n", tag, fps);
            t.restart();
            frames = 0;
        }
    }
};

//------------------------------------------------------------------------------
// 共用绘制: 大色块(每 30 帧换色) + 大字
//------------------------------------------------------------------------------
static void drawCommon(QPainter& p, int w, int h, int frames, double fps, const char* mode)
{
    static const QColor cols[4] = {
        QColor(200, 40, 40), QColor(40, 170, 70), QColor(50, 90, 210), QColor(210, 160, 30)
    };
    p.fillRect(0, 0, w, h, cols[(frames / 30) % 4]);
    p.setPen(Qt::white);
    QFont f;
    f.setPixelSize(qMax(18, h / 9));
    f.setBold(true);
    p.setFont(f);
    p.drawText(QRect(0, 0, w, h), Qt::AlignCenter,
               QString("MODE %1\nframe %2\nfps %3\n%4x%5")
                   .arg(mode).arg(frames).arg(fps, 0, 'f', 1).arg(w).arg(h));
}

//------------------------------------------------------------------------------
// 模式 1: 纯光栅顶层窗口
//------------------------------------------------------------------------------
class RasterWin : public QWidget {
    Fps f{"RASTER"};
public:
    RasterWin() { setWindowTitle("ui_probe raster"); }
protected:
    void paintEvent(QPaintEvent*) override {
        f.tick();
        QPainter p(this);
        drawCommon(p, width(), height(), f.frames, f.fps, "RASTER");
    }
};

//------------------------------------------------------------------------------
// 模式 2: 顶层光栅 + 子控件 GL (当前 adas_gl 的架构)
//------------------------------------------------------------------------------
class GlChild : public QOpenGLWidget {
public:
    GlChild(QWidget* parent = nullptr) : QOpenGLWidget(parent) {}
protected:
    void paintGL() override {
        QPainter p(this);
        p.fillRect(rect(), QColor(20, 210, 130));
        p.setPen(Qt::black);
        QFont f; f.setPixelSize(qMax(14, height() / 6)); f.setBold(true); p.setFont(f);
        p.drawText(rect(), Qt::AlignCenter, "GL CHILD");
    }
};

class MixedWin : public QWidget {
    GlChild* child_;
    Fps f{"RASTER+GLCHILD"};
public:
    MixedWin() {
        child_ = new GlChild(this);
    }
protected:
    void resizeEvent(QResizeEvent*) override {
        child_->setGeometry(width() / 8, height() / 4, width() * 3 / 4, height() / 2);
    }
    void paintEvent(QPaintEvent*) override {
        f.tick();
        QPainter p(this);
        drawCommon(p, width(), height(), f.frames, f.fps, "RASTER+GLCHILD");
    }
};

//------------------------------------------------------------------------------
// 模式 3: 顶层就是 QOpenGLWidget (整窗一张 GL 面)
//------------------------------------------------------------------------------
class GlTopWin : public QOpenGLWidget {
    Fps f{"GL-TOP"};
public:
    GlTopWin() { setWindowTitle("ui_probe gl"); }
protected:
    void paintGL() override {
        f.tick();
        QPainter p(this);
        drawCommon(p, width(), height(), f.frames, f.fps, "GL-TOP");
    }
};

//------------------------------------------------------------------------------
int main(int argc, char** argv)
{
    QApplication app(argc, argv);

    const char* mode = (argc > 1) ? argv[1] : "raster";
    const int   secs = (argc > 2) ? atoi(argv[2]) : 8;

    std::fprintf(stderr, "[probe] platform = %s\n", QGuiApplication::platformName().toUtf8().constData());
    const QList<QScreen*> scr = QGuiApplication::screens();
    for (QScreen* s : scr) {
        std::fprintf(stderr, "[probe] screen '%s'  %dx%d  @%.1fHz  dpr=%.2f\n",
                     s->name().toUtf8().constData(),
                     s->geometry().width(), s->geometry().height(),
                     s->refreshRate(), s->devicePixelRatio());
    }
    std::fprintf(stderr, "[probe] mode = %s, %d 秒后自动退出\n", mode, secs);

    QWidget* w = nullptr;
    if (std::strcmp(mode, "gl") == 0)         w = new GlTopWin;
    else if (std::strcmp(mode, "mixed") == 0) w = new MixedWin;
    else                                      w = new RasterWin;

    w->showFullScreen();

    QTimer pump;                       // 以 ~60Hz 强制重绘, 测真实出帧能力
    QObject::connect(&pump, &QTimer::timeout, w, [w]{ w->update(); });
    pump.start(16);

    QTimer::singleShot(secs * 1000, &app, &QApplication::quit);
    return app.exec();
}
