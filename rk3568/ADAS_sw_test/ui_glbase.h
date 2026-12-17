//==============================================================================
// ui_glbase.h : 视图控件的"GPU/CPU"双基类开关
//------------------------------------------------------------------------------
//  -DADAS_GL 编译 => 视图基类用 QOpenGLWidget(GPU: 纹理上传 + GPU 缩放/合成)
//  默认(不定义)   => 视图基类用 QWidget(CPU 光栅, 原路径, 保证无 GPU 环境也能跑)
//
//   两个基类都用 `QPainter p(this)` 绘制, 所以各视图只需:
//       class Xxx : public AdasViewBase {
//           ...
//           ADAS_VIEW_PAINT() { paintBody(); }     // GPU 时= paintGL(), CPU 时= paintEvent()
//           void paintBody() { QPainter p(this); ... }
//       };
//==============================================================================
#ifndef ADAS_UI_GLBASE_H
#define ADAS_UI_GLBASE_H

#include <QWidget>
#include <QPaintEvent>

#ifdef ADAS_GL
#include <QOpenGLWidget>
#include <QSurfaceFormat>
namespace adas { namespace ui {
using AdasViewBase = QOpenGLWidget;
inline void prepare_gl_defaults() {
    QSurfaceFormat f;
    f.setRenderableType(QSurfaceFormat::OpenGLES);   // 板端 Mali: GLES
    QSurfaceFormat::setDefaultFormat(f);
}
} }
#define ADAS_VIEW_PAINT() void paintGL() override
#elif defined(ADAS_VIDEO_GL)
// 仅"视频视图"走 GPU 纹理渲染(其余界面保持栅格); 视图基类仍是 QWidget
#include <QOpenGLWidget>
#include <QSurfaceFormat>
namespace adas { namespace ui {
using AdasViewBase = QWidget;
inline void prepare_gl_defaults() {
    QSurfaceFormat f;
    f.setRenderableType(QSurfaceFormat::OpenGLES);
    QSurfaceFormat::setDefaultFormat(f);
}
} }
#define ADAS_VIEW_PAINT() void paintEvent(QPaintEvent*) override
#else
namespace adas { namespace ui {
using AdasViewBase = QWidget;
inline void prepare_gl_defaults() {}
} }
#define ADAS_VIEW_PAINT() void paintEvent(QPaintEvent*) override
#endif

#endif // ADAS_UI_GLBASE_H
