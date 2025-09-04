#include "map_canvas.h"
#include <QOpenGLFunctions>
#include <QTimerEvent>
#include <cmath>

MapCanvas::MapCanvas(QWidget *parent)
    : QOpenGLWidget(parent)
    , frame_rate_timer_(this)
    , bg_color_(Qt::black)
    , mouse_button_(Qt::NoButton)
    , mouse_pressed_(false)
    , mouse_x_(0)
    , mouse_y_(0)
    , mouse_previous_y_(0)
    , mouse_hovering_(false)
    , mouse_hover_x_(0)
    , mouse_hover_y_(0)
    , offset_x_(0)
    , offset_y_(0)
    , drag_x_(0)
    , drag_y_(0)
    , view_scale_(1.0)
    , fixed_frame_("map")
    , target_frame_("base_link")
    , tf_transformer_(new TFTransformer())
    , canvas_able_to_move_(true)
{
    setFocusPolicy(Qt::StrongFocus);
    setAttribute(Qt::WA_OpaquePaintEvent, true);
    setAttribute(Qt::WA_NoSystemBackground, true);

    connect(&frame_rate_timer_, &QTimer::timeout, this, QOverload<>::of(&MapCanvas::update));
    setFrameRate(30.0);
}

MapCanvas::~MapCanvas()
{
}

void MapCanvas::addLayer(Layer* layer)
{
    layers_.append(layer);
}

void MapCanvas::removeLayer(Layer* layer)
{
    layers_.removeOne(layer);
}

void MapCanvas::setFixedFrame(const std::string& frame)
{
    fixed_frame_ = frame;
    updateView();
}

void MapCanvas::setTargetFrame(const std::string& frame)
{
    target_frame_ = frame;
    updateView();
}

void MapCanvas::setViewScale(float scale)
{
    view_scale_ = scale;
    updateView();
}

void MapCanvas::setOffset(float x, float y)
{
    offset_x_ = x;
    offset_y_ = y;
    updateView();
}

void MapCanvas::setFrameRate(double fps)
{
    if (fps > 0)
    {
        frame_rate_timer_.setInterval(static_cast<int>(1000.0 / fps));
        if (!frame_rate_timer_.isActive())
            frame_rate_timer_.start();
    }
    else
    {
        frame_rate_timer_.stop(); // ✅ FIX 暂停时不再刷新
    }
}

void MapCanvas::updateView()
{
    update();
}

void MapCanvas::initializeGL()
{
    initializeOpenGLFunctions();
    glClearColor(bg_color_.redF(), bg_color_.greenF(), bg_color_.blueF(), 1.0f);
}

void MapCanvas::resizeGL(int w, int h)
{
    glViewport(0, 0, w, h);
}

// 修改 paintGL() 方法中的投影矩阵定义
void MapCanvas::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // 设置投影矩阵（正交投影）
    QMatrix4x4 projection;
    projection.ortho(-width()/2.0f, width()/2.0f, -height()/2.0f, height()/2.0f, -1.0f, 1.0f);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    // 应用视图变换
    glTranslatef(-offset_x_ - drag_x_, -offset_y_ - drag_y_, 0.0f);
    glScalef(1.0f / view_scale_, 1.0f / view_scale_, 1.0f);

    // 渲染所有图层
    for (Layer* layer : layers_) {
        if (layer->isVisible()) {
            // 如果是 OccupancyGridLayer，设置投影矩阵
            if (auto* gridLayer = dynamic_cast<OccupancyGridLayer*>(layer)) {
                // 创建一个包含画布变换的完整投影矩阵
                QMatrix4x4 canvasProjection = projection;
                canvasProjection.translate(-offset_x_ - drag_x_, -offset_y_ - drag_y_, 0.0f);
                canvasProjection.scale(1.0f / view_scale_, 1.0f / view_scale_, 1.0f);
                gridLayer->setProjectionMatrix(canvasProjection);
            }
            layer->transform();
            layer->draw();
        }
    }

    glPopMatrix();
}


void MapCanvas::wheelEvent(QWheelEvent* e)
{
    if (!canvas_able_to_move_) {
        return;
    }

    float factor = 1.0f;
    if (e->angleDelta().y() > 0) {
        factor = 0.9f;
    } else {
        factor = 1.1f;
    }

    zoom(factor);
    update();
}

void MapCanvas::mousePressEvent(QMouseEvent* e)
{
    if (!canvas_able_to_move_) {
        return;
    }

    mouse_button_ = e->button();
    mouse_pressed_ = true;
    mouse_x_ = e->x();
    mouse_y_ = e->y();
    mouse_previous_y_ = e->y();
}

void MapCanvas::mouseReleaseEvent(QMouseEvent* e)
{
    if (!canvas_able_to_move_) {
        return;
    }

    mouse_pressed_ = false;
    offset_x_ += drag_x_;
    offset_y_ += drag_y_;
    drag_x_ = 0;
    drag_y_ = 0;
    update();
}

void MapCanvas::mouseMoveEvent(QMouseEvent* e)
{
    if (!canvas_able_to_move_) {
        return;
    }

    if (mouse_pressed_ && mouse_button_ == Qt::LeftButton) {
        drag_x_ = (e->x() - mouse_x_) * view_scale_;
        drag_y_ = (mouse_y_ - e->y()) * view_scale_;
        update();
    } else if (mouse_pressed_ && mouse_button_ == Qt::RightButton) {
        int diff = e->y() - mouse_previous_y_;
        if (diff > 0) {
            zoom(0.9f);
        } else if (diff < 0) {
            zoom(1.1f);
        }
        mouse_previous_y_ = e->y();
        update();
    }

    QPointF point = mapGlCoordToFixedFrame(e->position());
    emit hover(point.x(), point.y(), view_scale_);
}

void MapCanvas::leaveEvent(QEvent* e)
{
    mouse_hovering_ = false;
    update();
}

void MapCanvas::recenter()
{
    offset_x_ = 0;
    offset_y_ = 0;
    drag_x_ = 0;
    drag_y_ = 0;
    update();
}

void MapCanvas::zoom(float factor)
{
    view_scale_ *= factor;
}

QPointF MapCanvas::mapGlCoordToFixedFrame(const QPointF& point)
{
    double x = (point.x() - width() / 2.0) * view_scale_ + offset_x_ + drag_x_;
    double y = (height() / 2.0 - point.y()) * view_scale_ + offset_y_ + drag_y_;
    return QPointF(x, y);
}

QPointF MapCanvas::fixedFrameToMapGlCoord(const QPointF& point)
{
    double x = (point.x() - offset_x_ - drag_x_) / view_scale_ + width() / 2.0;
    double y = height() / 2.0 - (point.y() - offset_y_ - drag_y_) / view_scale_;
    return QPointF(x, y);
}

void MapCanvas::transformTarget()
{
    // 简化的坐标变换实现
}
