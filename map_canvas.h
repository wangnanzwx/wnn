#ifndef MAP_CANVAS_H
#define MAP_CANVAS_H

#include <QOpenGLWidget>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QTimer>
#include <QList>
#include <memory>
#include "layer.h"
#include "tf_transformer.h"
#include <QOpenGLFunctions>
#include <QMatrix4x4>  // 添加这行
#include "occupancy_grid_layer.h"  // 添加这行
class MapCanvas : public QOpenGLWidget , public QOpenGLFunctions
{
    Q_OBJECT

public:
    explicit MapCanvas(QWidget *parent = nullptr);
    ~MapCanvas() override;

    void addLayer(Layer* layer);
    void removeLayer(Layer* layer);
    const QList<Layer*>& getLayers() const { return layers_; }

    void setFixedFrame(const std::string& frame);
    const std::string& getFixedFrame() const { return fixed_frame_; }

    void setTargetFrame(const std::string& frame);
    const std::string& getTargetFrame() const { return target_frame_; }

    float getViewScale() const { return view_scale_; }
    float getOffsetX() const { return offset_x_; }
    float getOffsetY() const { return offset_y_; }

    void setViewScale(float scale);
    void setOffset(float x, float y);

    QPointF mapGlCoordToFixedFrame(const QPointF& point);
    QPointF fixedFrameToMapGlCoord(const QPointF& point);

    TFTransformer* getTFTransformer() { return tf_transformer_.get(); }

    // 跟随模式
    void setFollowMode(bool follow) { follow_mode_ = follow; }
    bool getFollowMode() const { return follow_mode_; }

    // 设置脏标记，触发重绘
    void setDirty() { dirty_ = true; update(); }

    // 手动刷新
    void refresh() { update(); }

signals:
    void hover(double x, double y, double scale);

public slots:
    void setFrameRate(double fps);
    void updateView();

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void wheelEvent(QWheelEvent* e) override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void leaveEvent(QEvent* e) override;

private:
    void recenter();
    void zoom(float factor);
    void transformTarget();
    void updateFollowMode(); // 更新跟随模式

    QTimer frame_rate_timer_;

    QColor bg_color_;

    Qt::MouseButton mouse_button_;
    bool mouse_pressed_;
    int mouse_x_;
    int mouse_y_;
    int mouse_previous_y_;

    bool mouse_hovering_;
    int mouse_hover_x_;
    int mouse_hover_y_;

    // Offset based on previous mouse drags
    float offset_x_;
    float offset_y_;

    // Offset based on current mouse drag
    float drag_x_;
    float drag_y_;

    // View scale in meters per pixel
    float view_scale_;

    std::string fixed_frame_;
    std::string target_frame_;

    QList<Layer*> layers_;

    std::unique_ptr<TFTransformer> tf_transformer_;

    bool canvas_able_to_move_;

    // 跟随模式
    bool follow_mode_;

    // 脏标记优化
    bool dirty_;
};

#endif // MAP_CANVAS_H
