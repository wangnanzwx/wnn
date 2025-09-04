#ifndef POINT_LAYER_H
#define POINT_LAYER_H

#include "layer.h"
#include "ros_data_types.h"
#include <vector>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLBuffer>

struct PointData {
    float x, y, z;
    QColor color;
    
    PointData(float x_, float y_, float z_, const QColor& c)
        : x(x_), y(y_), z(z_), color(c) {}
};

class PointLayer : public Layer
{
    Q_OBJECT

public:
    explicit PointLayer(const std::string& name, QObject *parent = nullptr);
    ~PointLayer() override;

    void draw() override;
    void transform() override;
    
    // 设置单个点
    void setPoint(float x, float y, float z = 0.0f);
    void setPoint(const Point32& point);
    void setPoint(const PointData& point);
    
    // 添加点
    void addPoint(float x, float y, float z = 0.0f, const QColor& color = Qt::white);
    void addPoint(const Point32& point, const QColor& color = Qt::white);
    void addPoint(const PointData& point);
    
    // 批量设置点
    void setPoints(const std::vector<PointData>& points);
    
    // 清除点
    void clearPoints();
    
    void setPointSize(int size) { point_size_ = size; }
    void setDrawStyle(int style) { draw_style_ = style; } // 0=points, 1=cross, 2=circle

private:
    std::vector<PointData> points_;
    int point_size_;
    int draw_style_; // 0=points, 1=cross, 2=circle
    
    QOpenGLVertexArrayObject* vao_;
    QOpenGLBuffer* vbo_;
    
    bool gl_initialized_;
    bool dirty_;
    
    void initializeGL();
    void updateVAO();
};

#endif // POINT_LAYER_H