#ifndef POINTCLOUD_LAYER_H
#define POINTCLOUD_LAYER_H

#include "layer.h"

#include "ros_types.h"
#include <vector>
#include <QColor>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLBuffer>

class PointCloudLayer : public Layer
{
    Q_OBJECT

public:
    explicit PointCloudLayer(const std::string& name, QObject *parent = nullptr);
    ~PointCloudLayer() override;

    void draw() override;
    void transform() override;

    void setPointCloud(const PointCloud2& cloud);
    void addPointCloud(const PointCloud2& cloud);  // 添加增量更新方法
    void clear();  // 添加清除方法

    void setPointSize(int size) { point_size_ = size; dirty_ = true; }
    void setColorTransformer(int transformer) { color_transformer_ = transformer; dirty_ = true; }
    void setMinColor(const QColor& color) { min_color_ = color; dirty_ = true; }
    void setMaxColor(const QColor& color) { max_color_ = color; dirty_ = true; }
    void setUseRainbow(bool use) { use_rainbow_ = use; dirty_ = true; }
    void setMinValue(float value) { min_value_ = value; dirty_ = true; }
    void setMaxValue(float value) { max_value_ = value; dirty_ = true; }
    void setMaxRange(float range) { max_range_ = range; dirty_ = true; }
    void setDecimation(int decimation) { decimation_ = decimation; dirty_ = true; }

private:
    PointCloud2 point_cloud_;
    std::vector<float> transformed_points_;
    std::vector<uint8_t> point_colors_;

    int point_size_;
    int color_transformer_; // 0=flat color, 1=intensity
    QColor min_color_;
    QColor max_color_;
    bool use_rainbow_;
    float min_value_;
    float max_value_;
    float max_range_;
    int decimation_;

    QOpenGLVertexArrayObject* vao_;
    QOpenGLBuffer* vbo_;
    QOpenGLBuffer* cbo_; // color buffer object

    bool gl_initialized_;
    bool dirty_;

    void updateVAO();
    void initializeGL();
    int findChannelIndex(const std::string& channel_name);
    float getPointFieldValue(const uint8_t* data, int field_index);
    QColor calculateColor(float value);
    void processPointCloud(const PointCloud2& cloud, bool append = false);  // 添加处理点云的通用方法
};

#endif // POINTCLOUD_LAYER_H
