#ifndef PATH_LAYER_H
#define PATH_LAYER_H

#include "layer.h"
#include "ros_types.h"
#include <vector>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLBuffer>

class PathLayer : public Layer
{
    Q_OBJECT

public:
    explicit PathLayer(const std::string& name, QObject *parent = nullptr);
    ~PathLayer() override;

    void draw() override;
    void transform() override;

    void setPath(const Path& path);
    void addPathPoints(const std::vector<PoseStamped>& poses);  // 添加增量更新方法
    void clear();  // 添加清除方法

    void setDrawStyle(int style) { draw_style_ = style; dirty_ = true; } // 0=lines, 1=points
    void setLineWidth(float width) { line_width_ = width; }
    void setSimplificationThreshold(float threshold) { simplification_threshold_ = threshold; dirty_ = true; }

private:
    Path path_;
    std::vector<float> transformed_points_;

    int draw_style_; // 0=lines, 1=points
    float line_width_;
    float simplification_threshold_;

    QOpenGLVertexArrayObject* vao_;
    QOpenGLBuffer* vbo_;

    bool gl_initialized_;
    bool dirty_;

    void updateVAO();
    void initializeGL();
};

#endif // PATH_LAYER_H
