#include "point_layer.h"
#include <QOpenGLFunctions>
#include <QOpenGLContext>

PointLayer::PointLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , point_size_(5)
    , draw_style_(0) // 默认为点
    , vao_(nullptr)
    , vbo_(nullptr)
    , gl_initialized_(false)
    , dirty_(true)
{
}

PointLayer::~PointLayer()
{
    if (vao_) {
        delete vao_;
        vao_ = nullptr;
    }
    if (vbo_) {
        delete vbo_;
        vbo_ = nullptr;
    }
}

void PointLayer::draw()
{
    if (points_.empty()) {
        return;
    }

    if (!gl_initialized_) {
        initializeGL();
    }

    if (dirty_) {
        updateVAO();
        dirty_ = false;
    }

    if (vao_) {
        vao_->bind();
        
        switch (draw_style_) {
        case 0: // Points
            glPointSize(point_size_);
            glDrawArrays(GL_POINTS, 0, points_.size());
            break;
            
        case 1: // Cross
            // 绘制十字形点
            for (const auto& point : points_) {
                glBegin(GL_LINES);
                glColor4f(point.color.redF(), point.color.greenF(), point.color.blueF(), getAlpha());
                glVertex2f(point.x - point_size_ * 0.5f, point.y);
                glVertex2f(point.x + point_size_ * 0.5f, point.y);
                glVertex2f(point.x, point.y - point_size_ * 0.5f);
                glVertex2f(point.x, point.y + point_size_ * 0.5f);
                glEnd();
            }
            break;
            
        case 2: // Circle
            // 绘制圆形点
            for (const auto& point : points_) {
                glBegin(GL_LINE_LOOP);
                glColor4f(point.color.redF(), point.color.greenF(), point.color.blueF(), getAlpha());
                for (int i = 0; i < 12; i++) {
                    float angle = 2.0f * M_PI * i / 12;
                    glVertex2f(point.x + point_size_ * 0.5f * cos(angle), 
                               point.y + point_size_ * 0.5f * sin(angle));
                }
                glEnd();
            }
            break;
        }
        
        vao_->release();
    }
}

void PointLayer::transform()
{
    // 在当前实现中，点坐标假定已在正确的坐标系中
    // 在实际应用中，这里可能需要进行TF变换
}

void PointLayer::setPoint(float x, float y, float z)
{
    points_.clear();
    points_.emplace_back(x, y, z, getColor());
    dirty_ = true;
}

void PointLayer::setPoint(const Point32& point)
{
    setPoint(point.x, point.y, point.z);
}

void PointLayer::setPoint(const PointData& point)
{
    points_.clear();
    points_.push_back(point);
    dirty_ = true;
}

void PointLayer::addPoint(float x, float y, float z, const QColor& color)
{
    points_.emplace_back(x, y, z, color);
    dirty_ = true;
}

void PointLayer::addPoint(const Point32& point, const QColor& color)
{
    addPoint(point.x, point.y, point.z, color);
}

void PointLayer::addPoint(const PointData& point)
{
    points_.push_back(point);
    dirty_ = true;
}

void PointLayer::setPoints(const std::vector<PointData>& points)
{
    points_ = points;
    dirty_ = true;
}

void PointLayer::clearPoints()
{
    points_.clear();
    dirty_ = true;
}

void PointLayer::initializeGL()
{
    if (!QOpenGLContext::currentContext()) {
        return;
    }

    QOpenGLContext* context = QOpenGLContext::currentContext();
    if (context) {
        gl_initialized_ = true;
    }
}

void PointLayer::updateVAO()
{
    if (points_.empty()) {
        return;
    }

    // 初始化VAO和VBO
    if (!vao_) {
        vao_ = new QOpenGLVertexArrayObject();
        vbo_ = new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
        vao_->create();
        vbo_->create();
    }

    vao_->bind();

    // 准备顶点数据（位置+颜色）
    std::vector<float> vertex_data;
    vertex_data.reserve(points_.size() * 6); // 每个点6个值 (x, y, r, g, b, a)
    
    for (const auto& point : points_) {
        vertex_data.push_back(point.x);
        vertex_data.push_back(point.y);
        vertex_data.push_back(point.color.redF());
        vertex_data.push_back(point.color.greenF());
        vertex_data.push_back(point.color.blueF());
        vertex_data.push_back(getAlpha());
    }

    // 设置顶点数据
    vbo_->bind();
    vbo_->setUsagePattern(QOpenGLBuffer::StaticDraw);
    vbo_->allocate(vertex_data.data(), vertex_data.size() * sizeof(float));
    
    // 设置顶点属性指针
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glVertexPointer(2, GL_FLOAT, 6 * sizeof(float), nullptr);
    glColorPointer(4, GL_FLOAT, 6 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    
    vbo_->release();
    vao_->release();
}