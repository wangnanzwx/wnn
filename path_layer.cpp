#include "path_layer.h"
#include <QOpenGLFunctions>
#include <cmath>

PathLayer::PathLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , draw_style_(0) // lines
    , line_width_(1.0f)
    , simplification_threshold_(0.01f)
    , vao_(nullptr)
    , vbo_(nullptr)
    , gl_initialized_(false)
    , dirty_(true)
{
}

PathLayer::~PathLayer()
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

void PathLayer::draw()
{
    if (transformed_points_.empty()) {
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
        glLineWidth(line_width_);
        vao_->bind();

        if (draw_style_ == 0) {
            // 绘制线段
            glDrawArrays(GL_LINE_STRIP, 0, transformed_points_.size() / 2);
        } else {
            // 绘制点
            glDrawArrays(GL_POINTS, 0, transformed_points_.size() / 2);
        }

        vao_->release();
    }
}

void PathLayer::transform()
{
    transformed_points_.clear();

    if (path_.poses.empty()) {
        return;
    }

    transformed_points_.reserve(path_.poses.size() * 2);

    // 简化的路径点（道格拉斯-普克算法的简化版）
    std::vector<bool> keep(path_.poses.size(), false);
    if (path_.poses.size() > 2 && simplification_threshold_ > 0) {
        keep[0] = true;
        keep[path_.poses.size() - 1] = true;

        // 简单的距离阈值过滤
        for (size_t i = 1; i < path_.poses.size() - 1; ++i) {
            const auto& prev = path_.poses[i-1].pose.position;
            const auto& curr = path_.poses[i].pose.position;
            const auto& next = path_.poses[i+1].pose.position;

            float dx1 = curr.x - prev.x;
            float dy1 = curr.y - prev.y;
            float dx2 = next.x - curr.x;
            float dy2 = next.y - curr.y;

            float dist = sqrt(dx1*dx1 + dy1*dy1) + sqrt(dx2*dx2 + dy2*dy2);
            if (dist > simplification_threshold_) {
                keep[i] = true;
            }
        }
    } else {
        // 保留所有点
        std::fill(keep.begin(), keep.end(), true);
    }

    for (size_t i = 0; i < path_.poses.size(); ++i) {
        if (keep[i]) {
            // 简化的坐标变换（这里应该是TF变换）
            transformed_points_.push_back(path_.poses[i].pose.position.x);
            transformed_points_.push_back(path_.poses[i].pose.position.y);
        }
    }

    dirty_ = true;
}

void PathLayer::setPath(const Path& path)
{
    path_ = path;
    transform();
}

void PathLayer::addPathPoints(const std::vector<PoseStamped>& poses)
{
    // 追加路径点而不是替换
    path_.poses.insert(path_.poses.end(), poses.begin(), poses.end());
    transform();
}

void PathLayer::clear()
{
    path_.poses.clear();
    transformed_points_.clear();
    dirty_ = true;
}

void PathLayer::updateVAO()
{
    if (transformed_points_.empty()) {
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

    // 设置顶点数据
    vbo_->bind();
    vbo_->setUsagePattern(QOpenGLBuffer::StaticDraw);
    vbo_->allocate(transformed_points_.data(), transformed_points_.size() * sizeof(float));
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, 0);
    vbo_->release();

    vao_->release();
}

void PathLayer::initializeGL()
{
    gl_initialized_ = true;
}
