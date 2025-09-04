#include "pointcloud_layer.h"
#include <QOpenGLFunctions>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <cmath>

PointCloudLayer::PointCloudLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , point_size_(3)
    , color_transformer_(0) // Flat color
    , min_color_(Qt::white)
    , max_color_(Qt::black)
    , use_rainbow_(false)
    , min_value_(0.0f)
    , max_value_(100.0f)
    , max_range_(50.0f)
    , decimation_(1)
    , vao_(nullptr)
    , vbo_(nullptr)
    , cbo_(nullptr)
    , gl_initialized_(false)
    , dirty_(true)
{
}

PointCloudLayer::~PointCloudLayer()
{
    // 清理OpenGL资源
    if (vao_) {
        delete vao_;
        vao_ = nullptr;
    }
    if (vbo_) {
        delete vbo_;
        vbo_ = nullptr;
    }
    if (cbo_) {
        delete cbo_;
        cbo_ = nullptr;
    }
}

void PointCloudLayer::draw()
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
        vao_->bind();
        glDrawArrays(GL_POINTS, 0, transformed_points_.size() / 2);
        vao_->release();
    }
}

void PointCloudLayer::transform()
{
    processPointCloud(point_cloud_, false);
}

int PointCloudLayer::findChannelIndex(const std::string& channel_name)
{
    for (size_t i = 0; i < point_cloud_.fields.size(); ++i) {
        if (point_cloud_.fields[i].name == channel_name) {
            return i;
        }
    }
    return -1;
}

float PointCloudLayer::getPointFieldValue(const uint8_t* data, int field_index)
{
    if (field_index < 0 || field_index >= static_cast<int>(point_cloud_.fields.size())) {
        return 0.0f;
    }

    const auto& field = point_cloud_.fields[field_index];
    const uint8_t* field_data = data + field.offset;

    switch (field.datatype) {
    case 7: // FLOAT32
        return *reinterpret_cast<const float*>(field_data);
    case 6: // FLOAT64
        return static_cast<float>(*reinterpret_cast<const double*>(field_data));
    case 4: // UINT32
        return static_cast<float>(*reinterpret_cast<const uint32_t*>(field_data));
    case 3: // INT32
        return static_cast<float>(*reinterpret_cast<const int32_t*>(field_data));
    case 2: // UINT16
        return static_cast<float>(*reinterpret_cast<const uint16_t*>(field_data));
    case 1: // INT16
        return static_cast<float>(*reinterpret_cast<const int16_t*>(field_data));
    case 0: // UINT8
        return static_cast<float>(*reinterpret_cast<const uint8_t*>(field_data));
    case 5: // INT8
        return static_cast<float>(*reinterpret_cast<const int8_t*>(field_data));
    default:
        return 0.0f;
    }
}

QColor PointCloudLayer::calculateColor(float value)
{
    if (use_rainbow_) {
        // 彩虹色映射
        float normalized = (value - min_value_) / (max_value_ - min_value_);
        normalized = std::max(0.0f, std::min(1.0f, normalized));

        float h = (1.0f - normalized) * 0.7f; // 从紫色到红色
        float s = 1.0f;
        float v = 1.0f;

        int hi = static_cast<int>(h * 6);
        float f = h * 6 - hi;
        float p = v * (1 - s);
        float q = v * (1 - f * s);
        float t = v * (1 - (1 - f) * s);

        float r, g, b;
        switch (hi) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
        }

        return QColor(static_cast<int>(r * 255), static_cast<int>(g * 255), static_cast<int>(b * 255));
    } else {
        // 线性插值颜色
        float normalized = (value - min_value_) / (max_value_ - min_value_);
        normalized = std::max(0.0f, std::min(1.0f, normalized));

        int r = min_color_.red() + normalized * (max_color_.red() - min_color_.red());
        int g = min_color_.green() + normalized * (max_color_.green() - min_color_.green());
        int b = min_color_.blue() + normalized * (max_color_.blue() - min_color_.blue());

        return QColor(r, g, b);
    }
}

void PointCloudLayer::processPointCloud(const PointCloud2& cloud, bool append)
{
    if (cloud.data.empty() || cloud.fields.empty()) {
        return;
    }

    int x_index = findChannelIndex("x");
    int y_index = findChannelIndex("y");
    int z_index = findChannelIndex("z");

    if (x_index == -1 || y_index == -1) {
        return;
    }

    int intensity_index = findChannelIndex("intensity");

    size_t num_points = cloud.data.size() / cloud.point_step;

    // 如果不是追加模式，清空现有数据
    if (!append) {
        transformed_points_.clear();
        point_colors_.clear();
    }

    // 预留空间，考虑降采样
    transformed_points_.reserve(transformed_points_.size() + num_points * 2 / decimation_);
    point_colors_.reserve(point_colors_.size() + num_points * 4 / decimation_);

    for (size_t i = 0; i < num_points; i += decimation_) {
        const uint8_t* point_data = &cloud.data[i * cloud.point_step];

        float x = getPointFieldValue(point_data, x_index);
        float y = getPointFieldValue(point_data, y_index);
        float z = 0.0f;
        if (z_index != -1) {
            z = getPointFieldValue(point_data, z_index);
        }

        // 距离过滤
        if (max_range_ > 0) {
            float distance = sqrt(x*x + y*y + z*z);
            if (distance > max_range_) {
                continue;
            }
        }

        // 简化的坐标变换（这里应该是TF变换）
        transformed_points_.push_back(x);
        transformed_points_.push_back(y);

        // 计算颜色
        QColor color;
        if (color_transformer_ == 0) {
            // Flat color
            color = getColor();
        } else if (color_transformer_ == 1 && intensity_index != -1) {
            // Intensity-based color
            float intensity = getPointFieldValue(point_data, intensity_index);
            color = calculateColor(intensity);
        } else {
            color = getColor();
        }

        point_colors_.push_back(color.red());
        point_colors_.push_back(color.green());
        point_colors_.push_back(color.blue());
        point_colors_.push_back(static_cast<uint8_t>(getAlpha() * 255));
    }

    dirty_ = true;
}

void PointCloudLayer::setPointCloud(const PointCloud2& cloud)
{
    point_cloud_ = cloud;
    transform();
}

void PointCloudLayer::addPointCloud(const PointCloud2& cloud)
{
    // 追加点云数据而不是替换
    processPointCloud(cloud, true);
    dirty_ = true;
}

void PointCloudLayer::clear()
{
    transformed_points_.clear();
    point_colors_.clear();
    point_cloud_.data.clear();
    point_cloud_.fields.clear();

    dirty_ = true;
}

void PointCloudLayer::updateVAO()
{
    if (transformed_points_.empty()) {
        return;
    }

    // 初始化VAO和VBO
    if (!vao_) {
        vao_ = new QOpenGLVertexArrayObject();
        vbo_ = new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
        cbo_ = new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);

        vao_->create();
        vbo_->create();
        cbo_->create();
    }

    vao_->bind();

    // 设置顶点数据
    vbo_->bind();
    vbo_->setUsagePattern(QOpenGLBuffer::StaticDraw);
    vbo_->allocate(transformed_points_.data(), transformed_points_.size() * sizeof(float));
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, 0);
    vbo_->release();

    // 设置颜色数据
    cbo_->bind();
    cbo_->setUsagePattern(QOpenGLBuffer::StaticDraw);
    cbo_->allocate(point_colors_.data(), point_colors_.size() * sizeof(uint8_t));
    glEnableClientState(GL_COLOR_ARRAY);
    glColorPointer(4, GL_UNSIGNED_BYTE, 0, 0);
    cbo_->release();

    vao_->release();

    glPointSize(point_size_);
    glEnable(GL_POINT_SMOOTH);
}

void PointCloudLayer::initializeGL()
{
    gl_initialized_ = true;
}
