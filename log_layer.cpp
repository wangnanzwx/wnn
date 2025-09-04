#include "log_layer.h"
#include <algorithm>
#include <QOpenGLWidget>

LogLayer::LogLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , max_messages_(100)
    , font_size_(12)
    , position_x_(10)
    , position_y_(10)
    , visible_lines_(10)
{
    font_.setPointSize(font_size_);
}

LogLayer::~LogLayer()
{
}

void LogLayer::draw()
{
    // LogLayer使用 QPainter 绘制，而不是 OpenGL
    // 实际绘制在 MapCanvas 或 Visualizer 中进行
}

void LogLayer::transform()
{
    // Log消息不需要坐标变换
}

void LogLayer::addLogMessage(const std::string& message, const QColor& color, int64_t timestamp)
{
    LogMessage log;
    log.message = message;
    log.color = color;
    log.timestamp = timestamp;
    
    log_messages_.push_back(log);
    
    // 保持消息数量在限制范围内
    if (log_messages_.size() > static_cast<size_t>(max_messages_)) {
        log_messages_.erase(log_messages_.begin());
    }
}

void LogLayer::clearLogs()
{
    log_messages_.clear();
}