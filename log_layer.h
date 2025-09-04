#ifndef LOG_LAYER_H
#define LOG_LAYER_H

#include "layer.h"
#include <vector>
#include <string>
#include <QPainter>
#include <QFont>

struct LogMessage {
    std::string message;
    QColor color;
    int64_t timestamp;
};

class LogLayer : public Layer
{
    Q_OBJECT

public:
    explicit LogLayer(const std::string& name, QObject *parent = nullptr);
    ~LogLayer() override;

    void draw() override;
    void transform() override;
    
    void addLogMessage(const std::string& message, const QColor& color, int64_t timestamp);
    void clearLogs();
    
    void setMaxMessages(int max) { max_messages_ = max; }
    void setFontSize(int size) { font_size_ = size; }
    void setPosition(int x, int y) { position_x_ = x; position_y_ = y; }
    void setVisibleLines(int lines) { visible_lines_ = lines; }

private:
    std::vector<LogMessage> log_messages_;
    int max_messages_;
    int font_size_;
    int position_x_;
    int position_y_;
    int visible_lines_;
    QFont font_;
};

#endif // LOG_LAYER_H