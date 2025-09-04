#ifndef LAYER_H
#define LAYER_H

#include <QObject>
#include <QColor>
#include <string>

class Layer : public QObject
{
    Q_OBJECT

public:
    explicit Layer(const std::string& name, QObject *parent = nullptr);
    virtual ~Layer() = default;

    virtual void draw() = 0;
    virtual void transform() = 0;
    
    // Getters and setters
    const std::string& getName() const { return name_; }
    bool isVisible() const { return visible_; }
    void setVisible(bool visible) { visible_ = visible; }
    const QColor& getColor() const { return color_; }
    void setColor(const QColor& color) { color_ = color; }
    float getAlpha() const { return alpha_; }
    void setAlpha(float alpha) { alpha_ = alpha; }

protected:
    std::string name_;
    bool visible_;
    QColor color_;
    float alpha_;
};

#endif // LAYER_H
