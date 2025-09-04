#include "tf_layer.h"
#include <QOpenGLFunctions>

TFLayer::TFLayer(const std::string& name, TFTransformer* transformer, QObject *parent)
    : Layer(name, parent)
    , transformer_(transformer)
    , show_names_(true)
    , axis_length_(1.0f)
{
}

void TFLayer::draw()
{
    if (!transformer_) {
        return;
    }
    
    // 绘制坐标系轴
    glColor3f(1.0f, 0.0f, 0.0f); // X轴 - 红色
    glBegin(GL_LINES);
    glVertex2f(0.0f, 0.0f);
    glVertex2f(axis_length_, 0.0f);
    glEnd();
    
    glColor3f(0.0f, 1.0f, 0.0f); // Y轴 - 绿色
    glBegin(GL_LINES);
    glVertex2f(0.0f, 0.0f);
    glVertex2f(0.0f, axis_length_);
    glEnd();
    
    // 绘制坐标系名称
    if (show_names_) {
        // 在实际实现中，这里会使用QPainter绘制文本
    }
}

void TFLayer::transform()
{
    // TF图层不需要额外的变换
}

void TFLayer::drawAxis(float x, float y, float length)
{
    // 绘制坐标轴
    glBegin(GL_LINES);
    glVertex2f(x, y);
    glVertex2f(x + length, y);
    glEnd();
}
