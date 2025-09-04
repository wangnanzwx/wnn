#ifndef TF_LAYER_H
#define TF_LAYER_H

#include "layer.h"
#include "tf_transformer.h"
#include <map>
#include "ros_types.h"
class TFLayer : public Layer
{
    Q_OBJECT

public:
    explicit TFLayer(const std::string& name, TFTransformer* transformer, QObject *parent = nullptr);
    ~TFLayer() override = default;

    void draw() override;
    void transform() override;
    
    void setShowNames(bool show) { show_names_ = show; }
    bool getShowNames() const { return show_names_; }
    
    void setAxisLength(float length) { axis_length_ = length; }
    float getAxisLength() const { return axis_length_; }

private:
    TFTransformer* transformer_;
    bool show_names_;
    float axis_length_;
    
    void drawAxis(float x, float y, float length);
};

#endif // TF_LAYER_H
