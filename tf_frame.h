#ifndef TF_FRAME_H
#define TF_FRAME_H

#include <string>
#include "ros_types.h"

class TFFrame
{
public:
    explicit TFFrame(const std::string& name);
    ~TFFrame() = default;
    
    const std::string& getName() const { return name_; }
    
    void setParent(TFFrame* parent) { parent_ = parent; }
    TFFrame* getParent() const { return parent_; }
    
    void setTransform(const Transform& transform) { transform_ = transform; }
    const Transform& getTransform() const { return transform_; }
    
private:
    std::string name_;
    TFFrame* parent_;
    Transform transform_;
};

#endif // TF_FRAME_H
