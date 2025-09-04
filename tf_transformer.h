#ifndef TF_TRANSFORMER_H
#define TF_TRANSFORMER_H


#include "tf_frame.h"
#include <map>
#include <memory>
#include <vector>
#include <string>
#include "ros_types.h"
class TFTransformer
{
public:
    TFTransformer();
    ~TFTransformer();

    bool canTransform(const std::string& target_frame, const std::string& source_frame, const Time& time);
    bool lookupTransform(const std::string& target_frame, const std::string& source_frame, const Time& time, Transform& transform);

    void setTransform(const TransformStamped& transform);
    void setTransforms(const std::vector<TransformStamped>& transforms);
    void clearAllTransforms();  // 添加清除所有变换的方法

    std::vector<std::string> getAllFrameNames() const;

    void clearExpiredTransforms(double seconds);

private:
    std::map<std::string, std::unique_ptr<TFFrame>> frames_;
    std::map<std::string, std::vector<TransformStamped>> transform_history_;

    TFFrame* getFrame(const std::string& frame_name);
    TFFrame* createFrame(const std::string& frame_name);
};

#endif // TF_TRANSFORMER_H
