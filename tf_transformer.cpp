#include "tf_transformer.h"
#include <iostream>
#include <algorithm>

TFTransformer::TFTransformer()
{
    // 创建默认的map和base_link帧
    createFrame("map");
    createFrame("base_link");
}

TFTransformer::~TFTransformer()
{
}

bool TFTransformer::canTransform(const std::string& target_frame, const std::string& source_frame, const Time& time)
{
    return frames_.find(target_frame) != frames_.end() &&
           frames_.find(source_frame) != frames_.end();
}

bool TFTransformer::lookupTransform(const std::string& target_frame, const std::string& source_frame, const Time& time, Transform& transform)
{
    if (!canTransform(target_frame, source_frame, time)) {
        return false;
    }

    // 查找历史数据进行时间插值
    std::string key = source_frame + "->" + target_frame;
    auto it = transform_history_.find(key);
    if (it != transform_history_.end() && !it->second.empty()) {
        const auto& history = it->second;

        // 精确匹配时间戳
        for (const auto& trans : history) {
            if (trans.header.stamp.sec == time.sec && trans.header.stamp.nanosec == time.nanosec) {
                transform = trans.transform;
                return true;
            }
        }

        // 时间插值（简化版）
        if (history.size() >= 2) {
            // 找到最接近的时间点
            auto lower = std::lower_bound(history.begin(), history.end(), time,
                                          [](const TransformStamped& a, const Time& b) {
                                              if (a.header.stamp.sec != b.sec)
                                                  return a.header.stamp.sec < b.sec;
                                              return a.header.stamp.nanosec < b.nanosec;
                                          });

            if (lower != history.end() && lower != history.begin()) {
                auto upper = lower;
                auto lower_it = --lower;

                // 简化的线性插值
                double t_diff = (upper->header.stamp.sec - lower_it->header.stamp.sec) +
                                (upper->header.stamp.nanosec - lower_it->header.stamp.nanosec) / 1e9;
                double t_ratio = 0.5; // 简化处理

                if (t_diff > 0) {
                    double target_diff = (time.sec - lower_it->header.stamp.sec) +
                                         (time.nanosec - lower_it->header.stamp.nanosec) / 1e9;
                    t_ratio = target_diff / t_diff;
                }

                // 插值变换
                transform.translation.x = lower_it->transform.translation.x +
                                          t_ratio * (upper->transform.translation.x - lower_it->transform.translation.x);
                transform.translation.y = lower_it->transform.translation.y +
                                          t_ratio * (upper->transform.translation.y - lower_it->transform.translation.y);
                transform.translation.z = lower_it->transform.translation.z +
                                          t_ratio * (upper->transform.translation.z - lower_it->transform.translation.z);

                // 简化四元数插值（球面线性插值 Slerp 的简化版）
                transform.rotation = lower_it->transform.rotation;
                return true;
            }
        }

        // 如果没有找到合适的历史数据，使用最新的
        transform = history.back().transform;
        return true;
    }

    // 默认实现
    transform.translation = Vector3(0, 0, 0);
    transform.rotation = Quaternion(0, 0, 0, 1);
    return true;
}

void TFTransformer::setTransform(const TransformStamped& transform)
{
    // 创建帧如果不存在
    TFFrame* parent = getFrame(transform.header.frame_id);
    if (!parent) {
        parent = createFrame(transform.header.frame_id);
    }

    TFFrame* child = getFrame(transform.child_frame_id);
    if (!child) {
        child = createFrame(transform.child_frame_id);
    }

    child->setParent(parent);
    child->setTransform(transform.transform);

    // 存储历史变换数据
    std::string key = transform.child_frame_id + "->" + transform.header.frame_id;

    // 检查是否已存在相同时间戳的变换，如果存在则替换
    auto& history = transform_history_[key];
    bool found = false;
    for (auto it = history.begin(); it != history.end(); ++it) {
        if (it->header.stamp.sec == transform.header.stamp.sec &&
            it->header.stamp.nanosec == transform.header.stamp.nanosec) {
            *it = transform;  // 替换已存在的变换
            found = true;
            break;
        }
    }

    if (!found) {
        history.push_back(transform);
    }

    // 限制历史数据数量
    if (history.size() > 100) {
        history.erase(history.begin());
    }
}

void TFTransformer::setTransforms(const std::vector<TransformStamped>& transforms)
{
    for (const auto& transform : transforms) {
        setTransform(transform);
    }
}

void TFTransformer::clearAllTransforms()
{
    transform_history_.clear();
}

std::vector<std::string> TFTransformer::getAllFrameNames() const
{
    std::vector<std::string> names;
    for (const auto& pair : frames_) {
        names.push_back(pair.first);
    }
    return names;
}

void TFTransformer::clearExpiredTransforms(double seconds)
{
    Time current_time;
    // 在实际应用中，应该使用系统时间

    for (auto& pair : transform_history_) {
        auto& history = pair.second;
        history.erase(
            std::remove_if(history.begin(), history.end(),
                           [&current_time, seconds](const TransformStamped& trans) {
                               double time_diff = (current_time.sec - trans.header.stamp.sec) +
                                                  (current_time.nanosec - trans.header.stamp.nanosec) / 1e9;
                               return time_diff > seconds;
                           }),
            history.end());
    }
}

TFFrame* TFTransformer::getFrame(const std::string& frame_name)
{
    auto it = frames_.find(frame_name);
    if (it != frames_.end()) {
        return it->second.get();
    }
    return nullptr;
}

TFFrame* TFTransformer::createFrame(const std::string& frame_name)
{
    if (frames_.find(frame_name) != frames_.end()) {
        return getFrame(frame_name);
    }

    frames_[frame_name] = std::make_unique<TFFrame>(frame_name);
    return frames_[frame_name].get();
}
