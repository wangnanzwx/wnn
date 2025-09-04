#pragma once

#include "mcap_parser.h"
#include <map>
#include <mutex>
#include <vector>
#include <algorithm>
#include <chrono>
#include <atomic>
#include <optional>
#include <unordered_map>

class TimeWindowCache {
public:
    explicit TimeWindowCache(uint64_t window_size_ns = 10ULL * 1000000000)
        : window_size_ns_(window_size_ns)
        , total_messages_(0)
        , total_bytes_(0)
        , hit_count_(0)
        , miss_count_(0) {}
    
    void addMessage(const McapMessage& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        auto result = message_cache_.emplace(msg.timestamp_ns, msg);
        if (result.second) { // 新插入的消息
            total_messages_++;
            total_bytes_ += msg.data.size();
            
            // 维护缓存窗口
            auto it = message_cache_.begin();
            while (it != message_cache_.end() && 
                   it->first < msg.timestamp_ns - window_size_ns_) {
                total_bytes_ -= it->second.data.size();
                it = message_cache_.erase(it);
            }
        }
    }
    
    std::vector<McapMessage> getMessagesInRange(uint64_t start_time, uint64_t end_time) const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<McapMessage> result;
        
        auto it_low = message_cache_.lower_bound(start_time);
        auto it_high = message_cache_.upper_bound(end_time);
        
        for (auto it = it_low; it != it_high; ++it) {
            result.push_back(it->second);
        }
        
        return result;
    }
    
    std::optional<McapMessage> getMessageAtTime(uint64_t timestamp, uint64_t tolerance_ns = 1000000) const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        auto it = message_cache_.lower_bound(timestamp);
        if (it != message_cache_.end()) {
            if (it->first - timestamp <= tolerance_ns) {
                hit_count_++;
                return it->second;
            }
        }
        
        if (it != message_cache_.begin()) {
            --it;
            if (timestamp - it->first <= tolerance_ns) {
                hit_count_++;
                return it->second;
            }
        }
        
        miss_count_++;
        return std::nullopt;
    }
    
    bool getTimeRange(uint64_t& oldest, uint64_t& newest) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (message_cache_.empty()) {
            return false;
        }
        
        oldest = message_cache_.begin()->first;
        newest = message_cache_.rbegin()->first;
        return true;
    }
    
    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return message_cache_.size();
    }
    
    uint64_t getTotalBytes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return total_bytes_;
    }
    
    uint64_t getTotalMessages() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return total_messages_;
    }
    
    double getHitRate() const {
        uint64_t total = hit_count_ + miss_count_;
        return total > 0 ? static_cast<double>(hit_count_) / total : 0.0;
    }
    
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        message_cache_.clear();
        total_messages_ = 0;
        total_bytes_ = 0;
        hit_count_ = 0;
        miss_count_ = 0;
    }
    
    void setWindowSize(uint64_t window_size_ns) {
        std::lock_guard<std::mutex> lock(mutex_);
        window_size_ns_ = window_size_ns;
        
        // 立即应用新的窗口大小
        if (!message_cache_.empty()) {
            uint64_t newest = message_cache_.rbegin()->first;
            auto it = message_cache_.begin();
            while (it != message_cache_.end() && 
                   it->first < newest - window_size_ns_) {
                total_bytes_ -= it->second.data.size();
                it = message_cache_.erase(it);
            }
        }
    }
    
    uint64_t getWindowSize() const {
        return window_size_ns_;
    }
    
    void getStats(uint64_t& messages, uint64_t& bytes, double& hit_rate) const {
        std::lock_guard<std::mutex> lock(mutex_);
        messages = total_messages_;
        bytes = total_bytes_;
        hit_rate = getHitRate();
    }

private:
    mutable std::mutex mutex_;
    std::map<uint64_t, McapMessage> message_cache_;
    uint64_t window_size_ns_;
    uint64_t total_messages_;
    uint64_t total_bytes_;
    mutable std::atomic<uint64_t> hit_count_{0};
    mutable std::atomic<uint64_t> miss_count_{0};
};