#pragma once

#include <queue>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <atomic>
#include <optional>

template<typename T>
class ThreadSafeFifo {
public:
    explicit ThreadSafeFifo(size_t max_size = 1000) 
        : max_size_(max_size), 
          dropped_count_(0),
          total_pushed_(0),
          total_popped_(0) {}
    
    bool push(T&& item, std::chrono::milliseconds timeout = std::chrono::milliseconds(100)) {
        std::unique_lock<std::mutex> lock(mutex_);
        
        if (not_full_.wait_for(lock, timeout, [this]() { 
            return queue_.size() < max_size_ || stop_requested_; 
        })) {
            if (stop_requested_) return false;
            
            queue_.push(std::move(item));
            total_pushed_++;
            
            lock.unlock();
            not_empty_.notify_one();
            return true;
        }
        
        dropped_count_++;
        return false;
    }
    
    std::optional<T> pop(std::chrono::milliseconds timeout = std::chrono::milliseconds(100)) {
        std::unique_lock<std::mutex> lock(mutex_);
        
        if (not_empty_.wait_for(lock, timeout, [this]() { 
            return !queue_.empty() || stop_requested_; 
        })) {
            if (stop_requested_ && queue_.empty()) return std::nullopt;
            
            T item = std::move(queue_.front());
            queue_.pop();
            total_popped_++;
            
            lock.unlock();
            not_full_.notify_one();
            return item;
        }
        
        return std::nullopt;
    }
    
    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }
    
    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }
    
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        while (!queue_.empty()) {
            queue_.pop();
        }
        not_full_.notify_all();
    }
    
    size_t getDroppedCount() const {
        return dropped_count_.load();
    }
    
    uint64_t getTotalPushed() const {
        return total_pushed_.load();
    }
    
    uint64_t getTotalPopped() const {
        return total_popped_.load();
    }
    
    void resetCounters() {
        dropped_count_ = 0;
        total_pushed_ = 0;
        total_popped_ = 0;
    }
    
    void setMaxSize(size_t max_size) {
        std::lock_guard<std::mutex> lock(mutex_);
        max_size_ = max_size;
        not_full_.notify_all();
    }
    
    void stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_requested_ = true;
        not_full_.notify_all();
        not_empty_.notify_all();
    }
    
    void restart() {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_requested_ = false;
    }

private:
    std::queue<T> queue_;
    mutable std::mutex mutex_;
    std::condition_variable not_empty_;
    std::condition_variable not_full_;
    size_t max_size_;
    
    std::atomic<size_t> dropped_count_{0};
    std::atomic<uint64_t> total_pushed_{0};
    std::atomic<uint64_t> total_popped_{0};
    std::atomic<bool> stop_requested_{false};
};