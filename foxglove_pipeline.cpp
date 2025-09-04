#include "foxglove_pipeline.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

FoxglovePipeline::FoxglovePipeline()
    : state_(PlaybackState::STOPPED)
    , current_timestamp_(0)
    , duration_ns_(0)
    , playback_speed_(1.0)
    , loop_enabled_(false)
    , stop_requested_(false)
    , input_queue_size_(350000)
    , output_queue_size_(350000)
    , worker_threads_(std::max(1u, std::thread::hardware_concurrency() - 2))
    , cache_window_seconds_(10)
{
    stats_.messages_processed = 0;
    stats_.messages_dropped = 0;
    stats_.bytes_processed = 0;
    stats_.processing_rate = 0;
    stats_.playback_rate = 0;
    stats_.buffer_level = 0;
    stats_.cache_messages = 0;
    stats_.cache_bytes = 0;
    stats_.cache_hit_rate = 0;

    last_stat_update_ = std::chrono::steady_clock::now();
    last_playback_update_ = std::chrono::steady_clock::now();
}

FoxglovePipeline::~FoxglovePipeline()
{
    stop();
}

bool FoxglovePipeline::start(const std::string& filename)
{
    std::cout << "FoxglovePipeline starting with file: " << filename << std::endl;

    if (state_ != PlaybackState::STOPPED) {
        stop();
    }

    try {
        parser_ = std::make_unique<McapParser>();
        if (!parser_->open(filename)) {
            std::string error_msg = "Failed to open file: " + filename + " (File may not exist, not be readable, or not be a valid MCAP file)";
            changeState(PlaybackState::ERROR, error_msg);
            return false;
        }
        parser_->registerMessageCallback([this](const McapMessage& msg) {
            if (stop_requested_.load()) return;
            if (!topic_filter_.empty()) {
                if (std::find(topic_filter_.begin(), topic_filter_.end(), msg.topic) == topic_filter_.end()) {
                    return;
                }
            }
            if (!input_queue_.push(McapMessage(msg), std::chrono::milliseconds(100))) {
                std::lock_guard<std::mutex> lock(stats_mutex_);
                stats_.messages_dropped++;
            }
        });
        clearTopicFilter();
        current_filename_ = filename;
        stop_requested_ = false;
        input_queue_.setMaxSize(input_queue_size_);
        output_queue_.setMaxSize(output_queue_size_);
        time_cache_.setWindowSize(cache_window_seconds_ * 1000000000ULL);

        if (!loadFileIndex()) {
            std::string error_msg = "Failed to load file index for: " + filename;
            changeState(PlaybackState::ERROR, error_msg);
            return false;
        }

        parser_thread_ = std::thread(&FoxglovePipeline::parserThreadFunc, this);
        processing_thread_ = std::thread(&FoxglovePipeline::processingThreadFunc, this);
        playback_thread_ = std::thread(&FoxglovePipeline::playbackThreadFunc, this);
        monitor_thread_ = std::thread(&FoxglovePipeline::monitoringThreadFunc, this);
        stats_thread_ = std::thread(&FoxglovePipeline::statisticsThreadFunc, this);

        changeState(PlaybackState::BUFFERING, "Buffering data");
        return true;

    } catch (const std::exception& e) {
        std::string error_msg = "Failed to start pipeline for file " + filename + ": " + e.what();
        std::cerr << error_msg << std::endl;
        changeState(PlaybackState::ERROR, error_msg);
        return false;
    } catch (...) {
        std::string error_msg = "Failed to start pipeline for file " + filename + ": Unknown error";
        std::cerr << error_msg << std::endl;
        changeState(PlaybackState::ERROR, error_msg);
        return false;
    }
}

void FoxglovePipeline::stop()
{
    stop_requested_.store(true);
    state_cv_.notify_all();
    changeState(PlaybackState::STOPPED, "Stopping pipeline");
    input_queue_.stop();
    output_queue_.stop();

    auto wait_for_thread = [](std::thread& thread, const std::string& name) {
        if (thread.joinable()) {
            std::cout << "Waiting for " << name << " thread..." << std::endl;
            std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            while (thread.joinable()) {
                std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::seconds>(now - start).count() > 5) {
                    std::cerr << "Timeout waiting for " << name << " thread to join" << std::endl;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            try {
                if (thread.joinable()) {
                    thread.join();
                    std::cout << name << " thread joined successfully" << std::endl;
                }
            } catch (const std::exception& e) {
                std::cerr << "Error joining " << name << " thread: " << e.what() << std::endl;
            }
        }
    };

    wait_for_thread(parser_thread_, "parser");
    wait_for_thread(processing_thread_, "processing");
    wait_for_thread(playback_thread_, "playback");
    wait_for_thread(monitor_thread_, "monitor");
    wait_for_thread(stats_thread_, "stats");

    cleanup();
    input_queue_.restart();
    output_queue_.restart();
    stop_requested_.store(false);
}

void FoxglovePipeline::pause()
{
    if (state_ == PlaybackState::PLAYING) {
        changeState(PlaybackState::PAUSED, "Playback paused");
    }
}

void FoxglovePipeline::resume()
{
    if (state_ == PlaybackState::PAUSED) {
        changeState(PlaybackState::PLAYING, "Playback resumed");
    }
}

void FoxglovePipeline::setPlaybackSpeed(double speed)
{
    playback_speed_ = std::clamp(speed, 0.1, 10.0);
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.playback_rate = stats_.processing_rate * playback_speed_;
}

double FoxglovePipeline::getPlaybackSpeed() const
{
    return playback_speed_;
}

void FoxglovePipeline::setLoopEnabled(bool enabled)
{
    loop_enabled_ = enabled;
}

bool FoxglovePipeline::getLoopEnabled() const
{
    return loop_enabled_;
}

void FoxglovePipeline::seek(uint64_t timestamp_ns, SeekMode mode)
{
    std::unique_lock<std::mutex> lock(state_mutex_);
    PlaybackState old_state = state_;
    changeState(PlaybackState::SEEKING, "Seeking to timestamp");
    
    current_timestamp_ = timestamp_ns;
    seek_target_ = timestamp_ns;
    current_seek_mode_ = mode;
    seek_in_progress_ = true;
    
    // 清空队列和缓存
    input_queue_.clear();
    output_queue_.clear();
    time_cache_.clear();
    
    // 通知所有等待的线程
    state_cv_.notify_all();
    
    // 如果之前是播放状态，seek完成后恢复播放
    if (old_state == PlaybackState::PLAYING) {
        changeState(PlaybackState::PLAYING, "Playback resumed after seek");
    } else {
        changeState(PlaybackState::PAUSED, "Paused after seek");
    }
    
    seek_in_progress_ = false;
}

void FoxglovePipeline::seekToPercentage(double percentage, SeekMode mode)
{
    if (duration_ns_ > 0) {
        uint64_t target_time = file_start_time_ + static_cast<uint64_t>(percentage * duration_ns_);
        seek(target_time, mode);
    }
}

void FoxglovePipeline::stepForward(int frames)
{
    // 使用更精确的帧持续时间计算
    uint64_t frame_duration = calculateFrameDuration();
    uint64_t target_time = current_timestamp_ + frames * frame_duration;
    seek(target_time, SeekMode::PRECISE);
}

void FoxglovePipeline::stepBackward(int frames)
{
    // 使用更精确的帧持续时间计算
    uint64_t frame_duration = calculateFrameDuration();
    uint64_t target_time = current_timestamp_ - frames * frame_duration;
    seek(target_time, SeekMode::PRECISE);
}

PlaybackState FoxglovePipeline::getState() const
{
    return state_;
}

bool FoxglovePipeline::isPlaying() const
{
    return state_ == PlaybackState::PLAYING;
}

bool FoxglovePipeline::isPaused() const
{
    return state_ == PlaybackState::PAUSED;
}

bool FoxglovePipeline::isSeeking() const
{
    return state_ == PlaybackState::SEEKING;
}

bool FoxglovePipeline::isReady() const
{
    return state_ == PlaybackState::PAUSED || state_ == PlaybackState::PLAYING;
}

uint64_t FoxglovePipeline::getCurrentTime() const
{
    return current_timestamp_;
}

uint64_t FoxglovePipeline::getDuration() const
{
    return duration_ns_;
}

double FoxglovePipeline::getBufferLevel() const
{
    return stats_.buffer_level;
}

void FoxglovePipeline::setDataCallback(DataCallback callback)
{
    data_callback_ = callback;
}

std::vector<std::string> FoxglovePipeline::getAvailableTopics() const
{
    if (parser_) {
        return parser_->getAvailableTopics();
    }
    return {};
}

void FoxglovePipeline::setTopicFilter(const std::vector<std::string>& topics)
{
    topic_filter_ = topics;
}

void FoxglovePipeline::clearTopicFilter()
{
    topic_filter_.clear();
}

void FoxglovePipeline::addTopic(const std::string& topic)
{
    if (std::find(topic_filter_.begin(), topic_filter_.end(), topic) == topic_filter_.end()) {
        topic_filter_.push_back(topic);
    }
}

void FoxglovePipeline::removeTopic(const std::string& topic)
{
    topic_filter_.erase(
        std::remove(topic_filter_.begin(), topic_filter_.end(), topic),
        topic_filter_.end());
}

PipelineStatistics FoxglovePipeline::getStatistics() const
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    PipelineStatistics stats = stats_;
    stats.cache_size = time_cache_.size();
    return stats;
}

void FoxglovePipeline::resetStatistics()
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.messages_processed = 0;
    stats_.messages_dropped = 0;
    stats_.bytes_processed = 0;
    stats_.processing_rate = 0;
    stats_.playback_rate = 0;
    stats_.cache_messages = 0;
    stats_.cache_bytes = 0;
    stats_.cache_hit_rate = 0;
    
    time_cache_.clear();
}

void FoxglovePipeline::setCacheWindowSize(uint64_t window_seconds)
{
    cache_window_seconds_ = window_seconds;
    time_cache_.setWindowSize(window_seconds * 1000000000ULL);
}

uint64_t FoxglovePipeline::getCacheWindowSize() const
{
    return cache_window_seconds_;
}

void FoxglovePipeline::clearCache()
{
    time_cache_.clear();
}

void FoxglovePipeline::setBufferSize(size_t input_size, size_t output_size)
{
    input_queue_size_ = input_size;
    output_queue_size_ = output_size;
    input_queue_.setMaxSize(input_size);
    output_queue_.setMaxSize(output_size);
}

void FoxglovePipeline::setWorkerThreads(unsigned int count)
{
    worker_threads_ = std::max(1u, count);
}

void FoxglovePipeline::parserThreadFunc()
{
    try {
        if (!parser_) {
            changeState(PlaybackState::ERROR, "Parser not initialized");
            return;
        }

        uint64_t last_window_start = 0;
        while (!stop_requested_.load()) {
            PlaybackState state = state_.load();
            if (state == PlaybackState::PLAYING || state == PlaybackState::BUFFERING || state == PlaybackState::PAUSED) {
                uint64_t start = current_timestamp_;
                uint64_t end = start + cache_window_seconds_ * 1000000000ULL;

                // 只有窗口变化或seek时才重新解析
                if (start != last_window_start) {
                    parser_->parseAsync(start, end);
                    last_window_start = start;
                }

                McapMessage msg;
                while (parser_->getNextMessage(msg, 100)) {
                    if (stop_requested_.load()) break;
                    if (!topic_filter_.empty() &&
                        std::find(topic_filter_.begin(), topic_filter_.end(), msg.topic) == topic_filter_.end()) {
                        continue;
                    }
                    if (!input_queue_.push(std::move(msg), std::chrono::milliseconds(100))) {
                        std::lock_guard<std::mutex> lock(stats_mutex_);
                        stats_.messages_dropped++;
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } catch (const std::exception& e) {
        std::cerr << "Parser thread error: " << e.what() << std::endl;
        changeState(PlaybackState::ERROR, std::string("Parser error: ") + e.what());
    } catch (...) {
        std::cerr << "Unknown parser thread error" << std::endl;
        changeState(PlaybackState::ERROR, "Unknown parser error");
    }
    std::cout << "Parser thread exiting normally" << std::endl;
}

void FoxglovePipeline::processingThreadFunc() {
    auto last_update = std::chrono::steady_clock::now();
    uint64_t processed_count = 0;
    uint64_t processed_bytes = 0;

    while (!stop_requested_.load()) {
        auto msg_opt = input_queue_.pop(std::chrono::milliseconds(100));
        if (msg_opt) {
            McapMessage msg = std::move(*msg_opt);
            time_cache_.addMessage(msg);
            if (output_queue_.push(std::move(msg), std::chrono::milliseconds(100))) {
                processed_count++;
                processed_bytes += msg.data.size();
            }
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::seconds>(now - last_update).count() >= 1) {
                std::lock_guard<std::mutex> lock(stats_mutex_);
                stats_.messages_processed += processed_count;
                stats_.bytes_processed += processed_bytes;
                stats_.processing_rate = processed_count;
                processed_count = 0;
                processed_bytes = 0;
                last_update = now;
            }
        } else if (state_ == PlaybackState::PAUSED && input_queue_.empty()) {
            std::unique_lock<std::mutex> lock(state_mutex_);
            state_cv_.wait_for(lock, std::chrono::milliseconds(100),
                               [this]() { return state_ != PlaybackState::PAUSED || stop_requested_.load(); });
        }
    }
    std::cout << "[ProcessingThread] Exiting due to stop request" << std::endl;
}

void FoxglovePipeline::playbackThreadFunc() {
    constexpr uint64_t PRELOAD_AHEAD_NS   = 500'000'000ULL;
    constexpr uint64_t PRELOAD_CHUNK_NS   = 1'000'000'000ULL;

    while (!stop_requested_.load(std::memory_order_acquire)) {
        if (state_ != PlaybackState::PLAYING) {
            std::unique_lock<std::mutex> lock(state_mutex_);
            state_cv_.wait(lock, [this] {
                return state_ == PlaybackState::PLAYING || stop_requested_.load();
            });
            continue;
        }

        auto msg_opt = output_queue_.pop(std::chrono::milliseconds(10));
        if (msg_opt) {
            McapMessage msg = std::move(*msg_opt);
            uint64_t msg_time = msg.timestamp_ns;

            if (msg_time < current_timestamp_) continue;

            if (msg_time > current_timestamp_) {
                int64_t wait_ns = static_cast<int64_t>((msg_time - current_timestamp_) / playback_speed_);
                if (wait_ns > 10'000) {
                    auto deadline = std::chrono::steady_clock::now() + std::chrono::nanoseconds(wait_ns);
                    while (std::chrono::steady_clock::now() < deadline) {
                        if (stop_requested_.load() || state_ != PlaybackState::PLAYING) break;
                        std::this_thread::sleep_for(std::chrono::microseconds(100));
                    }
                }
            }

            current_timestamp_ = msg_time;
            if (data_callback_) data_callback_(msg);

            if (loop_enabled_ && current_timestamp_ >= file_start_time_ + duration_ns_) {
                seek(file_start_time_, SeekMode::SMOOTH);
            }
            continue;
        }

        if (current_timestamp_ >= file_start_time_ + duration_ns_) {
            if (loop_enabled_) {
                seek(file_start_time_, SeekMode::SMOOTH);
            } else {
                changeState(PlaybackState::PAUSED, "End of file");
            }
            continue;
        }

        // 当队列为空时，触发新的解析
        if (parser_) {
            // 重新解析下一时间段的数据
            uint64_t start_time = current_timestamp_;
            uint64_t end_time = start_time + PRELOAD_CHUNK_NS;
            parser_->parseAsync(start_time, end_time);
            
            // 给解析一些时间来填充队列
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
}

void FoxglovePipeline::monitoringThreadFunc()
{
    while (!stop_requested_) {
        double buffer_level = static_cast<double>(output_queue_.size()) / output_queue_size_;
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.buffer_level = buffer_level;
        uint64_t cache_msgs, cache_bytes;
        double cache_hit_rate;
        time_cache_.getStats(cache_msgs, cache_bytes, cache_hit_rate);
        stats_.cache_messages = cache_msgs;
        stats_.cache_bytes = cache_bytes;
        stats_.cache_hit_rate = cache_hit_rate;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void FoxglovePipeline::statisticsThreadFunc()
{
    while (!stop_requested_.load())
    {
        {
            std::unique_lock<std::mutex> lock(state_mutex_);
            state_cv_.wait_for(lock, std::chrono::milliseconds(500),
                               [this] {
                                   return state_ == PlaybackState::PLAYING || stop_requested_;
                               });
        }
        if (state_ == PlaybackState::PLAYING)
            updateStatistics();
    }
}

void FoxglovePipeline::changeState(PlaybackState new_state, const std::string& reason)
{
    PlaybackState old_state = state_.exchange(new_state);
    if (old_state != new_state)
    {
        std::cout << "State change: " << static_cast<int>(old_state)
        << " -> " << static_cast<int>(new_state)
        << " (" << reason << ")" << std::endl;
    }
    state_cv_.notify_all();
}

void FoxglovePipeline::updateStatistics()
{
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_stat_update_).count();
    if (duration > 0) {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.processing_rate = (stats_.messages_processed - last_processed_count_) * 1000.0 / duration;
        stats_.playback_rate = stats_.processing_rate * playback_speed_;
        last_processed_count_ = stats_.messages_processed;
    }
    last_stat_update_ = now;
}

void FoxglovePipeline::cleanup()
{
    // 清理资源
    time_cache_.clear();
    input_queue_.clear();
    output_queue_.clear();
    
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.messages_processed = 0;
    stats_.messages_dropped = 0;
    stats_.bytes_processed = 0;
    stats_.processing_rate = 0;
    stats_.playback_rate = 0;
    stats_.buffer_level = 0;
    stats_.cache_messages = 0;
    stats_.cache_bytes = 0;
    stats_.cache_hit_rate = 0;
}

void FoxglovePipeline::handleSeek(uint64_t timestamp_ns, SeekMode mode)
{
    (void)timestamp_ns;
    (void)mode;
    // 处理seek逻辑
}

bool FoxglovePipeline::loadFileIndex()
{
    if (!parser_) return false;
    
    // 加载文件索引信息
    file_start_time_ = parser_->getStartTime();
    duration_ns_ = parser_->getDuration();
    
    return true;
}

bool FoxglovePipeline::seekInFile(uint64_t timestamp_ns)
{
    if (!parser_) return false;
    return parser_->seekToTimestamp(timestamp_ns);
}

void FoxglovePipeline::preloadAroundTimestamp(uint64_t timestamp_ns)
{
    (void)timestamp_ns;
    // 预加载时间戳附近的数据
}

uint64_t FoxglovePipeline::estimateDurationFromFile() const
{
    if (!parser_) return 0;
    return parser_->getDuration();
}

uint64_t FoxglovePipeline::calculateFrameDuration() const
{
    // 基于统计信息估算帧持续时间
    std::lock_guard<std::mutex> lock(stats_mutex_);
    if (stats_.processing_rate > 0) {
        // 假设每秒处理的消息数即为帧率
        return static_cast<uint64_t>(1000000000.0 / stats_.processing_rate);
    }
    // 默认值：33ms (约30fps)
    return 33ULL * 1000000ULL;
}

std::optional<uint64_t> FoxglovePipeline::findNearestKeyframe(uint64_t timestamp_ns) const
{
    (void)timestamp_ns;
    // 查找最近的关键帧
    return std::nullopt;
}