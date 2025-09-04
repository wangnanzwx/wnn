#pragma once

#include "mcap_parser.h"
#include "data_fifo.h"
#include "time_window_cache.h"
#include <atomic>
#include <thread>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <deque>
#include <optional>

enum class SeekMode {
    EXACT,           // Seek exactly to timestamp
    NEAREST_KEYFRAME,// Seek to nearest keyframe
    SMOOTH,          // Smooth seek using cached data
    PRECISE          // Precise seek for frame stepping
};

enum class PlaybackState {
    STOPPED,         // Completely stopped
    PLAYING,         // Playing
    PAUSED,          // Paused
    SEEKING,         // Seeking
    BUFFERING,       // Buffering
    ERROR            // Error state
};

struct PipelineStatistics {
    uint64_t messages_processed = 0;
    uint64_t messages_dropped = 0;
    uint64_t bytes_processed = 0;
    double processing_rate = 0;    // Messages per second
    double playback_rate = 0;      // Messages per second
    double buffer_level = 0;       // Buffer fill level 0-1
    uint64_t cache_messages = 0;
    uint64_t cache_bytes = 0;
    double cache_hit_rate = 0;
    uint64_t cache_size = 0;       // Add this line
};

class FoxglovePipeline {
public:
    explicit FoxglovePipeline();
    ~FoxglovePipeline();
    
    // Lifecycle management
    bool start(const std::string& filename);
    void stop();
    void pause();
    void resume();
    
    // Playback control
    void setPlaybackSpeed(double speed);
    double getPlaybackSpeed() const;
    
    void setLoopEnabled(bool enabled);
    bool getLoopEnabled() const;
    
    void seek(uint64_t timestamp_ns, SeekMode mode = SeekMode::SMOOTH);
    void seekToPercentage(double percentage, SeekMode mode = SeekMode::SMOOTH);
    void stepForward(int frames = 1);
    void stepBackward(int frames = 1);
    
    // State query
    PlaybackState getState() const;
    bool isPlaying() const;
    bool isPaused() const;
    bool isSeeking() const;
    bool isReady() const;
    
    uint64_t getCurrentTime() const;
    uint64_t getDuration() const;
    double getBufferLevel() const;
    
    // Data callback
    using DataCallback = std::function<void(const McapMessage&)>;
    void setDataCallback(DataCallback callback);
    
    // Topic management
    std::vector<std::string> getAvailableTopics() const;
    void setTopicFilter(const std::vector<std::string>& topics);
    void clearTopicFilter();
    void addTopic(const std::string& topic);
    void removeTopic(const std::string& topic);
    
    // Statistics
    PipelineStatistics getStatistics() const;
    void resetStatistics();
    
    // Cache management
    void setCacheWindowSize(uint64_t window_seconds);
    uint64_t getCacheWindowSize() const;
    void clearCache();
    
    // Performance tuning
    void setBufferSize(size_t input_size, size_t output_size);
    void setWorkerThreads(unsigned int count);

private:
    // Processing threads
    void parserThreadFunc();
    void processingThreadFunc();
    void playbackThreadFunc();
    void monitoringThreadFunc();
    void statisticsThreadFunc();
    
    // Helper methods
    void changeState(PlaybackState new_state, const std::string& reason = "");
    void updateStatistics();
    void cleanup();
    void handleSeek(uint64_t timestamp_ns, SeekMode mode);
    
    bool loadFileIndex();
    bool seekInFile(uint64_t timestamp_ns);
    void preloadAroundTimestamp(uint64_t timestamp_ns);
    uint64_t estimateDurationFromFile() const;
    
    // Timestamp management
    uint64_t calculateFrameDuration() const;
    std::optional<uint64_t> findNearestKeyframe(uint64_t timestamp_ns) const;
    
    // Member variables
    std::atomic<PlaybackState> state_{PlaybackState::STOPPED};
    std::atomic<uint64_t> current_timestamp_{0};
    std::atomic<uint64_t> duration_ns_{0};
    std::atomic<double> playback_speed_{1.0};
    std::atomic<bool> loop_enabled_{false};
    std::atomic<bool> stop_requested_{false};
    
    std::unique_ptr<McapParser> parser_;
    ThreadSafeFifo<McapMessage> input_queue_;
    ThreadSafeFifo<McapMessage> output_queue_;
    TimeWindowCache time_cache_;
    
    std::thread parser_thread_;
    std::thread processing_thread_;
    std::thread playback_thread_;
    std::thread monitor_thread_;
    std::thread stats_thread_;
    
    DataCallback data_callback_;
    std::vector<std::string> topic_filter_;
    
    mutable std::mutex state_mutex_;
    std::condition_variable state_cv_;
    
    PipelineStatistics stats_;
    mutable std::mutex stats_mutex_;
    
    std::string current_filename_;
    uint64_t file_start_time_ = 0;
    
    // Performance configuration
    size_t input_queue_size_ = 1000;
    size_t output_queue_size_ = 500;
    unsigned int worker_threads_ = 2;
    uint64_t cache_window_seconds_ = 10;
    
    // Time tracking
    std::chrono::steady_clock::time_point last_stat_update_;
    std::chrono::steady_clock::time_point last_playback_update_;
    uint64_t last_processed_count_ = 0;
    uint64_t last_playback_count_ = 0;
    
    // Seek state
    std::atomic<bool> seek_in_progress_{false};
    std::atomic<uint64_t> seek_target_{0};
    SeekMode current_seek_mode_ = SeekMode::SMOOTH;
};
