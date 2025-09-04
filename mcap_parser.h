#pragma once

#include <string>
#include <vector>
#include <unordered_map>
#include <functional>
#include <memory>
#include <cstdint>
#include <optional>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <iostream>

// Forward declarations for MCAP types
namespace mcap {
struct Schema;
struct Channel;
struct Message;
struct Statistics;
class McapReader;
struct ChunkIndex;
}

struct McapMessage {
    uint64_t timestamp_ns = 0;
    std::string topic;
    std::vector<uint8_t> data;
    uint16_t channel_id = 0;

    McapMessage() = default;
    McapMessage(uint64_t ts, const std::string& t, const std::vector<uint8_t>& d, uint16_t cid = 0)
        : timestamp_ns(ts), topic(t), data(d), channel_id(cid) {}
};

struct RosMessageSchema {
    std::string name;
    std::string encoding;
    std::string schema_text;
    uint16_t schema_id = 0;
};

struct ChannelInfo {
    std::string topic;
    uint16_t schema_id = 0;
    uint16_t channel_id = 0;
    std::string message_encoding;
};

struct StatisticsRecord {
    uint64_t message_count = 0;
    uint64_t schema_count = 0;
    uint64_t channel_count = 0;
    uint64_t attachment_count = 0;
    uint64_t metadata_count = 0;
    uint64_t chunk_count = 0;
    uint64_t message_start_time = 0;
    uint64_t message_end_time = 0;
};

using MessageCallback = std::function<void(const McapMessage&)>;

// 线程安全队列
class ThreadSafeMessageQueue {
public:
    void push(const McapMessage& msg);
    bool pop(McapMessage& msg, int timeout_ms = 10);
    void clear();
    size_t size() const;
private:
    mutable std::mutex mutex_;
    std::queue<McapMessage> queue_;
    std::condition_variable cv_;
};

class McapParser {
public:
    McapParser();
    ~McapParser();

    bool open(const std::string& filename);
    void close();
    bool isOpen() const;

    void registerMessageCallback(const MessageCallback& callback);

    // 异步解析接口
    void parseAsync(uint64_t start_time, uint64_t end_time);
    void stopAsyncParse();
    bool getNextMessage(McapMessage& msg, int timeout_ms = 10);

    // 同步解析（兼容旧逻辑）
    void parse(const std::vector<std::string>& topics = {});
    bool seek(uint64_t position);
    bool seekToTimestamp(uint64_t timestamp_ns);

    std::vector<std::string> getAvailableTopics() const;
    std::unordered_map<std::string, RosMessageSchema> getSchemas() const;
    std::vector<ChannelInfo> getChannels() const;

    uint64_t getFileSize() const;
    uint64_t getDuration() const;
    uint64_t getStartTime() const;
    uint64_t getEndTime() const;

    double getProgress() const;
    uint64_t getCurrentPosition() const;

    const StatisticsRecord& getStatistics() const;
    const std::vector<mcap::ChunkIndex>& getChunkIndexes() const;

    std::optional<uint64_t> findNearestTimestamp(uint64_t target_timestamp, uint64_t tolerance_ns = 1000000) const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
