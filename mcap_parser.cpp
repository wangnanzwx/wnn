#define MCAP_IMPLEMENTATION
#include "mcap/reader.hpp"
#include "mcap_parser.h"
#include <fstream>
#include <iostream>
#include <algorithm>
#include <cstring>
#include <limits>
#include <thread>

// 线程安全队列实现
void ThreadSafeMessageQueue::push(const McapMessage& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.push(msg);
    cv_.notify_one();
}
bool ThreadSafeMessageQueue::pop(McapMessage& msg, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this]{ return !queue_.empty(); })) {
        msg = queue_.front();
        queue_.pop();
        return true;
    }
    return false;
}
void ThreadSafeMessageQueue::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::queue<McapMessage> empty;
    std::swap(queue_, empty);
}
size_t ThreadSafeMessageQueue::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
}

// McapParser实现
class McapParser::Impl {
public:
    mcap::McapReader reader;
    std::vector<MessageCallback> callbacks;
    std::string filename;
    bool is_open = false;
    uint64_t file_size = 0;

    std::vector<RosMessageSchema> schemas;
    std::vector<ChannelInfo> channels;
    StatisticsRecord statistics;
    std::vector<mcap::ChunkIndex> chunk_indexes;
    uint64_t next_read_start_time = 0;

    // 异步解析相关
    std::thread parser_thread_;
    std::atomic<bool> stop_requested_{false};
    ThreadSafeMessageQueue message_queue_;

    bool open(const std::string& fname) {
        filename = fname;
        std::ifstream file(fname, std::ios::binary);
        if (!file.is_open()) {
            std::cerr << "Failed to open file: " << fname << std::endl;
            return false;
        }
        file.seekg(0, std::ios::end);
        file_size = file.tellg();
        file.seekg(0, std::ios::beg);
        if (file_size == 0) {
            std::cerr << "File is empty: " << fname << std::endl;
            file.close();
            return false;
        }
        file.close();
        if (is_open) reader.close();
        auto status = reader.open(filename);
        if (!status.ok()) {
            std::cerr << "Failed to open MCAP file: " << status.message << std::endl;
            return false;
        }
        is_open = true;
        readStatisticsFromFile();
        readSchemasAndChannels();
        chunk_indexes = reader.chunkIndexes();
        next_read_start_time = statistics.message_start_time;
        return true;
    }

    void close() {
        stopAsyncParse();
        if (is_open) {
            reader.close();
            is_open = false;
        }
    }

    void startAsyncParse(uint64_t start_time, uint64_t end_time) {
        stopAsyncParse();
        stop_requested_ = false;
        message_queue_.clear();
        parser_thread_ = std::thread([this, start_time, end_time]() {
            try {
                auto messages = reader.readMessages(start_time, end_time);
                for (const auto& msgView : messages) {
                    if (stop_requested_) break;
                    auto channel_it = std::find_if(
                        channels.begin(), channels.end(),
                        [&](const ChannelInfo& ci) { return ci.channel_id == msgView.channel->id; });
                    if (channel_it != channels.end()) {
                        McapMessage msg(
                            msgView.message.logTime,
                            channel_it->topic,
                            std::vector<uint8_t>(
                                reinterpret_cast<const uint8_t*>(msgView.message.data),
                                reinterpret_cast<const uint8_t*>(msgView.message.data) + msgView.message.dataSize),
                            msgView.channel->id);
                        message_queue_.push(msg);
                    }
                }
            } catch (const std::exception& e) {
                std::cerr << "[McapParser] Async parse exception: " << e.what() << std::endl;
            }
        });
    }
    void stopAsyncParse() {
        stop_requested_ = true;
        if (parser_thread_.joinable()) parser_thread_.join();
        message_queue_.clear();
    }

    void parse() {
        if (!is_open) return;
        auto messages = reader.readMessages(next_read_start_time, std::numeric_limits<uint64_t>::max());
        for (const auto& msgView : messages) {
            auto channel_it = std::find_if(
                channels.begin(), channels.end(),
                [&](const ChannelInfo& ci) { return ci.channel_id == msgView.channel->id; });
            if (channel_it != channels.end()) {
                McapMessage msg(
                    msgView.message.logTime,
                    channel_it->topic,
                    std::vector<uint8_t>(
                        reinterpret_cast<const uint8_t*>(msgView.message.data),
                        reinterpret_cast<const uint8_t*>(msgView.message.data) + msgView.message.dataSize),
                    msgView.channel->id);
                for (const auto& callback : callbacks) {
                    callback(msg);
                }
            }
        }
    }

    void readSchemasAndChannels() {
        schemas.clear();
        channels.clear();
        const auto& schemas_map = reader.schemas();
        for (const auto& pair : schemas_map) {
            const auto& schema = *(pair.second);
            RosMessageSchema ros_schema;
            ros_schema.schema_id = schema.id;
            ros_schema.name = schema.name;
            ros_schema.encoding = schema.encoding;
            ros_schema.schema_text = std::string(reinterpret_cast<const char*>(schema.data.data()), schema.data.size());
            schemas.push_back(ros_schema);
        }
        const auto& channels_map = reader.channels();
        for (const auto& pair : channels_map) {
            const auto& channel = *(pair.second);
            ChannelInfo channel_info;
            channel_info.channel_id = channel.id;
            channel_info.schema_id = channel.schemaId;
            channel_info.topic = channel.topic;
            channel_info.message_encoding = channel.messageEncoding;
            channels.push_back(channel_info);
        }
    }

    void estimateStatisticsFromData() {
        mcap::McapReader temp_reader;
        auto status = temp_reader.open(filename);
        if (!status.ok()) return;
        uint64_t min_time = std::numeric_limits<uint64_t>::max();
        uint64_t max_time = 0;
        size_t sample_count = 0;
        const size_t MAX_SAMPLES = 10000;
        try {
            auto messages = temp_reader.readMessages();
            for (const auto& msgView : messages) {
                if (sample_count >= MAX_SAMPLES) break;
                if (msgView.message.logTime > 0) {
                    min_time = std::min(min_time, msgView.message.logTime);
                    max_time = std::max(max_time, msgView.message.logTime);
                    sample_count++;
                }
            }
        } catch (...) {}
        temp_reader.close();
        if (sample_count == 0) return;
        statistics.message_start_time = min_time;
        statistics.message_end_time = max_time;
        statistics.message_count = sample_count;
    }

    void readStatisticsFromFile() {
        auto status = reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan,
                                         [](const mcap::Status& s) {
                                             std::cerr << "摘要读取警告: " << s.message << std::endl;
                                         });
        if (!status.ok()) {
            estimateStatisticsFromData();
            return;
        }
        const auto& stats_opt = reader.statistics();
        if (stats_opt.has_value()) {
            const auto& stats = stats_opt.value();
            statistics.message_count = stats.messageCount;
            statistics.schema_count = stats.schemaCount;
            statistics.channel_count = stats.channelCount;
            statistics.attachment_count = stats.attachmentCount;
            statistics.metadata_count = stats.metadataCount;
            statistics.chunk_count = stats.chunkCount;
            statistics.message_start_time = stats.messageStartTime;
            statistics.message_end_time = stats.messageEndTime;
        } else {
            estimateStatisticsFromData();
        }
    }
};

McapParser::McapParser() : impl_(std::make_unique<Impl>()) {}
McapParser::~McapParser() { close(); }

bool McapParser::open(const std::string& filename) { return impl_->open(filename); }
void McapParser::close() { impl_->close(); }
bool McapParser::isOpen() const { return impl_->is_open; }
void McapParser::registerMessageCallback(const MessageCallback& callback) { impl_->callbacks.push_back(callback); }

void McapParser::parseAsync(uint64_t start_time, uint64_t end_time) { impl_->startAsyncParse(start_time, end_time); }
void McapParser::stopAsyncParse() { impl_->stopAsyncParse(); }
bool McapParser::getNextMessage(McapMessage& msg, int timeout_ms) { return impl_->message_queue_.pop(msg, timeout_ms); }

void McapParser::parse(const std::vector<std::string>& topics) { (void)topics; impl_->parse(); }
bool McapParser::seek(uint64_t position) { (void)position; return true; }
bool McapParser::seekToTimestamp(uint64_t timestamp_ns) {
    if (timestamp_ns == 0) {
        impl_->next_read_start_time = impl_->statistics.message_start_time;
    } else {
        impl_->next_read_start_time = std::max(timestamp_ns, impl_->statistics.message_start_time);
    }
    return true;
}

std::vector<std::string> McapParser::getAvailableTopics() const {
    std::vector<std::string> topics;
    for (const auto& channel : impl_->channels) topics.push_back(channel.topic);
    return topics;
}
std::unordered_map<std::string, RosMessageSchema> McapParser::getSchemas() const {
    std::unordered_map<std::string, RosMessageSchema> result;
    for (const auto& schema : impl_->schemas) result[schema.name] = schema;
    return result;
}
std::vector<ChannelInfo> McapParser::getChannels() const { return impl_->channels; }
uint64_t McapParser::getFileSize() const { return impl_->file_size; }
uint64_t McapParser::getDuration() const {
    if (impl_->statistics.message_end_time >= impl_->statistics.message_start_time)
        return impl_->statistics.message_end_time - impl_->statistics.message_start_time;
    return 0;
}
uint64_t McapParser::getStartTime() const { return impl_->statistics.message_start_time; }
uint64_t McapParser::getEndTime() const { return impl_->statistics.message_end_time; }
double McapParser::getProgress() const { return 1.0; }
uint64_t McapParser::getCurrentPosition() const { return 0; }
const StatisticsRecord& McapParser::getStatistics() const { return impl_->statistics; }
const std::vector<mcap::ChunkIndex>& McapParser::getChunkIndexes() const { return impl_->chunk_indexes; }
std::optional<uint64_t> McapParser::findNearestTimestamp(uint64_t target_timestamp, uint64_t tolerance_ns) const {
    (void)target_timestamp; (void)tolerance_ns; return std::nullopt;
}
