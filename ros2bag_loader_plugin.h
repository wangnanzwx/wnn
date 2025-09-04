#pragma once

#include <QObject>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QSlider>
#include <QPushButton>
#include <QLabel>
#include <QComboBox>
#include <QCheckBox>
#include <QFileInfo>
#include <QTimer>
#include <QProgressBar>
#include <QGroupBox>
#include <memory>
#include <map>
#include "foxglove_pipeline.h"
#include "ros_types.h"

// 前向声明
namespace mapviz {
    class LayerManager;
}

class Ros2BagLoaderPlugin : public QObject
{
    Q_OBJECT

public:
    Ros2BagLoaderPlugin();
    ~Ros2BagLoaderPlugin() override;

    // 初始化
    bool Initialize();
    void Shutdown();
    
    // 自定义方法
    void loadFile(const std::string& filename);
    void unloadFile();
    bool isFileLoaded() const;
    
    // 设置LayerManager
    void setLayerManager(mapviz::LayerManager* layer_manager) { layer_manager_ = layer_manager; }
    
    // 获取配置界面
    QWidget* getConfigWidget(QWidget* parent = nullptr);
    void dispatchMessageByType(const McapMessage& msg);
signals:
    void playbackStateChanged(PlaybackState state);
    void playbackTimeChanged(uint64_t timestamp_ns);
    void playbackSpeedChanged(double speed);
    void messageReceived(const McapMessage& msg); // 新增信号
    void playbackPaused();  // ✅ FIX 新增
    void playbackResumed(); // ✅ FIX 新增
public slots:
    void onOpenFile();
    void onPlay();
    void onPause();
    void onStop();
    void onSpeedChanged(int index);
    void onLoopToggled(bool checked);
    void onSeek(int value);
    void onSeekPressed();
    void onSeekReleased();
    void onFrameStepForward();
    void onFrameStepBackward();
    void updateStatusDisplay();
    void requestRedraw();

private:
    void setupUi();
    void setupConnections();
    void updatePlaybackControls(bool enable);
    void shutdown();
    
    void handleNewMessage(const McapMessage& msg);
    void handlePointCloudMessage(const McapMessage& msg);
    void handleTFMessage(const McapMessage& msg);
    void handlePathMessage(const McapMessage& msg);
    void handleImageMessage(const McapMessage& msg);
    void handleLaserScanMessage(const McapMessage& msg);
    void handleOdometryMessage(const McapMessage& msg);
    void handleOccupancyGridMessage(const McapMessage& msg);
    void handleMarkerMessage(const McapMessage& msg);
    void handleMarkerArrayMessage(const McapMessage& msg);
    void handleStringMessage(const McapMessage& msg);
    void handlePointStampedMessage(const McapMessage& msg);
    void handleIMUMessage(const McapMessage& msg);
    
    uint64_t calculateTimestampFromSlider(int value) const;
    int calculateSliderFromTimestamp(uint64_t timestamp_ns) const;
    QString formatTime(uint64_t nanoseconds) const;
    QString formatFileSize(uint64_t bytes) const;
    
    // 反序列化函数
    PointCloud2 deserializePointCloud2(const std::vector<uint8_t>& data) const;
    TFMessage deserializeTFMessage(const std::vector<uint8_t>& data) const;
    Path deserializePath(const std::vector<uint8_t>& data) const;
    Image deserializeImage(const std::vector<uint8_t>& data) const;
    LaserScan deserializeLaserScan(const std::vector<uint8_t>& data) const;
    Odometry deserializeOdometry(const std::vector<uint8_t>& data) const;
    OccupancyGrid deserializeOccupancyGrid(const std::vector<uint8_t>& data) const;
    Marker deserializeMarker(const std::vector<uint8_t>& data) const;
    MarkerArray deserializeMarkerArray(const std::vector<uint8_t>& data) const;
    String deserializeString(const std::vector<uint8_t>& data) const;
    PointStamped deserializePointStamped(const std::vector<uint8_t>& data) const;
    Imu deserializeIMU(const std::vector<uint8_t>& data) const;

    // UI控件
    QWidget* config_widget_ = nullptr;
    QPushButton* open_button_ = nullptr;
    QPushButton* play_button_ = nullptr;
    QPushButton* pause_button_ = nullptr;
    QPushButton* stop_button_ = nullptr;
    QPushButton* step_forward_button_ = nullptr;
    QPushButton* step_backward_button_ = nullptr;
    QSlider* timeline_slider_ = nullptr;
    QLabel* time_label_ = nullptr;
    QLabel* file_label_ = nullptr;
    QLabel* status_label_ = nullptr;
    QLabel* stats_label_ = nullptr;
    QComboBox* speed_combo_ = nullptr;
    QCheckBox* loop_checkbox_ = nullptr;
    QProgressBar* buffer_bar_ = nullptr;
    QTimer* update_timer_ = nullptr;
    QTimer* redraw_timer_ = nullptr;

    // 数据处理
    std::unique_ptr<FoxglovePipeline> pipeline_;
    PlaybackState current_state_ = PlaybackState::STOPPED;
    double playback_speed_ = 1.0;
    bool is_loop_enabled_ = false;
    bool is_seeking_ = false;
    bool was_playing_before_seek_ = false;
    uint64_t duration_ns_ = 0;
    uint64_t file_start_time_ = 0;
    uint64_t file_size_ = 0;
    std::string current_file_;
    
    // 图层管理器
    mapviz::LayerManager* layer_manager_ = nullptr;
    
    // 统计信息
    uint64_t total_messages_processed_ = 0;
    uint64_t total_bytes_processed_ = 0;
    double current_processing_rate_ = 0;
    double current_playback_rate_ = 0;
    
    // 重绘控制
    bool redraw_pending_ = false;
    std::chrono::steady_clock::time_point last_redraw_time_;
};
