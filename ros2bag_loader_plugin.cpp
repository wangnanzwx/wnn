#include "ros2bag_loader_plugin.h"
#include "layer_manager.h"
#include <QFileDialog>
#include <QMessageBox>
#include <QTime>
#include <iostream>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <QApplication>
#include <QFuture>
#include <QtConcurrent>
Ros2BagLoaderPlugin::Ros2BagLoaderPlugin()
    : current_state_(PlaybackState::STOPPED)
    , playback_speed_(1.0)
    , is_loop_enabled_(false)
    , is_seeking_(false)
    , was_playing_before_seek_(false)
    , duration_ns_(0)
    , file_start_time_(0)
    , file_size_(0)
    , total_messages_processed_(0)
    , total_bytes_processed_(0)
    , current_processing_rate_(0)
    , current_playback_rate_(0)
    , redraw_pending_(false)
{
}

Ros2BagLoaderPlugin::~Ros2BagLoaderPlugin()
{
    shutdown();
}

bool Ros2BagLoaderPlugin::Initialize()
{
    // 设置UI
    config_widget_ = new QWidget(); // ✅ 只 new 一次
    setupUi();
    setupConnections();
    
    // 启动状态更新定时器
    update_timer_ = new QTimer(this);
    connect(update_timer_, &QTimer::timeout, this, &Ros2BagLoaderPlugin::updateStatusDisplay);
    update_timer_->start(100);
    
    return true;
}

void Ros2BagLoaderPlugin::Shutdown()
{
    shutdown();
}

QWidget* Ros2BagLoaderPlugin::getConfigWidget(QWidget* parent)
{
    if (config_widget_) {
        config_widget_->setParent(parent);
    }
    return config_widget_;
}
void Ros2BagLoaderPlugin::setupUi()
{  if (config_widget_){

    QVBoxLayout* main_layout = new QVBoxLayout(config_widget_);
    main_layout->setSpacing(10);
    main_layout->setContentsMargins(10, 10, 10, 10);
    
    // 文件控制区域
    QGroupBox* file_group = new QGroupBox("File Control");
    QVBoxLayout* file_layout = new QVBoxLayout(file_group);
    
    QHBoxLayout* file_control_layout = new QHBoxLayout();
    open_button_ = new QPushButton("Open MCAP File");
    file_label_ = new QLabel("No file loaded");
    file_label_->setWordWrap(true);
    file_label_->setStyleSheet("QLabel { color: #888; font-style: italic; }");
    
    file_control_layout->addWidget(open_button_);
    file_control_layout->addWidget(file_label_, 1);
    file_layout->addLayout(file_control_layout);
    
    // 播放控制区域
    QGroupBox* playback_group = new QGroupBox("Playback Control");
    QVBoxLayout* playback_layout = new QVBoxLayout(playback_group);
    
    // 时间轴
    QHBoxLayout* timeline_layout = new QHBoxLayout();
    timeline_slider_ = new QSlider(Qt::Horizontal);
    timeline_slider_->setEnabled(false);
    timeline_slider_->setMinimum(0);
    timeline_slider_->setMaximum(1000);
    time_label_ = new QLabel("00:00:00.000 / 00:00:00.000");
    time_label_->setMinimumWidth(200);
    
    timeline_layout->addWidget(timeline_slider_, 1);
    timeline_layout->addWidget(time_label_);
    
    // 控制按钮
    QHBoxLayout* control_layout = new QHBoxLayout();
    play_button_ = new QPushButton("Play");
    pause_button_ = new QPushButton("Pause");
    stop_button_ = new QPushButton("Stop");
    step_backward_button_ = new QPushButton("Step Back");
    step_forward_button_ = new QPushButton("Step Forward");
    
    control_layout->addWidget(step_backward_button_);
    control_layout->addWidget(play_button_);
    control_layout->addWidget(pause_button_);
    control_layout->addWidget(stop_button_);
    control_layout->addWidget(step_forward_button_);
    control_layout->addStretch();
    
    // 速度和循环控制
    QHBoxLayout* speed_layout = new QHBoxLayout();
    speed_layout->addWidget(new QLabel("Speed:"));
    speed_combo_ = new QComboBox();
    speed_combo_->addItems({"0.25x", "0.5x", "0.75x", "1.0x", "1.5x", "2.0x", "4.0x", "8.0x"});
    speed_combo_->setCurrentIndex(3);
    speed_combo_->setEnabled(false);
    
    loop_checkbox_ = new QCheckBox("Loop Playback");
    loop_checkbox_->setEnabled(false);
    
    speed_layout->addWidget(speed_combo_);
    speed_layout->addWidget(loop_checkbox_);
    speed_layout->addStretch();
    
    playback_layout->addLayout(timeline_layout);
    playback_layout->addLayout(control_layout);
    playback_layout->addLayout(speed_layout);
    
    // 缓冲区显示
    QHBoxLayout* buffer_layout = new QHBoxLayout();
    buffer_layout->addWidget(new QLabel("Buffer:"));
    buffer_bar_ = new QProgressBar();
    buffer_bar_->setRange(0, 100);
    buffer_bar_->setTextVisible(true);
    buffer_bar_->setFormat("%p%");
    buffer_layout->addWidget(buffer_bar_, 1);
    playback_layout->addLayout(buffer_layout);
    
    // 状态信息
    QGroupBox* status_group = new QGroupBox("Status");
    QVBoxLayout* status_layout = new QVBoxLayout(status_group);
    
    status_label_ = new QLabel("Ready to open MCAP file");
    status_label_->setWordWrap(true);
    status_label_->setAlignment(Qt::AlignCenter);
    status_label_->setStyleSheet("QLabel { background-color: #2a2a2a; padding: 5px; border-radius: 3px; }");
    
    stats_label_ = new QLabel();
    stats_label_->setWordWrap(true);
    stats_label_->setTextFormat(Qt::RichText);
    
    status_layout->addWidget(status_label_);
    status_layout->addWidget(stats_label_);
    
    // 添加到主布局
    main_layout->addWidget(file_group);
    main_layout->addWidget(playback_group);
    main_layout->addWidget(status_group);
    main_layout->addStretch();
    }
}

void Ros2BagLoaderPlugin::setupConnections()
{
    connect(open_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onOpenFile);
    connect(play_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onPlay);
    connect(pause_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onPause);
    connect(stop_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onStop);
    connect(step_forward_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onFrameStepForward);
    connect(step_backward_button_, &QPushButton::clicked, this, &Ros2BagLoaderPlugin::onFrameStepBackward);
    
    connect(speed_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &Ros2BagLoaderPlugin::onSpeedChanged);
    connect(loop_checkbox_, &QCheckBox::toggled,
            this, &Ros2BagLoaderPlugin::onLoopToggled);
    
    connect(timeline_slider_, &QSlider::sliderPressed, this, &Ros2BagLoaderPlugin::onSeekPressed);
    connect(timeline_slider_, &QSlider::sliderMoved, this, &Ros2BagLoaderPlugin::onSeek);
    connect(timeline_slider_, &QSlider::sliderReleased, this, &Ros2BagLoaderPlugin::onSeekReleased);
    connect(this, &Ros2BagLoaderPlugin::messageReceived,
            this, &Ros2BagLoaderPlugin::handleNewMessage, Qt::QueuedConnection);
    // 添加状态改变时更新显示的连接
    // 这个连接应该在创建pipeline_后建立
}

void Ros2BagLoaderPlugin::onOpenFile()
{
    QString filePath = QFileDialog::getOpenFileName(
        config_widget_, 
        "Open MCAP File", 
        "", 
        "MCAP Files (*.mcap);;All Files (*)"
    );
    
    if (!filePath.isEmpty()) {
        loadFile(filePath.toStdString());
    }
}

void Ros2BagLoaderPlugin::onPlay()
{
    if (pipeline_ && current_state_ == PlaybackState::PAUSED) {
        pipeline_->resume();
        play_button_->setEnabled(false);
        pause_button_->setEnabled(true);
    }
}

void Ros2BagLoaderPlugin::onPause()
{
    if (pipeline_ && current_state_ == PlaybackState::PLAYING) {
        pipeline_->pause();
        play_button_->setEnabled(true);
        pause_button_->setEnabled(false);
    }
}

void Ros2BagLoaderPlugin::onStop()
{
    shutdown();
    updatePlaybackControls(false);
    timeline_slider_->setValue(0);
    time_label_->setText("00:00:00.000 / 00:00:00.000");
    status_label_->setText("Stopped");
    buffer_bar_->setValue(0);
}

void Ros2BagLoaderPlugin::onSpeedChanged(int index)
{
    if (!pipeline_) return;
    
    QVector<double> speeds = {0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 4.0, 8.0};
    double new_speed = speeds.at(index);
    
    pipeline_->setPlaybackSpeed(new_speed);
    playback_speed_ = new_speed;
    
    updateStatusDisplay();
}

void Ros2BagLoaderPlugin::onLoopToggled(bool checked)
{
    if (pipeline_) {
        pipeline_->setLoopEnabled(checked);
    }
    is_loop_enabled_ = checked;
}

void Ros2BagLoaderPlugin::onSeekPressed()
{
    if (pipeline_) {
        was_playing_before_seek_ = (current_state_ == PlaybackState::PLAYING);
        if (was_playing_before_seek_) {
            pipeline_->pause();
        }
        is_seeking_ = true;
    }
}

void Ros2BagLoaderPlugin::onSeek(int value)
{
    if (!pipeline_ || !is_seeking_) return;
    
    uint64_t target_time = calculateTimestampFromSlider(value);
    time_label_->setText(QString("%1 / %2")
        .arg(formatTime(target_time))
        .arg(formatTime(duration_ns_)));
}

void Ros2BagLoaderPlugin::onSeekReleased()
{
    if (!pipeline_ || !is_seeking_) return;
    
    uint64_t target_time = calculateTimestampFromSlider(timeline_slider_->value());
    pipeline_->seek(target_time, SeekMode::SMOOTH);
    
    if (was_playing_before_seek_) {
        pipeline_->resume();
    }
    
    is_seeking_ = false;
    was_playing_before_seek_ = false;
}

void Ros2BagLoaderPlugin::onFrameStepForward()
{
    if (pipeline_) {
        pipeline_->stepForward();
    }
}

void Ros2BagLoaderPlugin::onFrameStepBackward()
{
    if (pipeline_) {
        pipeline_->stepBackward();
    }
}

void Ros2BagLoaderPlugin::updateStatusDisplay()
{
    if (!pipeline_) return;

    // 更新管道状态
    PlaybackState new_state = pipeline_->getState();
    if (new_state != current_state_) {
        current_state_ = new_state;
        updatePlaybackControls(true);
        Q_EMIT playbackStateChanged(new_state);
    }

    // 减少更新频率，避免界面卡顿
    static auto last_update = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update).count() < 50) {
        return; // 至少50ms更新一次
    }
    last_update = now;

    // 更新时间显示
    uint64_t current_time = pipeline_->getCurrentTime();
    int slider_value = calculateSliderFromTimestamp(current_time);

    if (!is_seeking_) {
        timeline_slider_->setValue(slider_value);
        time_label_->setText(QString("%1 / %2")
                                 .arg(formatTime(current_time))
                                 .arg(formatTime(duration_ns_)));
    }

    // 更新统计信息
    auto stats = pipeline_->getStatistics();
    total_messages_processed_ = stats.messages_processed;
    total_bytes_processed_ = stats.bytes_processed;
    current_processing_rate_ = stats.processing_rate;
    current_playback_rate_ = stats.playback_rate;

    // 更新缓冲区显示
    buffer_bar_->setValue(static_cast<int>(stats.buffer_level * 100));

    // 更新状态文本
    QString state_text;
    QColor state_color;

    switch (current_state_) {
    case PlaybackState::PLAYING:
        state_text = "Playing";
        state_color = QColor(76, 175, 80);
        break;
    case PlaybackState::PAUSED:
        state_text = "Paused";
        state_color = QColor(255, 193, 7);
        break;
    case PlaybackState::SEEKING:
        state_text = "Seeking...";
        state_color = QColor(3, 169, 244);
        break;
    case PlaybackState::BUFFERING:
        state_text = "Buffering...";
        state_color = QColor(156, 39, 176);
        break;
    case PlaybackState::ERROR:
        state_text = "Error";
        state_color = QColor(244, 67, 54);
        break;
    default:
        state_text = "Stopped";
        state_color = QColor(158, 158, 158);
    }

    QString status_html = QString(
                              "<table width='100%'>"
                              "<tr><td><b>State:</b></td><td style='color: %1;'><b>%2</b></td></tr>"
                              "<tr><td><b>Speed:</b></td><td>%3x</td></tr>"
                              "<tr><td><b>Messages:</b></td><td>%4</td></tr>"
                              "<tr><td><b>Data:</b></td><td>%5</td></tr>"
                              "<tr><td><b>Process Rate:</b></td><td>%6 msgs/s</td></tr>"
                              "<tr><td><b>Playback Rate:</b></td><td>%7 msgs/s</td></tr>"
                              "<tr><td><b>Cache:</b></td><td>%8 messages</td></tr>"
                              "</table>")
                              .arg(state_color.name())
                              .arg(state_text)
                              .arg(playback_speed_, 0, 'f', 2)
                              .arg(total_messages_processed_)
                              .arg(formatFileSize(total_bytes_processed_))
                              .arg(current_processing_rate_, 0, 'f', 1)
                              .arg(current_playback_rate_, 0, 'f', 1)
                              .arg(stats.cache_size);

    stats_label_->setText(status_html);

    // 特别处理PAUSED状态，确保UI控件状态正确
    if (current_state_ == PlaybackState::PAUSED) {
        play_button_->setEnabled(true);
        pause_button_->setEnabled(false);
    }
}
void Ros2BagLoaderPlugin::updatePlaybackControls(bool enable)
{
    play_button_->setEnabled(enable && current_state_ == PlaybackState::PAUSED);
    pause_button_->setEnabled(enable && current_state_ == PlaybackState::PLAYING);
    stop_button_->setEnabled(enable);
    step_forward_button_->setEnabled(enable);
    step_backward_button_->setEnabled(enable);
    speed_combo_->setEnabled(enable);
    loop_checkbox_->setEnabled(enable);
    timeline_slider_->setEnabled(enable);
    
    // 确保强制更新UI
    play_button_->repaint();
    pause_button_->repaint();
    stop_button_->repaint();
}

void Ros2BagLoaderPlugin::loadFile(const std::string& filename)
{
    shutdown();

    // 显示加载状态
    status_label_->setText("Loading file...");
    QApplication::processEvents(); // 让UI更新

    try {
        std::cout << "Loading file: " << filename << std::endl;

        // 使用Qt的并发框架异步加载
        QFuture<void> future = QtConcurrent::run([this, filename]() {
            pipeline_ = std::make_unique<FoxglovePipeline>();

            // 设置数据回调 - 注意：需要在UI线程中更新UI
            pipeline_->setDataCallback([this](const McapMessage& msg) {
                // 使用信号槽机制跨线程传递消息
                Q_EMIT messageReceived(msg);
            });

            if (pipeline_->start(filename)) {
                // 这些UI更新需要在主线程执行
                pipeline_->clearTopicFilter();  // ✅ 允许所有 topic 进来
                QMetaObject::invokeMethod(this, [this, filename]() {
                    QFileInfo fileInfo(QString::fromStdString(filename));
                    file_label_->setText(fileInfo.fileName());
                    file_size_ = fileInfo.size();

                    duration_ns_ = pipeline_->getDuration();
                    file_start_time_ = pipeline_->getCurrentTime();

                    timeline_slider_->setEnabled(true);
                    speed_combo_->setEnabled(true);
                    loop_checkbox_->setEnabled(true);

                    current_state_ = pipeline_->getState();
                    updatePlaybackControls(true);

                    play_button_->setEnabled(true);
                    pause_button_->setEnabled(false);

                    status_label_->setText("File loaded successfully");
                }, Qt::QueuedConnection);
                // ✅ 新增：立即清空 topic 过滤器
                pipeline_->clearTopicFilter();

                // ✅ 新增：从文件起始时间开始播放，避免 seek(0) 无效
               pipeline_->seek(file_start_time_, SeekMode::SMOOTH);
                std::cout << "File loaded successfully: " << filename << std::endl;
            } else {
                QMetaObject::invokeMethod(this, [this]() {
                    status_label_->setText("Failed to load file");
                    shutdown();
                }, Qt::QueuedConnection);
            }
        });

    } catch (const std::exception& e) {
        std::cerr << "Exception while loading file: " << e.what() << std::endl;
        shutdown();
    }
}

void Ros2BagLoaderPlugin::unloadFile()
{
    shutdown();
}

bool Ros2BagLoaderPlugin::isFileLoaded() const
{
    return pipeline_ != nullptr;
}

void Ros2BagLoaderPlugin::shutdown()
{
    if (pipeline_) {
        pipeline_->stop();
        pipeline_.reset();
    }
    
    updatePlaybackControls(false);
    timeline_slider_->setValue(0);
    time_label_->setText("00:00:00.000 / 00:00:00.000");
    status_label_->setText("Ready to open MCAP file");
    buffer_bar_->setValue(0);
    
    current_state_ = PlaybackState::STOPPED;
    Q_EMIT playbackStateChanged(PlaybackState::STOPPED);
}

void Ros2BagLoaderPlugin::requestRedraw()
{
    // 限制重绘频率 (最大60fps)
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_redraw_time_).count() > 16) {
        redraw_pending_ = true;
        last_redraw_time_ = now;
    }
}
void Ros2BagLoaderPlugin::handleNewMessage(const McapMessage& msg)
{
    qDebug() << "Received message on topic:" << QString::fromStdString(msg.topic);
    // 批量处理消息，减少UI更新频率
    static std::vector<McapMessage> messageBatch;
    static auto lastBatchTime = std::chrono::steady_clock::now();

    messageBatch.push_back(msg);

    // auto now = std::chrono::steady_clock::now();
    // if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBatchTime).count() > 100 ||
    //     messageBatch.size() >= 50) {

    //     // 处理批量消息
    //     for (const auto& batchMsg : messageBatch) {
    //         Q_EMIT playbackTimeChanged(batchMsg.timestamp_ns);
    //         dispatchMessageByType(batchMsg);
    //     }

    //     messageBatch.clear();
    //     lastBatchTime = now;

    //     // 请求重绘
    //     requestRedraw();
    // }
}

// void Ros2BagLoaderPlugin::dispatchMessageByType(const McapMessage& msg)
// {
//     // 根据话题类型分发消息
//     if (msg.topic.find("pointcloud") != std::string::npos ||
//         msg.topic.find("points") != std::string::npos) {
//         handlePointCloudMessage(msg);
//     }
//     else if (msg.topic.find("tf") != std::string::npos ||
//              msg.topic.find("transform") != std::string::npos) {
//         handleTFMessage(msg);
//     }
//     // ... 其他消息类型处理
// }
void Ros2BagLoaderPlugin::dispatchMessageByType(const McapMessage& msg)
{


    // 根据话题类型分发消息
    if (msg.topic.find("pointcloud") != std::string::npos ||
        msg.topic.find("points") != std::string::npos) {
        handlePointCloudMessage(msg);
    }
    else if (msg.topic.find("tf") != std::string::npos ||
             msg.topic.find("transform") != std::string::npos) {
        handleTFMessage(msg);
    }
    else if (msg.topic.find("path") != std::string::npos ||
             msg.topic.find("trajectory") != std::string::npos) {
        handlePathMessage(msg);
    }
    else if (msg.topic.find("image") != std::string::npos ||
             msg.topic.find("camera") != std::string::npos) {
        handleImageMessage(msg);
    }
    else if (msg.topic.find("scan") != std::string::npos ||
             msg.topic.find("laser") != std::string::npos) {
        handleLaserScanMessage(msg);
    }
    else if (msg.topic.find("odom") != std::string::npos) {
        handleOdometryMessage(msg);
    }
    else if (msg.topic.find("map") != std::string::npos ||
             msg.topic.find("occupancy") != std::string::npos) {
        handleOccupancyGridMessage(msg);
    }
    else if (msg.topic.find("marker") != std::string::npos) {
        if (msg.topic.find("array") != std::string::npos) {
            handleMarkerArrayMessage(msg);
        } else {
            handleMarkerMessage(msg);
        }
    }
    else if (msg.topic.find("string") != std::string::npos) {
        handleStringMessage(msg);
    }
    else if (msg.topic.find("pointstamped") != std::string::npos) {
        handlePointStampedMessage(msg);
    }
    else if (msg.topic.find("imu") != std::string::npos) {
        handleIMUMessage(msg);
    }
}

// 具体的消息处理函数
void Ros2BagLoaderPlugin::handlePointCloudMessage(const McapMessage& msg)
{
    try {
        auto cloud_ptr = deserializePointCloud2(msg.data);
        // 使用图层接口而不是插件回调
        if (layer_manager_) {
            layer_manager_->onPointCloudDataReceived(msg.topic, cloud_ptr);
        }
    } catch (const std::exception& e) {
        std::cerr << "PointCloud processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleTFMessage(const McapMessage& msg)
{
    try {
        auto tf_ptr = deserializeTFMessage(msg.data);
        // 使用图层接口而不是插件回调
        if (layer_manager_) {
            layer_manager_->onTFDataReceived(msg.topic, tf_ptr);
        }
    } catch (const std::exception& e) {
        std::cerr << "TF processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handlePathMessage(const McapMessage& msg)
{
    try {
        auto path_ptr = deserializePath(msg.data);
        // 使用图层接口而不是插件回调
        if (layer_manager_) {
            layer_manager_->onPathDataReceived(msg.topic, path_ptr);
        }
    } catch (const std::exception& e) {
        std::cerr << "Path processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleOccupancyGridMessage(const McapMessage& msg)
{
    std::cerr << "OccupancyGrid processing ";
    try {
        auto grid_ptr = deserializeOccupancyGrid(msg.data);
        // 使用图层接口而不是插件回调
        if (layer_manager_) {
            layer_manager_->onOccupancyGridDataReceived(msg.topic, grid_ptr);
        }
    } catch (const std::exception& e) {
        std::cerr << "OccupancyGrid processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleImageMessage(const McapMessage& msg)
{
    try {
        auto image_ptr = deserializeImage(msg.data);
        // 图像消息暂未实现图层处理
        std::cout << "Image message received on topic: " << msg.topic << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Image processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleLaserScanMessage(const McapMessage& msg)
{
    try {
        auto scan_ptr = deserializeLaserScan(msg.data);
        // 激光扫描消息暂未实现图层处理
        std::cout << "LaserScan message received on topic: " << msg.topic << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "LaserScan processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleOdometryMessage(const McapMessage& msg)
{
    try {
        auto odom_ptr = deserializeOdometry(msg.data);
        // 里程计消息暂未实现图层处理
        std::cout << "Odometry message received on topic: " << msg.topic << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Odometry processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleMarkerMessage(const McapMessage& msg)
{
    try {
        auto marker_ptr = deserializeMarker(msg.data);
        // 标记消息暂未实现图层处理
        std::cout << "Marker message received on topic: " << msg.topic << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Marker processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleMarkerArrayMessage(const McapMessage& msg)
{
    try {
        auto marker_array_ptr = deserializeMarkerArray(msg.data);
        // 标记数组消息暂未实现图层处理
        std::cout << "MarkerArray message received on topic: " << msg.topic << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "MarkerArray processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleStringMessage(const McapMessage& msg)
{
    try {
        auto str_ptr = deserializeString(msg.data);
        std::cout << "String message: " << str_ptr.data << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "String processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handlePointStampedMessage(const McapMessage& msg)
{
    try {
        auto point_ptr = deserializePointStamped(msg.data);
        // PointStamped消息暂未实现图层处理
        std::cout << "PointStamped message received on topic: " << msg.topic 
                  << " x: " << point_ptr.point.x 
                  << " y: " << point_ptr.point.y 
                  << " z: " << point_ptr.point.z << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "PointStamped processing error: " << e.what() << std::endl;
    }
}

void Ros2BagLoaderPlugin::handleIMUMessage(const McapMessage& msg)
{
    try {
        auto imu_ptr = deserializeIMU(msg.data);
        std::cout << "IMU data received - Orientation: (" 
                  << imu_ptr.orientation.x << ", " << imu_ptr.orientation.y << ", "
                  << imu_ptr.orientation.z << ", " << imu_ptr.orientation.w << ")" << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "IMU processing error: " << e.what() << std::endl;
    }
}

uint64_t Ros2BagLoaderPlugin::calculateTimestampFromSlider(int value) const
{
    if (duration_ns_ == 0) return 0;
    
    double percentage = value / 1000.0;
    return file_start_time_ + static_cast<uint64_t>(percentage * duration_ns_);
}

int Ros2BagLoaderPlugin::calculateSliderFromTimestamp(uint64_t timestamp_ns) const
{
    if (duration_ns_ == 0) return 0;
    
    double percentage = static_cast<double>(timestamp_ns - file_start_time_) / duration_ns_;
    return static_cast<int>(percentage * 1000);
}

QString Ros2BagLoaderPlugin::formatTime(uint64_t nanoseconds) const
{
    uint64_t total_seconds = nanoseconds / 1000000000ULL;
    uint64_t hours = total_seconds / 3600;
    uint64_t minutes = (total_seconds % 3600) / 60;
    uint64_t seconds = total_seconds % 60;
    uint64_t milliseconds = (nanoseconds % 1000000000ULL) / 1000000ULL;
    
    return QString("%1:%2:%3.%4")
        .arg(hours, 2, 10, QLatin1Char('0'))
        .arg(minutes, 2, 10, QLatin1Char('0'))
        .arg(seconds, 2, 10, QLatin1Char('0'))
        .arg(milliseconds, 3, 10, QLatin1Char('0'));
}

QString Ros2BagLoaderPlugin::formatFileSize(uint64_t bytes) const
{
    const QStringList units = {"B", "KB", "MB", "GB", "TB"};
    int unit_index = 0;
    double size = static_cast<double>(bytes);
    
    while (size >= 1024.0 && unit_index < units.size() - 1) {
        size /= 1024.0;
        unit_index++;
    }
    
    return QString("%1 %2").arg(size, 0, 'f', 2).arg(units[unit_index]);
}

// 反序列化辅助函数
namespace {

template<typename T>
T readPrimitive(const std::vector<uint8_t>& data, size_t& offset) {
    if (offset + sizeof(T) > data.size()) {
        throw std::out_of_range("Read beyond buffer");
    }
    T value;
    memcpy(&value, data.data() + offset, sizeof(T));
    offset += sizeof(T);
    return value;
}

std::string readString(const std::vector<uint8_t>& data, size_t& offset) {
    uint32_t length = readPrimitive<uint32_t>(data, offset);
    if (offset + length > data.size()) {
        throw std::out_of_range("Read beyond buffer");
    }
    std::string str(reinterpret_cast<const char*>(data.data() + offset), length);
    offset += length;
    return str;
}

template<typename T>
std::vector<T> readArray(const std::vector<uint8_t>& data, size_t& offset, size_t count) {
    if (offset + count * sizeof(T) > data.size()) {
        throw std::out_of_range("Read beyond buffer");
    }
    std::vector<T> array(count);
    memcpy(array.data(), data.data() + offset, count * sizeof(T));
    offset += count * sizeof(T);
    return array;
}

template<typename T, size_t N>
std::array<T, N> readFixedArray(const std::vector<uint8_t>& data, size_t& offset) {
    if (offset + N * sizeof(T) > data.size()) {
        throw std::out_of_range("Read beyond buffer");
    }
    std::array<T, N> array;
    memcpy(array.data(), data.data() + offset, N * sizeof(T));
    offset += N * sizeof(T);
    return array;
}

Header readHeader(const std::vector<uint8_t>& data, size_t& offset) {
    Header header;
    header.stamp.sec = readPrimitive<uint32_t>(data, offset);
    header.stamp.nanosec = readPrimitive<uint32_t>(data, offset);
    header.frame_id = readString(data, offset);
    return header;
}

} // namespace

// 反序列化函数实现
String Ros2BagLoaderPlugin::deserializeString(const std::vector<uint8_t>& data) const {
    String msg;
    size_t offset = 0;
    msg.data = readString(data, offset);
    return msg;
}

PointStamped Ros2BagLoaderPlugin::deserializePointStamped(const std::vector<uint8_t>& data) const {
    PointStamped msg;
    size_t offset = 0;
    msg.header = readHeader(data, offset);
    msg.point.x = readPrimitive<double>(data, offset);
    msg.point.y = readPrimitive<double>(data, offset);
    msg.point.z = readPrimitive<double>(data, offset);
    return msg;
}

TFMessage Ros2BagLoaderPlugin::deserializeTFMessage(const std::vector<uint8_t>& data) const {
    TFMessage msg;
    size_t offset = 0;
    
    uint32_t num_transforms = readPrimitive<uint32_t>(data, offset);
    msg.transforms.resize(num_transforms);
    
    for (auto& transform : msg.transforms) {
        transform.header = readHeader(data, offset);
        transform.child_frame_id = readString(data, offset);
        
        transform.transform.translation.x = readPrimitive<double>(data, offset);
        transform.transform.translation.y = readPrimitive<double>(data, offset);
        transform.transform.translation.z = readPrimitive<double>(data, offset);
        
        transform.transform.rotation.x = readPrimitive<double>(data, offset);
        transform.transform.rotation.y = readPrimitive<double>(data, offset);
        transform.transform.rotation.z = readPrimitive<double>(data, offset);
        transform.transform.rotation.w = readPrimitive<double>(data, offset);
    }
    
    return msg;
}

OccupancyGrid Ros2BagLoaderPlugin::deserializeOccupancyGrid(const std::vector<uint8_t>& data) const {
    OccupancyGrid msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    
    // MapMetaData
    msg.info.map_load_time.sec = readPrimitive<uint32_t>(data, offset);
    msg.info.map_load_time.nanosec = readPrimitive<uint32_t>(data, offset);
    msg.info.resolution = readPrimitive<float>(data, offset);
    msg.info.width = readPrimitive<uint32_t>(data, offset);
    msg.info.height = readPrimitive<uint32_t>(data, offset);
    
    msg.info.origin.position.x = readPrimitive<double>(data, offset);
    msg.info.origin.position.y = readPrimitive<double>(data, offset);
    msg.info.origin.position.z = readPrimitive<double>(data, offset);
    msg.info.origin.orientation.x = readPrimitive<double>(data, offset);
    msg.info.origin.orientation.y = readPrimitive<double>(data, offset);
    msg.info.origin.orientation.z = readPrimitive<double>(data, offset);
    msg.info.origin.orientation.w = readPrimitive<double>(data, offset);
    
    // Occupancy data
    uint32_t data_size = readPrimitive<uint32_t>(data, offset);
    msg.data = readArray<int8_t>(data, offset, data_size);
    
    return msg;
}

Marker Ros2BagLoaderPlugin::deserializeMarker(const std::vector<uint8_t>& data) const {
    Marker msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    msg.ns = readString(data, offset);
    msg.id = readPrimitive<int32_t>(data, offset);
    msg.type = readPrimitive<int32_t>(data, offset);
    msg.action = readPrimitive<int32_t>(data, offset);
    
    // Pose
    msg.pose.position.x = readPrimitive<double>(data, offset);
    msg.pose.position.y = readPrimitive<double>(data, offset);
    msg.pose.position.z = readPrimitive<double>(data, offset);
    msg.pose.orientation.x = readPrimitive<double>(data, offset);
    msg.pose.orientation.y = readPrimitive<double>(data, offset);
    msg.pose.orientation.z = readPrimitive<double>(data, offset);
    msg.pose.orientation.w = readPrimitive<double>(data, offset);
    
    // Scale
    msg.scale.x = readPrimitive<double>(data, offset);
    msg.scale.y = readPrimitive<double>(data, offset);
    msg.scale.z = readPrimitive<double>(data, offset);
    
    // Color
    msg.color.r = readPrimitive<float>(data, offset);
    msg.color.g = readPrimitive<float>(data, offset);
    msg.color.b = readPrimitive<float>(data, offset);
    msg.color.a = readPrimitive<float>(data, offset);
    
    msg.lifetime.sec = readPrimitive<uint32_t>(data, offset);
    msg.lifetime.nanosec = readPrimitive<uint32_t>(data, offset);
    msg.frame_locked = readPrimitive<uint8_t>(data, offset) != 0;
    
    // Points array
    uint32_t points_size = readPrimitive<uint32_t>(data, offset);
    msg.points.resize(points_size);
    for (auto& point : msg.points) {
        point.x = readPrimitive<double>(data, offset);
        point.y = readPrimitive<double>(data, offset);
        point.z = readPrimitive<double>(data, offset);
    }
    
    // Colors array
    uint32_t colors_size = readPrimitive<uint32_t>(data, offset);
    msg.colors.resize(colors_size);
    for (auto& color : msg.colors) {
        color.r = readPrimitive<float>(data, offset);
        color.g = readPrimitive<float>(data, offset);
        color.b = readPrimitive<float>(data, offset);
        color.a = readPrimitive<float>(data, offset);
    }
    
    msg.text = readString(data, offset);
    msg.mesh_resource = readString(data, offset);
    msg.mesh_use_embedded_materials = readPrimitive<uint8_t>(data, offset) != 0;
    
    return msg;
}

MarkerArray Ros2BagLoaderPlugin::deserializeMarkerArray(const std::vector<uint8_t>& data) const {
    MarkerArray msg;
    size_t offset = 0;
    
    uint32_t markers_size = readPrimitive<uint32_t>(data, offset);
    msg.markers.resize(markers_size);
    
    for (auto& marker : msg.markers) {
        marker = deserializeMarker(data); // 修复：移除offset参数
    }
    
    return msg;
}

Path Ros2BagLoaderPlugin::deserializePath(const std::vector<uint8_t>& data) const {
    Path msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    
    uint32_t poses_size = readPrimitive<uint32_t>(data, offset);
    msg.poses.resize(poses_size);
    
    for (auto& pose_stamped : msg.poses) {
        pose_stamped.header = readHeader(data, offset);
        
        pose_stamped.pose.position.x = readPrimitive<double>(data, offset);
        pose_stamped.pose.position.y = readPrimitive<double>(data, offset);
        pose_stamped.pose.position.z = readPrimitive<double>(data, offset);
        
        pose_stamped.pose.orientation.x = readPrimitive<double>(data, offset);
        pose_stamped.pose.orientation.y = readPrimitive<double>(data, offset);
        pose_stamped.pose.orientation.z = readPrimitive<double>(data, offset);
        pose_stamped.pose.orientation.w = readPrimitive<double>(data, offset);
    }
    
    return msg;
}

Image Ros2BagLoaderPlugin::deserializeImage(const std::vector<uint8_t>& data) const {
    Image msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    msg.height = readPrimitive<uint32_t>(data, offset);
    msg.width = readPrimitive<uint32_t>(data, offset);
    msg.encoding = readString(data, offset);
    msg.is_bigendian = readPrimitive<uint8_t>(data, offset);
    msg.step = readPrimitive<uint32_t>(data, offset);
    
    uint32_t data_size = readPrimitive<uint32_t>(data, offset);
    msg.data = readArray<uint8_t>(data, offset, data_size);
    
    return msg;
}

PointCloud2 Ros2BagLoaderPlugin::deserializePointCloud2(const std::vector<uint8_t>& data) const {
    PointCloud2 msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    msg.height = readPrimitive<uint32_t>(data, offset);
    msg.width = readPrimitive<uint32_t>(data, offset);
    
    uint32_t fields_size = readPrimitive<uint32_t>(data, offset);
    msg.fields.resize(fields_size);
    for (auto& field : msg.fields) {
        field.name = readString(data, offset);
        field.offset = readPrimitive<uint32_t>(data, offset);
        field.datatype = readPrimitive<uint8_t>(data, offset);
        field.count = readPrimitive<uint32_t>(data, offset);
    }
    
    msg.is_bigendian = readPrimitive<uint8_t>(data, offset) != 0;
    msg.point_step = readPrimitive<uint32_t>(data, offset);
    msg.row_step = readPrimitive<uint32_t>(data, offset);
    
    uint32_t data_size = readPrimitive<uint32_t>(data, offset);
    msg.data = readArray<uint8_t>(data, offset, data_size);
    
    msg.is_dense = readPrimitive<uint8_t>(data, offset) != 0;
    
    return msg;
}

LaserScan Ros2BagLoaderPlugin::deserializeLaserScan(const std::vector<uint8_t>& data) const {
    LaserScan msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    msg.angle_min = readPrimitive<float>(data, offset);
    msg.angle_max = readPrimitive<float>(data, offset);
    msg.angle_increment = readPrimitive<float>(data, offset);
    msg.time_increment = readPrimitive<float>(data, offset);
    msg.scan_time = readPrimitive<float>(data, offset);
    msg.range_min = readPrimitive<float>(data, offset);
    msg.range_max = readPrimitive<float>(data, offset);
    
    uint32_t ranges_size = readPrimitive<uint32_t>(data, offset);
    msg.ranges = readArray<float>(data, offset, ranges_size);
    
    uint32_t intensities_size = readPrimitive<uint32_t>(data, offset);
    if (intensities_size > 0) {
        msg.intensities = readArray<float>(data, offset, intensities_size);
    }
    
    return msg;
}

Odometry Ros2BagLoaderPlugin::deserializeOdometry(const std::vector<uint8_t>& data) const {
    Odometry msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    msg.child_frame_id = readString(data, offset);
    
    // Pose with covariance
    msg.pose.pose.position.x = readPrimitive<double>(data, offset);
    msg.pose.pose.position.y = readPrimitive<double>(data, offset);
    msg.pose.pose.position.z = readPrimitive<double>(data, offset);
    msg.pose.pose.orientation.x = readPrimitive<double>(data, offset);
    msg.pose.pose.orientation.y = readPrimitive<double>(data, offset);
    msg.pose.pose.orientation.z = readPrimitive<double>(data, offset);
    msg.pose.pose.orientation.w = readPrimitive<double>(data, offset);
    msg.pose.covariance = readFixedArray<double, 36>(data, offset);
    
    // Twist with covariance
    msg.twist.twist.linear.x = readPrimitive<double>(data, offset);
    msg.twist.twist.linear.y = readPrimitive<double>(data, offset);
    msg.twist.twist.linear.z = readPrimitive<double>(data, offset);
    msg.twist.twist.angular.x = readPrimitive<double>(data, offset);
    msg.twist.twist.angular.y = readPrimitive<double>(data, offset);
    msg.twist.twist.angular.z = readPrimitive<double>(data, offset);
    msg.twist.covariance = readFixedArray<double, 36>(data, offset);
    
    return msg;
}

Imu Ros2BagLoaderPlugin::deserializeIMU(const std::vector<uint8_t>& data) const {
    Imu msg;
    size_t offset = 0;
    
    msg.header = readHeader(data, offset);
    
    // Orientation
    msg.orientation.x = readPrimitive<double>(data, offset);
    msg.orientation.y = readPrimitive<double>(data, offset);
    msg.orientation.z = readPrimitive<double>(data, offset);
    msg.orientation.w = readPrimitive<double>(data, offset);
    msg.orientation_covariance = readFixedArray<double, 9>(data, offset);
    
    // Angular velocity
    msg.angular_velocity.x = readPrimitive<double>(data, offset);
    msg.angular_velocity.y = readPrimitive<double>(data, offset);
    msg.angular_velocity.z = readPrimitive<double>(data, offset);
    msg.angular_velocity_covariance = readFixedArray<double, 9>(data, offset);
    
    // Linear acceleration
    msg.linear_acceleration.x = readPrimitive<double>(data, offset);
    msg.linear_acceleration.y = readPrimitive<double>(data, offset);
    msg.linear_acceleration.z = readPrimitive<double>(data, offset);
    msg.linear_acceleration_covariance = readFixedArray<double, 9>(data, offset);
    
    return msg;
}


