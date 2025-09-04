#-------------------------------------------------
#
# Project created by Lingma for Mapviz Project
#
#-------------------------------------------------

QT       += core gui widgets opengl
QT += concurrent
greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

# 检查Qt版本是否支持OpenGL
greaterThan(QT_MAJOR_VERSION, 5): QT += openglwidgets

TARGET = mapviz_viewer
TEMPLATE = app

# The following define makes your compiler emit warnings if you use
# any feature of Qt which has been marked as deprecated (the exact warnings
# depend on your compiler). Please consult the documentation of the
# deprecated API in order to know how to port your code away from it.
DEFINES += QT_DEPRECATED_WARNINGS

# You can also make your code fail to compile if you use deprecated APIs.
# In order to do so, uncomment the following line.
# You can also select to disable deprecated APIs only up to a certain version of Qt.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

CONFIG += c++17

SOURCES += \
    main.cpp \
    main_window.cpp \
    map_canvas.cpp \
    ros2bag_loader_plugin.cpp \
    foxglove_pipeline.cpp \
    mcap_parser.cpp \
    pointcloud_layer.cpp \
    occupancy_grid_layer.cpp \
    path_layer.cpp \
    tf_layer.cpp \
    layer.cpp \
    layer_manager.cpp \
    tf_transformer.cpp \
    tf_frame.cpp

HEADERS += \
    main_window.h \
    map_canvas.h \
    ros2bag_loader_plugin.h \
    foxglove_pipeline.h \
    mcap_parser.h \
    pointcloud_layer.h \
    occupancy_grid_layer.h \
    path_layer.h \
    tf_layer.h \
    layer.h \
    layer_manager.h \
    ros_types.h \
    data_fifo.h \
    time_window_cache.h \
    tf_transformer.h \
    tf_frame.h

# 平台特定配置
win32 {
    # Windows特定配置
    # 如果需要特定的Windows库，可以在这里添加
}

unix:!macx {
    # Linux特定配置
    # 如果需要特定的Linux库，可以在这里添加
}

macx {
    # macOS特定配置
    # 如果需要特定的macOS库，可以在这里添加
}

# 默认包含目录
INCLUDEPATH += .

# 优化配置
CONFIG(debug, debug|release) {
    # 调试配置
    TARGET = mapviz_viewer_debug
} else {
    # 发布配置
    TARGET = mapviz_viewer
    QMAKE_CXXFLAGS += -O2
}
win32 {
    # Windows特定设置
    LIBS += -lopengl32
    # SQLite3库
    INCLUDEPATH += $$PWD/thirdparty/zstd
    LIBS += -L$$PWD/thirdparty/zstd -lzstd
    LIBS += -L$$PWD/thirdparty/Z4 -llz4
}
DEFINES += MCAP_COMPRESSION_NO_LZ4 #MCAP_COMPRESSION_NO_ZSTD

# Include paths for MCAP and ZSTD
INCLUDEPATH += \
    $$PWD/mcap/include \
    $$PWD/thirdparty/zstd
    $$PWD/thirdparty/Z4

# Add MCAP implementation define to the mcap_parser.cpp file
mcap_parser.cpp {
    DEFINES += MCAP_IMPLEMENTATION
}
# 如果需要指定C++标准
QMAKE_CXXFLAGS += -std=c++17
