// layer_manager.cpp
#include "layer_manager.h"
#include "map_canvas.h"
#include "pointcloud_layer.h"
#include "occupancy_grid_layer.h"
#include "path_layer.h"
#include "tf_layer.h"
#include <QColor>
#include <random>

namespace mapviz {

LayerManager::LayerManager(MapCanvas* canvas, QObject* parent)
    : QObject(parent)
    , canvas_(canvas)
{
}

LayerManager::~LayerManager() = default;

void LayerManager::onPointCloudDataReceived(const std::string& topic, const PointCloud2& data) {
    // 查找或创建点云图层
    PointCloudLayer* layer = findLayer<PointCloudLayer>(topic);
    if (!layer) {
        layer = createPointCloudLayer(topic);
    }
    
    if (layer) {
        layer->setPointCloud(data);
        canvas_->setDirty();
        emit layerListChanged();
    }
}

void LayerManager::onOccupancyGridDataReceived(const std::string& topic, const OccupancyGrid& data) {
    qDebug() << "LayerManager received map on topic:" << QString::fromStdString(topic);
    // 查找或创建占据网格图层
    OccupancyGridLayer* layer = findLayer<OccupancyGridLayer>(topic);
    if (!layer) {
        layer = createOccupancyGridLayer(topic);
    }
    
    if (layer) {
        layer->setOccupancyGrid(data);
        canvas_->setDirty();
        emit layerListChanged();
    }
}

void LayerManager::onPathDataReceived(const std::string& topic, const Path& data) {
    // 查找或创建路径图层
    PathLayer* layer = findLayer<PathLayer>(topic);
    if (!layer) {
        layer = createPathLayer(topic);
    }
    
    if (layer) {
        layer->setPath(data);
        canvas_->setDirty();
        emit layerListChanged();
    }
}

void LayerManager::onTFDataReceived(const std::string& topic, const TFMessage& data) {
    // 查找或创建TF图层
    TFLayer* layer = findLayer<TFLayer>(topic);
    if (!layer) {
        layer = createTFLayer(topic);
    }
    
    if (layer) {
        // TF数据处理可能需要特殊处理
        canvas_->setDirty();
        emit layerListChanged();
    }
}

template<typename T>
T* LayerManager::findLayer(const std::string& topic) const {
    // 这里需要根据具体的图层类型进行特化处理
    if constexpr (std::is_same_v<T, PointCloudLayer>) {
        auto it = pointcloud_layers_.find(topic);
        return (it != pointcloud_layers_.end()) ? it->second : nullptr;
    } else if constexpr (std::is_same_v<T, OccupancyGridLayer>) {
        auto it = grid_layers_.find(topic);
        return (it != grid_layers_.end()) ? it->second : nullptr;
    } else if constexpr (std::is_same_v<T, PathLayer>) {
        auto it = path_layers_.find(topic);
        return (it != path_layers_.end()) ? it->second : nullptr;
    } else if constexpr (std::is_same_v<T, TFLayer>) {
        auto it = tf_layers_.find(topic);
        return (it != tf_layers_.end()) ? it->second : nullptr;
    }
    return nullptr;
}

PointCloudLayer* LayerManager::createPointCloudLayer(const std::string& topic) {
    PointCloudLayer* layer = new PointCloudLayer(topic);
    
    // 设置默认颜色（可以根据话题名设置不同颜色）
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<int> dis(100, 255);
    
    QColor color(dis(gen), dis(gen), dis(gen));
    layer->setColor(color);
    layer->setVisible(true);
    
    canvas_->addLayer(layer);
    pointcloud_layers_[topic] = layer;
    
    return layer;
}

OccupancyGridLayer* LayerManager::createOccupancyGridLayer(const std::string& topic) {
    OccupancyGridLayer* layer = new OccupancyGridLayer(topic);
    
    // 设置默认颜色
    layer->setColor(Qt::white);
    layer->setVisible(true);
    
    canvas_->addLayer(layer);
    grid_layers_[topic] = layer;
    
    return layer;
}

PathLayer* LayerManager::createPathLayer(const std::string& topic) {
    PathLayer* layer = new PathLayer(topic);
    
    // 设置默认颜色
    layer->setColor(Qt::green);
    layer->setVisible(true);
    
    canvas_->addLayer(layer);
    path_layers_[topic] = layer;
    
    return layer;
}

TFLayer* LayerManager::createTFLayer(const std::string& topic) {
    TFLayer* layer = new TFLayer(topic, nullptr); // 注意：这里需要传入TF transformer
    
    // 设置默认颜色
    layer->setColor(Qt::yellow);
    layer->setVisible(true);
    
    canvas_->addLayer(layer);
    tf_layers_[topic] = layer;
    
    return layer;
}

void LayerManager::showLayer(const std::string& topic, bool show) {
    Layer* layer = nullptr;
    
    // 在所有图层类型中查找
    auto pc_it = pointcloud_layers_.find(topic);
    if (pc_it != pointcloud_layers_.end()) {
        layer = pc_it->second;
    }
    
    auto grid_it = grid_layers_.find(topic);
    if (!layer && grid_it != grid_layers_.end()) {
        layer = grid_it->second;
    }
    
    auto path_it = path_layers_.find(topic);
    if (!layer && path_it != path_layers_.end()) {
        layer = path_it->second;
    }
    
    auto tf_it = tf_layers_.find(topic);
    if (!layer && tf_it != tf_layers_.end()) {
        layer = tf_it->second;
    }
    
    if (layer) {
        layer->setVisible(show);
        canvas_->setDirty();
    }
}

bool LayerManager::isLayerVisible(const std::string& topic) const {
    const Layer* layer = nullptr;
    
    // 在所有图层类型中查找
    auto pc_it = pointcloud_layers_.find(topic);
    if (pc_it != pointcloud_layers_.end()) {
        layer = pc_it->second;
    }
    
    auto grid_it = grid_layers_.find(topic);
    if (!layer && grid_it != grid_layers_.end()) {
        layer = grid_it->second;
    }
    
    auto path_it = path_layers_.find(topic);
    if (!layer && path_it != path_layers_.end()) {
        layer = path_it->second;
    }
    
    auto tf_it = tf_layers_.find(topic);
    if (!layer && tf_it != tf_layers_.end()) {
        layer = tf_it->second;
    }
    
    return layer ? layer->isVisible() : false;
}

std::vector<std::string> LayerManager::getLayerNames() const {
    std::vector<std::string> names;
    
    for (const auto& pair : pointcloud_layers_) {
        names.push_back(pair.first);
    }
    
    for (const auto& pair : grid_layers_) {
        names.push_back(pair.first);
    }
    
    for (const auto& pair : path_layers_) {
        names.push_back(pair.first);
    }
    
    for (const auto& pair : tf_layers_) {
        names.push_back(pair.first);
    }
    
    return names;
}

} // namespace mapviz
