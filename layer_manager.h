// layer_manager.h
#pragma once

#include <QObject>
#include <map>
#include <string>
#include <vector>
#include "ros_types.h"
#include "map_canvas.h"

// 前向声明
class Layer;
class PointCloudLayer;
class OccupancyGridLayer;
class PathLayer;
class TFLayer;

namespace mapviz {

class LayerManager : public QObject
{
    Q_OBJECT

public:
    explicit LayerManager(MapCanvas* canvas, QObject* parent = nullptr);
    ~LayerManager() override;
    
    // 数据接收槽
    void onPointCloudDataReceived(const std::string& topic, const PointCloud2& data);
    void onOccupancyGridDataReceived(const std::string& topic, const OccupancyGrid& data);
    void onPathDataReceived(const std::string& topic, const Path& data);
    void onTFDataReceived(const std::string& topic, const TFMessage& data);
    
    // 图层管理
    void showLayer(const std::string& topic, bool show = true);
    void hideLayer(const std::string& topic) { showLayer(topic, false); }
    bool isLayerVisible(const std::string& topic) const;
    
    // 获取图层列表
    std::vector<std::string> getLayerNames() const;

signals:
    void layerListChanged();

private:
    // 创建图层的辅助函数
    PointCloudLayer* createPointCloudLayer(const std::string& topic);
    OccupancyGridLayer* createOccupancyGridLayer(const std::string& topic);
    PathLayer* createPathLayer(const std::string& topic);
    TFLayer* createTFLayer(const std::string& topic);
    
    // 查找图层的辅助函数
    template<typename T>
    T* findLayer(const std::string& topic) const;
    
    MapCanvas* canvas_;
    
    // 图层映射
    std::map<std::string, PointCloudLayer*> pointcloud_layers_;
    std::map<std::string, OccupancyGridLayer*> grid_layers_;
    std::map<std::string, PathLayer*> path_layers_;
    std::map<std::string, TFLayer*> tf_layers_;
};

} // namespace mapviz