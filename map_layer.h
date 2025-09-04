#ifndef MAP_LAYER_H
#define MAP_LAYER_H

#include "layer.h"
#include "ros_types.h"
#include <QOpenGLTexture>
#include <vector>
#include <array>

class MapLayer : public Layer
{
    Q_OBJECT

public:
    explicit MapLayer(const std::string& name, QObject *parent = nullptr);
    ~MapLayer() override;

    void draw() override;
    void transform() override;
    
    void setOccupancyGrid(const OccupancyGrid& grid);
    const OccupancyGrid& getOccupancyGrid() const { return occupancy_grid_; }
    
    void setAlpha(double alpha) { alpha_ = static_cast<float>(alpha); }
    void setColorScheme(const QString& scheme) { color_scheme_ = scheme; }

private:
    OccupancyGrid occupancy_grid_;
    bool transformed_;
    
    GLuint texture_id_;
    float texture_x_, texture_y_;
    std::vector<uchar> raw_buffer_;
    std::vector<uchar> color_buffer_;
    uint32_t texture_size_;
    
    QString color_scheme_;
    
    typedef std::array<uchar, 256*4> Palette;
    Palette map_palette_;
    Palette costmap_palette_;
    
    Palette makeMapPalette();
    Palette makeCostmapPalette();
    void updateTexture();
};

#endif // MAP_LAYER_H
