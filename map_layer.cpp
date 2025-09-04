#include "map_layer.h"
#include <QOpenGLFunctions>
#include <cmath>

MapLayer::MapLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , transformed_(false)
    , texture_id_(0)
    , texture_x_(0.0f)
    , texture_y_(0.0f)
    , texture_size_(0)
    , map_palette_(makeMapPalette())
    , costmap_palette_(makeCostmapPalette())
    , color_scheme_("map")
{
}

MapLayer::~MapLayer()
{
    // 清理纹理资源
}

void MapLayer::draw()
{
    if (!transformed_ || occupancy_grid_.data.empty()) {
        return;
    }
    
    glPushMatrix();
    
    // 应用变换
    glTranslatef(occupancy_grid_.info.origin.position.x, 
                 occupancy_grid_.info.origin.position.y, 0.0f);
    
    // 应用缩放
    float width = static_cast<float>(occupancy_grid_.info.width);
    float height = static_cast<float>(occupancy_grid_.info.height);
    glScalef(occupancy_grid_.info.resolution, occupancy_grid_.info.resolution, 1.0f);
    
    // 绘制占据栅格
    glColor4f(1.0f, 1.0f, 1.0f, alpha_);
    
    glBegin(GL_TRIANGLES);
    glTexCoord2d(0, 0);
    glVertex2d(0, 0);
    glTexCoord2d(texture_x_, 0);
    glVertex2d(width, 0);
    glTexCoord2d(texture_x_, texture_y_);
    glVertex2d(width, height);
    
    glTexCoord2d(0, 0);
    glVertex2d(0, 0);
    glTexCoord2d(texture_x_, texture_y_);
    glVertex2d(width, height);
    glTexCoord2d(0, texture_y_);
    glVertex2d(0, height);
    glEnd();
    
    glPopMatrix();
}

void MapLayer::transform()
{
    // 在这个简化版本中，我们假设变换总是成功的
    transformed_ = true;
}

void MapLayer::setOccupancyGrid(const OccupancyGrid& grid)
{
    occupancy_grid_ = grid;
    transformed_ = true;
    
    // 更新纹理
    const int width = occupancy_grid_.info.width;
    const int height = occupancy_grid_.info.height;
    
    int32_t max_dimension = std::max(height, width);
    texture_size_ = 2;
    while (texture_size_ < max_dimension) {
        texture_size_ <<= 1;
    }
    
    const Palette& palette = (color_scheme_ == "map") ? map_palette_ : costmap_palette_;
    
    raw_buffer_.resize(texture_size_ * texture_size_, 0);
    color_buffer_.resize(texture_size_ * texture_size_ * 4, 0);
    
    for (size_t row = 0; row < height; row++) {
        for (size_t col = 0; col < width; col++) {
            size_t index_src = (col + row * width);
            size_t index_dst = (col + row * texture_size_);
            uchar value = static_cast<uchar>(occupancy_grid_.data[index_src]);
            raw_buffer_[index_dst] = value;
            memcpy(&color_buffer_[index_dst * 4], &palette[value * 4], 4);
        }
    }
    
    texture_x_ = static_cast<float>(width) / static_cast<float>(texture_size_);
    texture_y_ = static_cast<float>(height) / static_cast<float>(texture_size_);
    
    updateTexture();
}

MapLayer::Palette MapLayer::makeMapPalette()
{
    Palette palette;
    uchar* palette_ptr = palette.data();
    
    // Standard gray map palette values
    for (int i = 0; i <= 100; i++) {
        uchar v = 255 - (255 * i) / 100;
        *palette_ptr++ = v;   // red
        *palette_ptr++ = v;   // green
        *palette_ptr++ = v;   // blue
        *palette_ptr++ = 255; // alpha
    }
    
    // illegal positive values in green
    for (int i = 101; i <= 127; i++) {
        *palette_ptr++ = 0;   // red
        *palette_ptr++ = 255; // green
        *palette_ptr++ = 0;   // blue
        *palette_ptr++ = 255; // alpha
    }
    
    // illegal negative (char) values in shades of red/yellow
    for (int i = 128; i <= 254; i++) {
        *palette_ptr++ = 255; // red
        *palette_ptr++ = (255 * (i - 128)) / (254 - 128); // green
        *palette_ptr++ = 0;   // blue
        *palette_ptr++ = 255; // alpha
    }
    
    // legal -1 value is tasteful blueish greenish grayish color
    *palette_ptr++ = 0x70; // red
    *palette_ptr++ = 0x89; // green
    *palette_ptr++ = 0x86; // blue
    *palette_ptr++ = 160;  // alpha
    
    return palette;
}

MapLayer::Palette MapLayer::makeCostmapPalette()
{
    Palette palette;
    uchar* palette_ptr = palette.data();
    
    // zero values have alpha=0
    *palette_ptr++ = 0;   // red
    *palette_ptr++ = 0;   // green
    *palette_ptr++ = 0;   // blue
    *palette_ptr++ = 0;   // alpha
    
    // Blue to red spectrum for most normal cost values
    for (int i = 1; i <= 98; i++) {
        uchar v = (255 * i) / 100;
        *palette_ptr++ = v;         // red
        *palette_ptr++ = 0;         // green
        *palette_ptr++ = 255 - v;   // blue
        *palette_ptr++ = 255;       // alpha
    }
    
    // inscribed obstacle values (99) in cyan
    *palette_ptr++ = 0;   // red
    *palette_ptr++ = 255; // green
    *palette_ptr++ = 255; // blue
    *palette_ptr++ = 255; // alpha
    
    // lethal obstacle values (100) in purple
    *palette_ptr++ = 255; // red
    *palette_ptr++ = 0;   // green
    *palette_ptr++ = 255; // blue
    *palette_ptr++ = 255; // alpha
    
    // illegal positive values in green
    for (int i = 101; i <= 127; i++) {
        *palette_ptr++ = 0;   // red
        *palette_ptr++ = 255; // green
        *palette_ptr++ = 0;   // blue
        *palette_ptr++ = 255; // alpha
    }
    
    // illegal negative (char) values in shades of red/yellow
    for (int i = 128; i <= 254; i++) {
        *palette_ptr++ = 255; // red
        *palette_ptr++ = (255 * (i - 128)) / (254 - 128); // green
        *palette_ptr++ = 0;   // blue
        *palette_ptr++ = 255; // alpha
    }
    
    // legal -1 value is tasteful blueish greenish grayish color
    *palette_ptr++ = 0x70; // red
    *palette_ptr++ = 0x89; // green
    *palette_ptr++ = 0x86; // blue
    *palette_ptr++ = 160;  // alpha
    
    return palette;
}

void MapLayer::updateTexture()
{
    // 在实际实现中，这里会创建和更新OpenGL纹理
    // 由于这是一个简化版本，我们只是设置纹理坐标
}
