#ifndef OCCUPANCY_GRID_LAYER_H
#define OCCUPANCY_GRID_LAYER_H

#include "layer.h"
#include "ros_types.h"
#include <vector>
#include <array>
#include <QOpenGLFunctions>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLShaderProgram>
#include <QMatrix4x4>

class OccupancyGridLayer : public Layer
{
    Q_OBJECT

public:
    explicit OccupancyGridLayer(const std::string& name, QObject *parent = nullptr);
    ~OccupancyGridLayer() override;

    void draw() override;
    void transform() override;

    void setOccupancyGrid(const OccupancyGrid& grid);
    void updateOccupancyGrid(const OccupancyGridUpdate& update);  // 添加增量更新方法
    void clear();  // 添加清除方法
    const OccupancyGrid& getOccupancyGrid() const { return occupancy_grid_; }

    void setAlpha(float alpha) ;
    void setColorScheme(const std::string& scheme) { color_scheme_ = scheme; updateTexture(); }

    bool isTransformed() const { return transformed_; }

    void setProjectionMatrix(const QMatrix4x4& projection) { projection_ = projection; }

private:
    QOpenGLFunctions* glFunctions_;
    bool gl_initialized_;

    OccupancyGrid occupancy_grid_;
    bool transformed_;

    GLuint texture_id_;
    float texture_x_, texture_y_;
    std::vector<uchar> raw_buffer_;
    std::vector<uchar> color_buffer_;
    uint32_t texture_size_;

    std::string color_scheme_;

    // 现代 OpenGL 对象
    QOpenGLBuffer vbo_;
    QOpenGLVertexArrayObject vao_;
    QOpenGLShaderProgram shader_program_;
    bool shader_initialized_;

    QMatrix4x4 projection_;

    typedef std::array<uchar, 256*4> Palette;
    Palette map_palette_;
    Palette costmap_palette_;

    Palette makeMapPalette();
    Palette makeCostmapPalette();
    void updateTexture();
    void updateTextureRegion(int x, int y, int width, int height);  // 添加局部纹理更新方法
    void initializeGL();
    void initializeShaders();
    void setupVertexBuffer();
    void setupTexture();  // 添加纹理设置方法
    bool texture_needs_update_;  // 添加这行
    bool texture_initialized_;    // 添加纹理初始化标志
};

#endif // OCCUPANCY_GRID_LAYER_H
