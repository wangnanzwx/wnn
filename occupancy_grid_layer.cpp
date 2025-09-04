#include "occupancy_grid_layer.h"
#include <QOpenGLFunctions>
#include <QOpenGLContext>
#include <QOpenGLShaderProgram>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QDebug>
#include <cmath>
#include <cstring>

const char* vertex_shader_source =
    "#version 330 core\n"
    "layout (location = 0) in vec2 position;\n"
    "layout (location = 1) in vec2 texCoord;\n"
    "uniform mat4 model;\n"
    "uniform mat4 projection;\n"
    "out vec2 TexCoord;\n"
    "void main()\n"
    "{\n"
    "    gl_Position = projection * model * vec4(position, 0.0, 1.0);\n"
    "    TexCoord = texCoord;\n"
    "}\n";

const char* fragment_shader_source =
    "#version 330 core\n"
    "in vec2 TexCoord;\n"
    "out vec4 FragColor;\n"
    "uniform sampler2D texture1;\n"
    "uniform float alpha;\n"
    "void main()\n"
    "{\n"
    "    FragColor = texture(texture1, TexCoord) * vec4(1.0, 1.0, 1.0, alpha);\n"
    "}\n";

OccupancyGridLayer::OccupancyGridLayer(const std::string& name, QObject *parent)
    : Layer(name, parent)
    , glFunctions_(nullptr)
    , gl_initialized_(false)
    , transformed_(false)
    , texture_id_(0)
    , texture_x_(0.0f)
    , texture_y_(0.0f)
    , texture_size_(0)
    , color_scheme_("map")
    , shader_initialized_(false)
    , vbo_(QOpenGLBuffer::VertexBuffer)
    , texture_needs_update_(false)
    , texture_initialized_(false)
{
    map_palette_ = makeMapPalette();
    costmap_palette_ = makeCostmapPalette();
}

OccupancyGridLayer::~OccupancyGridLayer()
{
    // 清理纹理资源
    if (texture_id_ != 0) {
        if (glFunctions_ && gl_initialized_) {
            glFunctions_->glDeleteTextures(1, &texture_id_);
        }
        texture_id_ = 0;
    }

    // 清理现代 OpenGL 资源
    if (shader_initialized_) {
        vao_.destroy();
        vbo_.destroy();
        shader_program_.removeAllShaders();
    }
}

void OccupancyGridLayer::draw()
{
    if (!transformed_ || occupancy_grid_.data.empty()) {
        return;
    }

    // 确保在正确的 OpenGL 上下文中
    if (!QOpenGLContext::currentContext()) {
        qDebug() << "No OpenGL context for drawing";
        return;
    }

    // 延迟初始化 OpenGL 函数
    if (!gl_initialized_) {
        initializeGL();
        if (!gl_initialized_) {
            qDebug() << "OpenGL initialization failed";
            return;
        }
    }

    // 初始化着色器（确保每次都在正确的上下文中）
    if (!shader_initialized_) {
        initializeShaders();
        if (!shader_initialized_) {
            qDebug() << "Shader initialization failed";
            return;
        }

        // 着色器初始化成功后设置顶点缓冲区
        setupVertexBuffer();
    }

    // 检查是否需要更新纹理
    if (texture_needs_update_) {
        updateTexture();
        texture_needs_update_ = false;

        // 纹理尺寸变化后需要重新设置顶点缓冲区
        setupVertexBuffer();
    }

    // 使用着色器程序
    if (!shader_program_.bind()) {
        qDebug() << "Failed to bind shader program";
        return;
    }
    vao_.bind();

    // 设置模型矩阵
    QMatrix4x4 model;
    model.translate(occupancy_grid_.info.origin.position.x,
                    occupancy_grid_.info.origin.position.y, 0.0f);
    model.scale(occupancy_grid_.info.resolution * occupancy_grid_.info.width,
                occupancy_grid_.info.resolution * occupancy_grid_.info.height, 1.0f);

    shader_program_.setUniformValue("model", model);
    shader_program_.setUniformValue("projection", projection_);
    shader_program_.setUniformValue("alpha", getAlpha());

    // 绑定纹理
    glFunctions_->glActiveTexture(GL_TEXTURE0);
    glFunctions_->glBindTexture(GL_TEXTURE_2D, texture_id_);
    shader_program_.setUniformValue("texture1", 0);

    // 启用混合
    glFunctions_->glEnable(GL_BLEND);
    glFunctions_->glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // 绘制
    glFunctions_->glDrawArrays(GL_TRIANGLES, 0, 6);

    // 禁用混合
    glFunctions_->glDisable(GL_BLEND);

    // 清理
    vao_.release();
    shader_program_.release();
}

void OccupancyGridLayer::transform()
{
    transformed_ = true;
}

void OccupancyGridLayer::setAlpha(float alpha)
{
    Layer::setAlpha(alpha);
}

void OccupancyGridLayer::initializeGL()
{
    // 确保在正确的 OpenGL 上下文中
    if (!QOpenGLContext::currentContext()) {
        qDebug() << "No OpenGL context for initialization";
        return;
    }

    QOpenGLContext* context = QOpenGLContext::currentContext();
    if (context) {
        glFunctions_ = context->functions();
        if (glFunctions_) {
            glFunctions_->initializeOpenGLFunctions();
            gl_initialized_ = true;
            qDebug() << "OpenGL functions initialized successfully";
        }
    }
}

void OccupancyGridLayer::initializeShaders()
{
    // 确保在正确的 OpenGL 上下文中
    if (!QOpenGLContext::currentContext()) {
        qDebug() << "No OpenGL context available for shader initialization";
        return;
    }

    if (!gl_initialized_) {
        initializeGL();
        if (!gl_initialized_) {
            qDebug() << "OpenGL not initialized for shader initialization";
            return;
        }
    }

    // 如果已经初始化，先清理
    if (shader_initialized_) {
        shader_program_.removeAllShaders();
        shader_program_.release();
    }

    shader_program_.create();

    // 编译顶点着色器
    if (!shader_program_.addShaderFromSourceCode(QOpenGLShader::Vertex, vertex_shader_source)) {
        QString error = shader_program_.log();
        qDebug() << "Vertex shader compilation failed:" << error;
        shader_program_.removeAllShaders();
        return;
    }

    // 编译片段着色器
    if (!shader_program_.addShaderFromSourceCode(QOpenGLShader::Fragment, fragment_shader_source)) {
        QString error = shader_program_.log();
        qDebug() << "Fragment shader compilation failed:" << error;
        shader_program_.removeAllShaders();
        return;
    }

    // 链接程序
    if (!shader_program_.link()) {
        QString error = shader_program_.log();
        qDebug() << "Shader program linking failed:" << error;
        shader_program_.removeAllShaders();
        return;
    }

    shader_initialized_ = true;
    qDebug() << "Shader program initialized successfully";
}

void OccupancyGridLayer::setupVertexBuffer()
{
    if (!shader_initialized_) {
        qDebug() << "Cannot setup vertex buffer: shader not initialized";
        return;
    }

    if (!QOpenGLContext::currentContext()) {
        qDebug() << "No OpenGL context for vertex buffer setup";
        return;
    }

    qDebug() << "Setting up vertex buffer with texture coordinates:"
             << texture_x_ << texture_y_;
    if (!shader_initialized_) return;

    // 顶点数据：两个三角形组成一个矩形
    float vertices[] = {
        // 位置          // 纹理坐标
        0.0f, 1.0f,    0.0f, texture_y_,   // 左上
        1.0f, 0.0f,    texture_x_, 0.0f,   // 右下
        0.0f, 0.0f,    0.0f, 0.0f,        // 左下

        0.0f, 1.0f,    0.0f, texture_y_,   // 左上
        1.0f, 1.0f,    texture_x_, texture_y_, // 右上
        1.0f, 0.0f,    texture_x_, 0.0f    // 右下
    };

    // 设置 VAO 和 VBO
    vao_.create();
    vao_.bind();

    vbo_.create();
    vbo_.bind();
    vbo_.allocate(vertices, sizeof(vertices));

    // 设置顶点属性指针
    shader_program_.bind();

    // 位置属性
    shader_program_.enableAttributeArray(0);
    shader_program_.setAttributeBuffer(0, GL_FLOAT, 0, 2, 4 * sizeof(float));

    // 纹理坐标属性
    shader_program_.enableAttributeArray(1);
    shader_program_.setAttributeBuffer(1, GL_FLOAT, 2 * sizeof(float), 2, 4 * sizeof(float));

    shader_program_.release();
    vao_.release();
    vbo_.release();
}

void OccupancyGridLayer::setupTexture()
{
    if (!gl_initialized_ || !glFunctions_) {
        return;
    }

    // 创建纹理如果不存在
    if (texture_id_ == 0) {
        glFunctions_->glGenTextures(1, &texture_id_);
    }

    glFunctions_->glBindTexture(GL_TEXTURE_2D, texture_id_);

    glFunctions_->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glFunctions_->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glFunctions_->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glFunctions_->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    texture_initialized_ = true;
}

void OccupancyGridLayer::setOccupancyGrid(const OccupancyGrid& grid)
{
    occupancy_grid_ = grid;
    transformed_ = true;
    texture_needs_update_ = true;

    // 更新纹理
    const int width = static_cast<int>(occupancy_grid_.info.width);
    const int height = static_cast<int>(occupancy_grid_.info.height);

    if (width <= 0 || height <= 0) {
        return;
    }

    int32_t max_dimension = std::max(height, width);
    texture_size_ = 2;
    while (static_cast<int32_t>(texture_size_) < max_dimension) {
        texture_size_ <<= 1;
    }

    const Palette& palette = (color_scheme_ == "map") ? map_palette_ : costmap_palette_;

    raw_buffer_.resize(texture_size_ * texture_size_, 0);
    color_buffer_.resize(texture_size_ * texture_size_ * 4, 0);

    for (int row = 0; row < height; row++) {
        for (int col = 0; col < width; col++) {
            size_t index_src = static_cast<size_t>(col + row * width);
            size_t index_dst = static_cast<size_t>(col + row * texture_size_);

            if (index_src < occupancy_grid_.data.size()) {
                // 修复：正确处理占据栅格数据值(-1 到 100)
                int8_t value = occupancy_grid_.data[index_src];
                int palette_index;
                if (value == -1) {
                    palette_index = 0;  // 特殊处理-1值
                } else if (value >= 0 && value <= 100) {
                    palette_index = value + 1;  // 正常值范围 0-100 映射到索引 1-101
                } else {
                    // 非法值
                    if (value > 100) {
                        palette_index = 102 + std::min(25, value - 101); // 处理 101-127 范围
                    } else {
                        palette_index = 128 + std::min(126, (-value - 2)); // 处理负值
                    }
                }

                raw_buffer_[index_dst] = static_cast<uchar>(value);
                memcpy(&color_buffer_[index_dst * 4], &palette[palette_index * 4], 4);
            }
        }
    }

    texture_x_ = static_cast<float>(width) / static_cast<float>(texture_size_);
    texture_y_ = static_cast<float>(height) / static_cast<float>(texture_size_);

    // 更新顶点缓冲区的纹理坐标
    if (shader_initialized_) {
        setupVertexBuffer();
    }

    updateTexture();
}

void OccupancyGridLayer::updateOccupancyGrid(const OccupancyGridUpdate& update)
{
    if (raw_buffer_.empty() || color_buffer_.empty()) {
        return;
    }

    const Palette& palette = (color_scheme_ == "map") ? map_palette_ : costmap_palette_;

    int update_width = update.width;
    int update_height = update.height;
    int update_x = update.x;
    int update_y = update.y;

    for (int row = 0; row < update_height; row++) {
        for (int col = 0; col < update_width; col++) {
            size_t index_src = static_cast<size_t>(col + row * update_width);
            size_t index_dst = static_cast<size_t>((col + update_x) + (row + update_y) * texture_size_);

            if (index_src < update.data.size()) {
                int8_t value = update.data[index_src];
                int palette_index;
                if (value == -1) {
                    palette_index = 0;
                } else if (value >= 0 && value <= 100) {
                    palette_index = value + 1;
                } else {
                    if (value > 100) {
                        palette_index = 102 + std::min(25, value - 101);
                    } else {
                        palette_index = 128 + std::min(126, (-value - 2));
                    }
                }

                raw_buffer_[index_dst] = static_cast<uchar>(value);
                memcpy(&color_buffer_[index_dst * 4], &palette[palette_index * 4], 4);
            }
        }
    }

    // 使用局部更新而不是全量更新
    updateTextureRegion(update_x, update_y, update_width, update_height);
}

void OccupancyGridLayer::clear()
{
    // 清空数据
    occupancy_grid_.data.clear();
    raw_buffer_.clear();
    color_buffer_.clear();

    // 删除纹理
    if (texture_id_ != 0 && glFunctions_ && gl_initialized_) {
        glFunctions_->glDeleteTextures(1, &texture_id_);
        texture_id_ = 0;
    }

    texture_initialized_ = false;
    transformed_ = false;
}

OccupancyGridLayer::Palette OccupancyGridLayer::makeMapPalette()
{
    Palette palette;
    uchar* palette_ptr = palette.data();

    // 使用不同的颜色方案：黄色、蓝色、绿色
    // 空闲空间 - 绿色
    for (int i = 0; i < 50; i++) {
        uchar intensity = (i * 255) / 50;
        *palette_ptr++ = 0;         // red
        *palette_ptr++ = intensity; // green
        *palette_ptr++ = 0;         // blue
        *palette_ptr++ = 255;       // alpha
    }

    // 未知区域 - 黄色
    for (int i = 50; i < 80; i++) {
        *palette_ptr++ = 255; // red
        *palette_ptr++ = 255; // green
        *palette_ptr++ = 0;   // blue
        *palette_ptr++ = 255; // alpha
    }

    // 障碍物 - 蓝色
    for (int i = 80; i <= 100; i++) {
        uchar intensity = 100 + ((i - 80) * 155) / 20;
        *palette_ptr++ = 0;          // red
        *palette_ptr++ = 0;          // green
        *palette_ptr++ = intensity;  // blue
        *palette_ptr++ = 255;        // alpha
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

OccupancyGridLayer::Palette OccupancyGridLayer::makeCostmapPalette()
{
    Palette palette;
    uchar* palette_ptr = palette.data();

    // zero values have alpha=0 (透明)
    *palette_ptr++ = 0;   // red
    *palette_ptr++ = 0;   // green
    *palette_ptr++ = 0;   // blue
    *palette_ptr++ = 0;   // alpha

    // 使用绿色到黄色的渐变表示成本值
    for (int i = 1; i <= 50; i++) {
        uchar intensity = (i * 255) / 50;
        *palette_ptr++ = 0;          // red
        *palette_ptr++ = intensity;  // green
        *palette_ptr++ = 0;          // blue
        *palette_ptr++ = 255;        // alpha
    }

    // 使用黄色到橙色的渐变表示中等成本值
    for (int i = 51; i <= 80; i++) {
        uchar intensity = 128 + ((i - 51) * 127) / 30;
        *palette_ptr++ = intensity;  // red
        *palette_ptr++ = intensity;  // green
        *palette_ptr++ = 0;          // blue
        *palette_ptr++ = 255;        // alpha
    }

    // 使用橙色到红色的渐变表示高成本值
    for (int i = 81; i <= 98; i++) {
        uchar intensity = 128 + ((i - 81) * 127) / 18;
        *palette_ptr++ = 255;       // red
        *palette_ptr++ = 255 - intensity; // green
        *palette_ptr++ = 0;          // blue
        *palette_ptr++ = 255;        // alpha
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

void OccupancyGridLayer::updateTexture()
{
    if (!gl_initialized_ || !glFunctions_) {
        return;
    }

    // 初始化纹理如果尚未初始化
    if (!texture_initialized_) {
        setupTexture();
    }

    // 绑定纹理
    glFunctions_->glBindTexture(GL_TEXTURE_2D, texture_id_);

    // 上传完整纹理数据
    if (!color_buffer_.empty()) {
        glFunctions_->glTexImage2D(
            GL_TEXTURE_2D,
            0,
            GL_RGBA,
            static_cast<GLsizei>(texture_size_),
            static_cast<GLsizei>(texture_size_),
            0,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            color_buffer_.data()
            );
    }

    glFunctions_->glBindTexture(GL_TEXTURE_2D, 0);
}

void OccupancyGridLayer::updateTextureRegion(int x, int y, int width, int height)
{
    if (!gl_initialized_ || !glFunctions_ || !texture_initialized_) {
        return;
    }

    // 绑定纹理
    glFunctions_->glBindTexture(GL_TEXTURE_2D, texture_id_);

    // 使用 glTexSubImage2D 进行局部更新
    if (!color_buffer_.empty()) {
        // 计算偏移量在完整纹理中的位置
        int bytes_per_pixel = 4;

        glFunctions_->glTexSubImage2D(
            GL_TEXTURE_2D,
            0,
            x,
            y,
            width,
            height,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            color_buffer_.data() + (y * texture_size_ + x) * bytes_per_pixel
            );
    }

    glFunctions_->glBindTexture(GL_TEXTURE_2D, 0);
}
