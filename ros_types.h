#ifndef ROS_TYPES_H
#define ROS_TYPES_H

#include <vector>
#include <string>
#include <array>
#include <cmath>
#include <cstdint>

// 基础数据结构
struct Time {
    uint32_t sec;
    uint32_t nanosec;

    Time() : sec(0), nanosec(0) {}
    Time(uint32_t s, uint32_t ns) : sec(s), nanosec(ns) {}
};

struct Header {
    Time stamp;
    std::string frame_id;
};

struct Point32 {
    float x, y, z;

    Point32() : x(0), y(0), z(0) {}
    Point32(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    
    Point32 operator+(const Point32& other) const {
        return Point32(x + other.x, y + other.y, z + other.z);
    }
    
    Point32 operator-(const Point32& other) const {
        return Point32(x - other.x, y - other.y, z - other.z);
    }
};

struct Vector3 {
    double x, y, z;

    Vector3() : x(0), y(0), z(0) {}
    Vector3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    double length() const {
        return sqrt(x*x + y*y + z*z);
    }

    Vector3 normalized() const {
        double len = length();
        if (len > 0) {
            return Vector3(x/len, y/len, z/len);
        }
        return Vector3(0, 0, 0);
    }

    Vector3 operator+(const Vector3& other) const {
        return Vector3(x + other.x, y + other.y, z + other.z);
    }

    Vector3 operator-(const Vector3& other) const {
        return Vector3(x - other.x, y - other.y, z - other.z);
    }

    Vector3 operator*(double s) const {
        return Vector3(x * s, y * s, z * s);
    }
};

struct Quaternion {
    double x, y, z, w;

    Quaternion() : x(0), y(0), z(0), w(1) {}
    Quaternion(double x_, double y_, double z_, double w_) : x(x_), y(y_), z(z_), w(w_) {}
};

struct Transform {
    Vector3 translation;
    Quaternion rotation;

    Transform() {}

    Transform(const Vector3& t, const Quaternion& r)
        : translation(t), rotation(r) {}
};

// 几何消息类型
struct Point {
    double x;
    double y;
    double z;
};

struct PointStamped {
    Header header;
    Point point;
};

struct Pose {
    Point position;
    Quaternion orientation;
};

struct PoseStamped {
    Header header;
    Pose pose;
};

struct PoseWithCovariance {
    Pose pose;
    std::array<double, 36> covariance;
};

struct Twist {
    Vector3 linear;
    Vector3 angular;
};

struct TwistWithCovariance {
    Twist twist;
    std::array<double, 36> covariance;
};

// TF消息类型
struct TransformStamped {
    Header header;
    std::string child_frame_id;
    Transform transform;
};

struct TFMessage {
    std::vector<TransformStamped> transforms;
};

// 导航消息类型
struct Path {
    Header header;
    std::vector<PoseStamped> poses;
};

struct Odometry {
    Header header;
    std::string child_frame_id;
    PoseWithCovariance pose;
    TwistWithCovariance twist;
};

struct MapMetaData {
    Time map_load_time;
    float resolution;
    uint32_t width;
    uint32_t height;
    Pose origin;
};

struct OccupancyGrid {
    Header header;
    MapMetaData info;
    std::vector<int8_t> data;
};

struct OccupancyGridUpdate {
    Header header;
    int32_t x;
    int32_t y;
    uint32_t width;
    uint32_t height;
    std::vector<int8_t> data;
};

// 传感器消息类型
struct PointField {
    std::string name;
    uint32_t offset;
    uint8_t datatype;
    uint32_t count;
    
    // 常量定义
    static const uint8_t INT8 = 1;
    static const uint8_t UINT8 = 2;
    static const uint8_t INT16 = 3;
    static const uint8_t UINT16 = 4;
    static const uint8_t INT32 = 5;
    static const uint8_t UINT32 = 6;
    static const uint8_t FLOAT32 = 7;
    static const uint8_t FLOAT64 = 8;
};

struct PointCloud2 {
    Header header;
    uint32_t height;
    uint32_t width;
    std::vector<PointField> fields;
    bool is_bigendian;
    uint32_t point_step;
    uint32_t row_step;
    std::vector<uint8_t> data;
    bool is_dense;
};

struct Image {
    Header header;
    uint32_t height;
    uint32_t width;
    std::string encoding;
    uint8_t is_bigendian;
    uint32_t step;
    std::vector<uint8_t> data;
};

struct LaserScan {
    Header header;
    float angle_min;
    float angle_max;
    float angle_increment;
    float time_increment;
    float scan_time;
    float range_min;
    float range_max;
    std::vector<float> ranges;
    std::vector<float> intensities;
};

struct Imu {
    Header header;
    Quaternion orientation;
    std::array<double, 9> orientation_covariance;
    Vector3 angular_velocity;
    std::array<double, 9> angular_velocity_covariance;
    Vector3 linear_acceleration;
    std::array<double, 9> linear_acceleration_covariance;
};

// 可视化消息类型
struct ColorRGBA {
    float r;
    float g;
    float b;
    float a;
};

struct Marker {
    Header header;
    std::string ns;
    int32_t id;
    int32_t type;
    int32_t action;
    Pose pose;
    Vector3 scale;
    ColorRGBA color;
    Time lifetime;
    bool frame_locked;
    std::vector<Point> points;
    std::vector<ColorRGBA> colors;
    std::string text;
    std::string mesh_resource;
    bool mesh_use_embedded_materials;
    
    // 常量定义
    static const int32_t ARROW = 0;
    static const int32_t CUBE = 1;
    static const int32_t SPHERE = 2;
    static const int32_t CYLINDER = 3;
    static const int32_t LINE_STRIP = 4;
    static const int32_t LINE_LIST = 5;
    static const int32_t CUBE_LIST = 6;
    static const int32_t SPHERE_LIST = 7;
    static const int32_t POINTS = 8;
    static const int32_t TEXT_VIEW_FACING = 9;
    static const int32_t MESH_RESOURCE = 10;
    static const int32_t TRIANGLE_LIST = 11;
    
    static const int32_t ADD = 0;
    static const int32_t MODIFY = 0;
    static const int32_t DELETE = 2;
    static const int32_t DELETEALL = 3;
};

struct MarkerArray {
    std::vector<Marker> markers;
};

// 标准消息类型
struct String {
    std::string data;
};

#endif // ROS_TYPES_H