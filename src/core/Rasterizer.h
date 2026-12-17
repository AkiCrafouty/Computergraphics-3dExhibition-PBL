#pragma once

// 吕和谐负责：扫描线填充、Z-Buffer、透视校正纹理映射、Flat/Gouraud/Phong 着色。
// Header-only，C++17；不依赖 OpenGL/第三方数学库。
// 输入顶点必须已经完成模型/视图/投影变换，并转换到屏幕坐标。
// cameraDepth 使用正数，表示相机空间中沿视线方向的深度（越小越近）。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace exhibition::rasterizer {

struct Vec2 { float x = 0.0f, y = 0.0f; };
struct Vec3 { float x = 0.0f, y = 0.0f, z = 0.0f; };
struct Color { float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f; };

inline Vec3 operator*(Vec3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
inline Color operator*(Color a, Color b) {
    return {a.r*b.r, a.g*b.g, a.b*b.b, a.a*b.a};
}
inline Color operator*(Color a, float s) {
    return {a.r*s, a.g*s, a.b*s, a.a};
}
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 normalize(Vec3 v) {
    const float len = std::sqrt(dot(v, v));
    return len > 1e-8f ? v*(1.0f/len) : Vec3{0, 0, 1};
}

enum class ShadingMode { Flat, Gouraud, Phong };

struct RasterVertex {
    Vec2 screen{};                 // 屏幕坐标
    float invW = 1.0f;             // 1 / clipW
    float cameraDepth = 1.0f;      // 正数；越小越靠近相机
    Vec2 uv{};
    Vec3 normal{0, 0, 1};
    Color vertexColor{};
};

struct PixelLog {
    int x = 0, y = 0;
    Vec2 uv{};
    float cameraDepth = 0.0f;
    Color texSample{};
};

using TextureSampler = std::function<Color(Vec2)>;
using PhongShader = std::function<Color(Vec3, Vec2, Color)>;
using PixelLogCallback = std::function<void(const PixelLog&)>;

struct RasterConfig {
    int width = 320, height = 240;
    ShadingMode shading = ShadingMode::Phong;
    Color flatColor{1, 1, 1, 1};
    TextureSampler sampleTexture;
    PhongShader phongShader;
    PixelLogCallback onPixel;
};

class FrameBuffer {
public:
    FrameBuffer(int width, int height) { resize(width, height); }

    void resize(int width, int height) {
        if (width <= 0 || height <= 0)
            throw std::invalid_argument("FrameBuffer size must be positive");
        width_ = width;
        height_ = height;
        colors_.assign(static_cast<std::size_t>(width)*height, Color{0,0,0,1});
        depth_.assign(static_cast<std::size_t>(width)*height,
                      std::numeric_limits<float>::infinity());
    }

    int width() const { return width_; }
    int height() const { return height_; }
    const Color& colorAt(int x, int y) const { return colors_.at(index(x,y)); }
    float depthAt(int x, int y) const { return depth_.at(index(x,y)); }

    void clear(Color color = {0,0,0,1}) {
        std::fill(colors_.begin(), colors_.end(), color);
        std::fill(depth_.begin(), depth_.end(),
                  std::numeric_limits<float>::infinity());
    }

private:
    friend class Rasterizer;
    std::size_t index(int x, int y) const {
        return static_cast<std::size_t>(y)*width_ + x;
    }
