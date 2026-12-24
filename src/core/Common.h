/**
 * Common.h —— 《迷你三维展厅 · 一器一世界》公共接口
 *
 * 四个实现文件按人分工，每人一个 .cpp：
 *   GeometryClip.cpp      徐晓婕：三维变换、视景体裁剪、背面剔除、曲面求值
 *   RasterTexture.cpp     吕和谐：扫描线填充、Z-buffer、透视校正纹理映射、Flat/Gouraud/Phong 着色
 *   LightingShadowRT.cpp  陈丽雅：Phong 光照、阴影图深度比较、CPU 光追求交与一次漫反射
 *   SceneNavApp.cpp       邱诗雨：OBJ 解析与场景装配、HUD、二维导航、日志、入口
 *
 * 本头文件只放共享数据结构与函数声明；全部三维计算在 CPU 完成，GDI 仅做呈现。
 */
#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <windowsx.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace mg {

// ============================================================================
// 一、三维数学基础（徐晓婕）—— 向量、4x4 矩阵、视点/投影矩阵
// ============================================================================
constexpr float PI_F = 3.14159265358979323846f;

inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float radians(float deg) { return deg * PI_F / 180.0f; }

struct Vec2 {
    float x = 0, y = 0;
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
};

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() = default;
    explicit Vec3(float v) : x(v), y(v), z(v) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
};
inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v) {
    float l = length(v);
    return l > 1e-12f ? v / l : Vec3(0, 1, 0);
}
inline Vec3 vmin(const Vec3& a, const Vec3& b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}
inline Vec3 vmax(const Vec3& a, const Vec3& b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

struct Vec4 {
    float x = 0, y = 0, z = 0, w = 0;
    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
    Vec4(const Vec3& v, float w_) : x(v.x), y(v.y), z(v.z), w(w_) {}
};

// 行主序 + 列向量约定：v' = M * v
struct Mat4 {
    float m[4][4];
    Mat4() { identity(); }
    void identity() {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) m[i][j] = (i == j) ? 1.0f : 0.0f;
    }
    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                float s = 0;
                for (int k = 0; k < 4; ++k) s += m[i][k] * o.m[k][j];
                r.m[i][j] = s;
            }
        return r;
    }
    Vec4 mul(const Vec4& v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3] * v.w,
                m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3] * v.w,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3] * v.w,
                m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3] * v.w};
    }
    Vec3 point(const Vec3& p) const { Vec4 r = mul(Vec4(p, 1.0f)); return {r.x, r.y, r.z}; }
    Vec3 dir(const Vec3& d) const { Vec4 r = mul(Vec4(d, 0.0f)); return {r.x, r.y, r.z}; }
};

inline Mat4 matTranslate(const Vec3& t) {
    Mat4 r; r.m[0][3] = t.x; r.m[1][3] = t.y; r.m[2][3] = t.z; return r;
}
inline Mat4 matScale(const Vec3& s) {
    Mat4 r; r.m[0][0] = s.x; r.m[1][1] = s.y; r.m[2][2] = s.z; return r;
}
inline Mat4 matRotY(float rad) {
    Mat4 r; float c = std::cos(rad), s = std::sin(rad);
    r.m[0][0] = c; r.m[0][2] = s; r.m[2][0] = -s; r.m[2][2] = c; return r;
}
// 右手系视点矩阵（相机看向 -Z）
inline Mat4 matLookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
    Vec3 f = normalize(center - eye);
    Vec3 s = normalize(cross(f, up));
    Vec3 u = cross(s, f);
    Mat4 r;
    r.m[0][0] = s.x; r.m[0][1] = s.y; r.m[0][2] = s.z; r.m[0][3] = -dot(s, eye);
    r.m[1][0] = u.x; r.m[1][1] = u.y; r.m[1][2] = u.z; r.m[1][3] = -dot(u, eye);
    r.m[2][0] = -f.x; r.m[2][1] = -f.y; r.m[2][2] = -f.z; r.m[2][3] = dot(f, eye);
    return r;
}
// 透视投影（NDC x,y,z ∈ [-1,1]，深度小者更近）
inline Mat4 matPerspective(float fovyRad, float aspect, float zn, float zf) {
    float f = 1.0f / std::tan(fovyRad * 0.5f);
    Mat4 r;
    r.m[0][0] = f / aspect;
    r.m[1][1] = f;
    r.m[2][2] = (zf + zn) / (zn - zf);
    r.m[2][3] = (2.0f * zf * zn) / (zn - zf);
    r.m[3][2] = -1.0f;
    r.m[3][3] = 0.0f;
    return r;
}

// 均匀三次 B 样条（端点钳制，过首末控制点）—— 实现见 GeometryClip.cpp
Vec3 bsplinePoint(const std::vector<Vec3>& P, float t);

// ============================================================================
// 二、几何数据结构（徐晓婕：曲面/过程几何；邱诗雨：OBJ 解析）
// ============================================================================
struct Vertex {
    Vec3 p, n;
    Vec2 uv;
};

struct Mesh {
    std::string name;
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    Vec3 bbMin{-0.5f, -0.5f, -0.5f}, bbMax{0.5f, 0.5f, 0.5f};
    void computeBounds() {
        if (vertices.empty()) return;
        bbMin = bbMax = vertices[0].p;
        for (auto& v : vertices) {
            bbMin = vmin(bbMin, v.p);
            bbMax = vmax(bbMax, v.p);
        }
    }
    int triCount() const { return (int)indices.size() / 3; }
};

namespace geo {
// 顶点/索引累积器
struct VBuf {
    std::vector<Vertex> v;
    std::vector<uint32_t> idx;
    uint32_t add(const Vec3& p, const Vec3& n, const Vec2& t) {
        v.push_back({p, n, t});
        return (uint32_t)v.size() - 1;
    }
    void tri(uint32_t a, uint32_t b, uint32_t c) {
        idx.push_back(a); idx.push_back(b); idx.push_back(c);
    }
    void quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        tri(a, b, c); tri(a, c, d);
    }
    void moveTo(Mesh& m, const std::string& name) {
        m.name = name;
        m.vertices = std::move(v);
        m.indices = std::move(idx);
        m.computeBounds();
    }
};
void revolve(VBuf& b, const std::vector<Vec2>& prof, int seg, bool capBottom, bool capTop);
void torusArc(VBuf& b, const Vec3& center, float R, float r, float a0, float a1, int su, int sv);
void tube(VBuf& b, const Vec3& p0, const Vec3& p1, float r0, float r1, int seg);
}  // namespace geo

bool loadOBJ(const std::string& path, Mesh& out);                        // 邱诗雨
Mesh makeVaseMesh();                                                     // 徐晓婕
Mesh makePotMesh();                                                      // 徐晓婕
Mesh makeCenserMesh();                                                   // 徐晓婕
Mesh makePedestalMesh(int nu, int nv, float sx, float sz, float h);      // 徐晓婕
Mesh makeQuadMesh(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, const Vec2& t0,
                  const Vec2& t1, const Vec2& t2, const Vec2& t3, const Vec3& normal);
Mesh makeBoxMesh(const Vec3& half);

// ============================================================================
// 三、视景体裁剪与视口变换（徐晓婕）
// ============================================================================
struct ClipVertex {
    Vec4 clip;
    Vec3 world;
    Vec3 normal;
    Vec2 uv;
    Vec3 color;
};

struct ScreenVertex {
    float x = 0, y = 0, z = 0;
    float invW = 1.0f;
    Vec3 world, normal;
    Vec2 uv;
    Vec3 color;
};

int clipTriangle(const ClipVertex in[3], ClipVertex out[7]);  // 6 面裁剪，返回顶点数
ScreenVertex toScreen(const ClipVertex& v, int vx, int vy, int vw, int vh);

// ============================================================================
// 四、光栅化（吕和谐）—— 三角形边函数填充 + Z-buffer + 透视校正
// ============================================================================
struct Framebuffer {
    int width = 0, height = 0;
    std::vector<uint32_t> color;  // 0x00RRGGBB
    std::vector<float> depth;     // [0,1]，小者更近
    void resize(int w, int h) {
        width = w;
        height = h;
        color.assign((size_t)w * h, 0);
        depth.assign((size_t)w * h, 1.0f);
    }
    void clear(uint32_t c) {
        std::fill(color.begin(), color.end(), c);
        std::fill(depth.begin(), depth.end(), 1.0f);
    }
};

struct RasterStats {
    long long tris = 0, culled = 0, rasterized = 0, fragments = 0;
};

// 光栅化像素调试信息：用于记录指定屏幕像素的光栅化过程
struct RasterDebugInfo {
    int targetX = -1;
    int targetY = -1;

    int x = -1;
    int y = -1;

    float w0 = 0.0f;
    float w1 = 0.0f;
    float w2 = 0.0f;

    float depth = 0.0f;
    float u = 0.0f;
    float v = 0.0f;

    Vec3 world;

    bool covered = false;
    bool depthPassed = false;
    bool hasWorld = false;
};

extern RasterStats g_rasterStats;

typedef uint32_t (*FragmentFn)(void* user, const Vec3& world, const Vec3& normal, const Vec2& uv,
                               const Vec3& litColor);

namespace raster {
void triangle(Framebuffer& fb, const ScreenVertex& a, const ScreenVertex& b, const ScreenVertex& c,
              FragmentFn fn, void* user, bool cullBackface, int clipX0, int clipY0, int clipX1,
              int clipY1, RasterDebugInfo* debug = nullptr);

void depthTriangle(float* depth, int w, int h, const ScreenVertex& a, const ScreenVertex& b,
                   const ScreenVertex& c, bool cullBackface);
}  // namespace raster

// ============================================================================
// 五、纹理（吕和谐：加载与程序化生成；陈丽雅：采样）
// ============================================================================
inline uint32_t rgb(int r, int g, int b) {
    return ((uint32_t)clampf((float)r, 0, 255) << 16) | ((uint32_t)clampf((float)g, 0, 255) << 8) |
           (uint32_t)clampf((float)b, 0, 255);
}
inline Vec3 rgbToVec(uint32_t c) {
    return Vec3(((c >> 16) & 255) / 255.0f, ((c >> 8) & 255) / 255.0f, (c & 255) / 255.0f);
}
inline uint32_t vecToRgb(const Vec3& c) {
    return rgb((int)(clampf(c.x, 0, 1) * 255.0f + 0.5f), (int)(clampf(c.y, 0, 1) * 255.0f + 0.5f),
               (int)(clampf(c.z, 0, 1) * 255.0f + 0.5f));
}

struct Texture {
    int width = 0, height = 0;
    std::string name;
    std::vector<uint32_t> pixels;
    bool valid() const { return width > 0 && height > 0 && pixels.size() == (size_t)width * height; }
    uint32_t texel(int x, int y) const {
        x = ((x % width) + width) % width;
        y = ((y % height) + height) % height;
        return pixels[(size_t)y * width + x];
    }
    // 双线性采样（可重复平铺）—— 陈丽雅
    uint32_t sampleBilinear(float u, float v) const {
        if (!valid()) return 0x00FFFFFF;
        float fx = u * width - 0.5f, fy = v * height - 0.5f;
        int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
        float ax = fx - x0, ay = fy - y0;
        Vec3 r = rgbToVec(texel(x0, y0)) * ((1 - ax) * (1 - ay)) +
                 rgbToVec(texel(x0 + 1, y0)) * (ax * (1 - ay)) +
                 rgbToVec(texel(x0, y0 + 1)) * ((1 - ax) * ay) +
                 rgbToVec(texel(x0 + 1, y0 + 1)) * (ax * ay);
        return vecToRgb(r);
    }
};

bool loadImageFile(const std::string& path, Texture& out);
Texture makeCheckerTexture(int size);
Texture makeWallTexture(int w = 512, int h = 384);
Texture makeStoneTexture(int size = 256);

// ============================================================================
// 六、光照与阴影（陈丽雅）
// ============================================================================
struct Light {
    Vec3 pos{0.0f, 2.4f, -1.2f};
    Vec3 color{1.0f, 0.97f, 0.92f};
    float intensity = 1.0f;
};

struct Material {
    Vec3 albedo{0.8f, 0.8f, 0.8f};
    Vec3 specColor{1.0f, 1.0f, 1.0f};
    float shininess = 48.0f;
    float specStrength = 0.30f;
    int texId = -1;
};

struct ShadowMap {
    int size = 0;
    std::vector<float> depth;  // [0,1]
    Mat4 viewProj;
    float bias = 0.0022f;
    void init(int n) {
        size = n;
        depth.assign((size_t)n * n, 1.0f);
    }
    bool project(const Vec3& w, float& u, float& v, float& d) const;
    float sampleDepth(int x, int y) const;
    float visibility(const Vec3& world) const;  // 3x3 PCF
};

void computeLightMatrices(const Light& light, const Vec3& target, ShadowMap& sm);
Vec3 shadePoint(const Light& light, const Material& mat, const Vec3& world, const Vec3& normal,
                const Vec3& eye, const Vec3& texColor, float shadow);
uint32_t depthPreviewColor(float d);

// ============================================================================
// 七、渲染管线（吕和谐：调度与着色；陈丽雅：阴影通道）
// ============================================================================
struct RenderObject {
    const Mesh* mesh = nullptr;
    std::string name;
    Mat4 model;
    Material material;
    bool castShadow = true;
    bool visible = true;
};

struct RenderCamera {
    Vec3 eye{0.5f, 1.55f, -1.05f};
    Vec3 look{1.2f, 1.2f, -3.0f};
    float fovDeg = 60.0f;
    float aspect = 4.0f / 3.0f;
    float nearZ = 0.8f;
    float farZ = 30.0f;
    Mat4 view, proj, viewProj;
    void update() {
        view = matLookAt(eye, look, Vec3(0, 1, 0));
        proj = matPerspective(radians(fovDeg), aspect, nearZ, farZ);
        viewProj = proj * view;
    }
};

struct RenderParams {
    int shadingMode = 2;  // 0=Flat 1=Gouraud 2=Phong
    float shadowBias = 0.0022f;
    bool enableShadow = true;
};

struct PixelLog {
    std::string obj;

    int screenX = 0;
    int screenY = 0;

    // 相机空间正深度
    float cameraDepth = 0.0f;

    // 纹理 UV
    float texU = 0.0f;
    float texV = 0.0f;

    // 实际纹理颜色
    uint32_t texSampleRGB = 0x00FFFFFF;

    // 世界空间光源距离
    float lightDistance = -1.0f;

    // 阴影投影深度
    float lightDepth = -1.0f;
    float shadowDepth = -1.0f;

    float bias = 0.0f;

    bool shadowed = false;
    bool occluded = false;
};

class Renderer {
public:
    Framebuffer fb;
    std::vector<RenderObject> objects;
    std::vector<Texture> textures;
    Light light;
    ShadowMap shadow;
    int shadowSize = 1024;
    RenderCamera camera;
    RenderParams params;

    void init(int w, int h, int shadowRes);                                     // 吕和谐
    void setScene(const std::vector<RenderObject>* objs, const std::vector<Texture>* texs);
    void render();                                                              // 吕和谐
    void renderDepthMapPreview();                                               // 陈丽雅
    bool projectPoint(const Vec3& world, float& sx, float& sy, float& depth) const;  // 邱诗雨
    bool sampleLog(int objIndex, PixelLog& out) const;                          // 邱诗雨
    static void printLog(const PixelLog& log);                                  // 邱诗雨

private:
    void renderShadowPass();                                                    // 陈丽雅
    void renderColorPass();                                                     // 吕和谐
    static uint32_t fragmentShader(void* user, const Vec3& world, const Vec3& normal, const Vec2& uv,
                                   const Vec3& litColor);                       // 吕和谐
    uint32_t sampleTexture(int texId, const Vec2& uv) const;                     // 陈丽雅
    float shadowAt(const Vec3& world) const;                                     // 陈丽雅

    const std::vector<RenderObject>* sceneObjects = nullptr;
    std::vector<RasterDebugInfo> rasterDebugByObject;
    const std::vector<Texture>* sceneTextures = nullptr;
    const Material* currentMaterial = nullptr;
    Vec3 eyeForShading;
};

// ============================================================================
// 八、场景装配与浏览路线（邱诗雨）
// ============================================================================
struct CameraState {
    Vec3 eye{0.5f, 1.55f, -1.05f};  // 观察点 A
    Vec3 look{1.2f, 1.2f, -3.0f};
    float fovDeg = 60.0f;
    float aspect = 4.0f / 3.0f;
    float nearZ = 0.8f;
    float farZ = 30.0f;
};

// 统一场景状态：相机 / 光源 / 挡光板 / 阴影偏置 / 着色模式 / 开关 / 随机种子
struct SceneState {
    CameraState cam;
    Light light;             // 默认 (0, 2.4, -1.2)
    float blockerX = 0.63f;  // [0.03, 1.23]
    float blockerY = 1.95f;
    float blockerZ = -2.0f;
    float blockerW = 1.0f, blockerH = 0.9f;
    float shadowBias = 0.0022f;
    int shadingMode = 2;
    bool showNavMap = true;
    bool showDepthMap = false;
    bool showRaytrace = false;
    bool indirect = true;
    bool paused = true;
    float routeT = 1.0f;
    float yaw = 0.0f, pitch = 0.0f;
    uint32_t seed = 20251217;
    int pedestalNu = 24, pedestalNv = 16;
};

struct Route {
    std::vector<Vec3> eyeCP, lookCP;
    std::vector<Vec3> eyeSamples, lookSamples;
    std::vector<Vec3> stopPoints;
    std::vector<std::string> stopNames;
    void build();  // 起点 S → ①陶壶 → ②青瓷瓶 → ③铜香炉 → 观察点 A
    void eval(float t, Vec3& eye, Vec3& look) const;
};

struct Scene {
    SceneState state;
    Route route;
    std::vector<std::unique_ptr<Mesh>> meshStore;
    std::vector<Texture> textures;
    std::vector<RenderObject> objects;
    int idxBlocker = -1, idxWall = -1, idxFloor = -1, idxPedestal = -1;

    Mesh* addMesh(std::unique_ptr<Mesh> m) {
        Mesh* p = m.get();
        meshStore.push_back(std::move(m));
        return p;
    }
    int findObject(const std::string& name) const {
        for (int i = 0; i < (int)objects.size(); ++i)
            if (objects[i].name == name) return i;
        return -1;
    }
    void setBlockerX(float x) {
        state.blockerX = clampf(x, 0.03f, 1.23f);
        syncTransforms();
    }
    void syncTransforms() {
        if (idxBlocker >= 0)
            objects[idxBlocker].model = matTranslate(Vec3(state.blockerX, state.blockerY, state.blockerZ));
    }
    void applyCamera() {
        Vec3 eye, look;
        route.eval(state.routeT, eye, look);
        look = orbitLook(eye, look, state.yaw, state.pitch);
        state.cam.eye = eye;
        state.cam.look = look;
    }
    void resetTour() {
        state.routeT = 0.0f;
        state.yaw = state.pitch = 0.0f;
        applyCamera();
    }
    void build();

private:
    // 鼠标环视：绕视线方向做 yaw/pitch 偏转
    static Vec3 orbitLook(const Vec3& eye, const Vec3& look, float yaw, float pitch) {
        Vec3 d = look - eye;
        float cy = std::cos(yaw), sy = std::sin(yaw);
        Vec3 rd(d.x * cy + d.z * sy, d.y, -d.x * sy + d.z * cy);
        float len = length(rd);
        Vec3 f = normalize(rd);
        Vec3 right = normalize(cross(f, Vec3(0, 1, 0)));
        Vec3 up = cross(right, f);
        return eye + normalize(f * std::cos(pitch) + up * std::sin(pitch)) * len;
    }
};

// ============================================================================
// 九、二维导航地图（邱诗雨）
// ============================================================================
struct NavMap {
    int panelX = 800, panelY = 0, panelW = 300, panelH = 600;
    int mapX = 822, mapY = 58, mapW = 256, mapH = 192;
    float zoom = 1.0f, panX = 0.0f, panY = 0.0f;
    std::vector<Vec2> stopScreen;
    std::vector<Vec2> exhibitScreen;

    Vec2 toScreen(float wx, float wz) const {
        float s = 32.0f * zoom;
        return Vec2(mapX + mapW * 0.5f + wx * s + panX, mapY + mapH * 0.5f + wz * s + panY);
    }
    Vec2 toScreen(const Vec3& w) const { return toScreen(w.x, w.z); }

    void fillRect(Framebuffer& fb, int x0, int y0, int x1, int y1, uint32_t c);
    void line(Framebuffer& fb, const Vec2& a, const Vec2& b, uint32_t c, int thick = 1);
    void circle(Framebuffer& fb, const Vec2& c, float r, uint32_t color, bool fill);
    void fillPolygon(Framebuffer& fb, const std::vector<Vec2>& pts, uint32_t color);
    void draw(Framebuffer& fb, const Scene& scene);

private:
    int cx0 = 0, cy0 = 0, cx1 = 0, cy1 = 0;
    void setClip(int x0, int y0, int x1, int y1) {
        cx0 = x0; cy0 = y0; cx1 = x1; cy1 = y1;
    }
    void plot(Framebuffer& fb, int x, int y, uint32_t c);
};

// ============================================================================
// 十、CPU 光追（陈丽雅）
// ============================================================================
struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed ? seed : 1u) {}
    uint32_t nextU() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    float next() { return (nextU() & 0xFFFFFF) / 16777216.0f; }
};

struct RayHit {
    float t = 0;
    Vec3 p, n;
    Vec2 uv;
    int mat = -1;
};

struct RayTraceScene {
    struct RTri {
        Vec3 p0, p1, p2;
        Vec3 n0, n1, n2;
        Vec2 t0, t1, t2;
        int mat = 0;
    };
    struct Node {
        Vec3 bmin, bmax;
        int left = -1, right = -1;
        int start = 0, count = 0;
    };
    std::vector<RTri> tris;
    std::vector<Material> mats;
    std::vector<Texture> textures;
    std::vector<Node> nodes;
    std::vector<int> order;
    Light light;
    Vec3 eye;
    int spp = 4;  // 2x2 分层采样

    void build(const std::vector<RenderObject>& objs, const std::vector<Texture>& texs, const Light& l);
    Texture render(int w, int h, const RenderCamera& cam, bool indirect, uint32_t seed);

private:
    void buildNode(int idx, int start, int count);
    bool intersect(const Vec3& ro, const Vec3& rd, float tmax, RayHit& hit) const;
    bool occluded(const Vec3& ro, const Vec3& rd, float dist) const;
    Vec3 sampleTex(int matId, const Vec2& uv) const;
    Vec3 direct(const Vec3& p, const Vec3& n, const Material& m, const Vec3& tex) const;
    Vec3 trace(const Vec3& ro, const Vec3& rd, bool indirect, Rng& rng) const;
};

// ============================================================================
// 十一、Win32 + GDI 窗口（邱诗雨）
// ============================================================================
struct InputState {
    bool key[256] = {};
    bool pressed[256] = {};
    int mouseX = 0, mouseY = 0;
    int wheel = 0;
    bool lbutton = false;
    void clearEdges() {
        std::memset(pressed, 0, sizeof(pressed));
        wheel = 0;
    }
};

class Canvas {
public:
    bool create(HINSTANCE hInst, const wchar_t* title, int w, int h);
    bool pump();
    void blit(const uint32_t* pixels) {
        if (m_bits && pixels) std::memcpy(m_bits, pixels, (size_t)m_w * m_h * 4);
    }
    void present() {
        HDC dc = GetDC(m_hwnd);
        BitBlt(dc, 0, 0, m_w, m_h, m_memDC, 0, 0, SRCCOPY);
        ReleaseDC(m_hwnd, dc);
    }
    void text(int x, int y, const std::wstring& s, uint32_t color, int px = 14, bool bold = false) {
        HFONT f = fontFor(px, bold);
        HGDIOBJ old = SelectObject(m_memDC, f);
        SetTextColor(m_memDC, RGB((color >> 16) & 255, (color >> 8) & 255, color & 255));
        TextOutW(m_memDC, x, y, s.c_str(), (int)s.size());
        SelectObject(m_memDC, old);
    }
    InputState& input() { return in; }
    void requestClose() { m_running = false; }
    int width() const { return m_w; }
    int height() const { return m_h; }

private:
    static LRESULT CALLBACK wndProc(HWND, UINT, WPARAM, LPARAM);
    HFONT fontFor(int px, bool bold) {
        for (auto& e : m_fonts)
            if (e.px == px && e.bold == bold) return e.f;
        HFONT f = CreateFontW(px, 0, 0, 0, bold ? FW_BOLD : FW_NORMAL, FALSE, FALSE, FALSE,
                              DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                              DEFAULT_PITCH, L"Microsoft YaHei");
        m_fonts.push_back({px, bold, f});
        return f;
    }
    static Canvas* s_instance;
    HWND m_hwnd = nullptr;
    HDC m_memDC = nullptr;
    HBITMAP m_bmp = nullptr;
    HGDIOBJ m_oldBmp = nullptr;
    void* m_bits = nullptr;
    int m_w = 0, m_h = 0;
    bool m_running = true;
    InputState in;
    struct FontEntry { int px; bool bold; HFONT f; };
    std::vector<FontEntry> m_fonts;
};

// ============================================================================
// 十二、应用层（邱诗雨：入口 / HUD / 日志 / 交互）
// ============================================================================
const int VIEW_W = 800, VIEW_H = 600;
const int UI_W = 1100, UI_H = 600;

std::wstring u82w(const char* s);                    // UTF-8 → UTF-16（运行时转换）
std::wstring wfmtU8(const char* fmt, ...);           // UTF-8 格式串 + 宽字符参数
void fillUi(Framebuffer& ui, int x0, int y0, int x1, int y1, uint32_t c);
bool saveBMP(const char* path, const uint32_t* px, int w, int h);

struct App {
    Scene scene;
    Renderer renderer;
    NavMap nav;
    Framebuffer ui;
    Canvas* win = nullptr;
    bool showHelp = true;
    bool hasRT = false;
    bool logRequested = false;
    int mover = 0;  // 0=光源 1=挡光板
    Texture rtImage;
    float fps = 60.0f;
    int prevMouseX = -1, prevMouseY = -1;
    bool prevLButton = false;

    void init();
    void syncRenderer();
    void renderRaytrace();
    void compose();
    void logSamples();
    void drawHud();
    void handleMouse();
    void handleInput(float dt);

// ============================================================
// 邱诗雨补充：`App` 的成员函数声明
// ============================================================
    // 把一次采样结果追加写入 logs 目录下的 CSV 日志文件。
    void writeLogFile(const PixelLog& log);

    // 把当前相机、光源、挡光板、渲染参数保存到文本文件。
    void saveSceneState();

    // 保存当前实验编号，供日志文件记录。
    int expMode = 0;

//补充结束
// ============================================================

};

int runShot(const std::string& path, bool ray, bool depth, int shading, float blockerX, bool indirect,
            bool logs, float routeT);
int runMain(int argc, char** argv);

}  // namespace mg
