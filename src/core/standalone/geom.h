// geom.h —— 几何与裁剪管线（成员：徐）
// 迷你三维展厅 PBL · 模块契约见 README
// 职责：模型/视图/投影变换、视锥裁剪（近裁剪面/远裁剪面/左右上下）、背面剔除、B 样条曲面求值
// 输出：相机坐标系下已裁剪的三角形（位置、法线、UV 均已插值），可直接交给光栅化
#pragma once

#include <cmath>
#include <iosfwd>
#include <string>
#include <vector>

namespace exhibit {

// ---------------------------------------------------------------- 向量
struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
};

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline Vec3 operator*(const Vec3& a, float s) { return Vec3(a.x * s, a.y * s, a.z * s); }
inline Vec3 operator*(float s, const Vec3& a) { return a * s; }
inline Vec3& operator+=(Vec3& a, const Vec3& b) { a.x += b.x; a.y += b.y; a.z += b.z; return a; }
inline float Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 Cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline float Length(const Vec3& a) { return std::sqrt(Dot(a, a)); }
inline Vec3 Normalize(const Vec3& a) {
    float l = Length(a);
    return (l > 1e-8f) ? a * (1.0f / l) : Vec3(0.0f, 1.0f, 0.0f);
}
inline Vec3 Lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
inline Vec2 Lerp(const Vec2& a, const Vec2& b, float t) { return Vec2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t); }

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 0.0f;
    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
};

// ---------------------------------------------------------------- 4x4 矩阵（列主序，与 OpenGL 一致）
struct Mat4 {
    float m[16];
    Mat4() { for (int i = 0; i < 16; ++i) m[i] = (i % 5 == 0) ? 1.0f : 0.0f; }
};

Mat4 MatMul(const Mat4& a, const Mat4& b);
Vec4 MatMulVec(const Mat4& a, const Vec4& v);
Vec3 TransformPoint(const Mat4& a, const Vec3& p);
Vec3 TransformDir(const Mat4& a, const Vec3& d);
Mat4 MatTranslate(const Vec3& t);
Mat4 MatScale(const Vec3& s);
Mat4 MatRotateY(float deg);

// ---------------------------------------------------------------- 相机
struct Camera {
    Vec3 eye{0.5f, 1.55f, -1.05f};
    Vec3 look{1.2f, 1.2f, -3.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    float fovDeg = 60.0f;
    float aspect = 4.0f / 3.0f;
    float nearZ = 0.8f;   // 近裁剪面
    float farZ = 30.0f;   // 远裁剪面
};

// 返回相机基向量；失败（视线与 up 平行）返回 false
bool CameraBasis(const Camera& cam, Vec3& fwd, Vec3& right, Vec3& upv);
Mat4 CameraViewMatrix(const Camera& cam);
Mat4 CameraProjMatrix(const Camera& cam);

// ---------------------------------------------------------------- 网格
struct Vertex {
    Vec3 pos;             // 世界坐标
    Vec3 normal{0.0f, 1.0f, 0.0f};
    Vec2 uv;
};

struct Tri {
    Vertex v[3];
    int objId = 0;
    int srcIndex = 0;     // 原始三角形序号，日志用
};

struct Mesh {
    std::vector<Tri> tris;
    int objId = 0;
    std::string name;
};

// 相机坐标系下的顶点：w = 相机深度（= -z）
struct CamVertex {
    Vec3 pos;
    Vec3 normal;
    Vec2 uv;
    float depth = 0.0f;
};

struct ClipTri {
    CamVertex v[3];
    int objId = 0;
    int srcIndex = 0;
};

struct ClipStats {
    int inTris = 0;       // 输入三角形
    int outTris = 0;      // 输出三角形
    int keptWhole = 0;    // 完全在视锥内，未裁剪
    int clipped = 0;      // 被裁剪后重新三角化
    int culled = 0;       // 背面剔除掉
    int dropped = 0;      // 整块落在视锥外
};

struct ClipResult {
    std::vector<ClipTri> tris;
    ClipStats stats;
};

enum ClipCode {
    CLIP_KEPT = 0,        // 完整保留
    CLIP_CUT = 1,         // 被裁剪，产生新顶点
    CLIP_CULLED = 2,      // 背面剔除
    CLIP_OUTSIDE = 3      // 完全在视锥外
};

const char* ClipCodeName(ClipCode code);

// ---------------------------------------------------------------- 主接口
// 单三角形裁剪：out 追加结果，返回减少原因码
ClipCode ClipTriangle(const Tri& tri, const Mat4& model, const Camera& cam,
                      std::vector<ClipTri>& out, bool cullBackface = true);

// 整网格裁剪（徐交付给陈的入口）
ClipResult ClipMesh(const Mesh& mesh, const Mat4& model, const Camera& cam, bool cullBackface = true);

// 相机坐标 → 像素坐标（徐给陈的投影约定，FB 原点左上）
Vec2 ProjectToPixel(const CamVertex& cv, const Camera& cam, int fbW, int fbH);

// ---------------------------------------------------------------- 实验 1 日志
struct ClipLogLine {
    std::string screen;   // 观察点，例如 "A′"
    std::string obj;      // 边/物体名，例如 "e1"
    float cameraDepth = 0.0f;
    float t = -1.0f;      // 裁剪参数，未裁剪记 -1
    Vec2 uv;
    ClipCode code = CLIP_KEPT;
    std::string note;
};

// 一行日志，字段名与计划书 3.1 统一
void WriteClipLog(std::ostream& os, const ClipLogLine& line);

// ---------------------------------------------------------------- B 样条曲面
struct BSplineSurface {
    std::vector<Vec3> ctrl;   // nu * nv，行优先：ctrl[i * nv + j]
    int nu = 0;
    int nv = 0;
    Vec3 Eval(float u, float v) const;
    Vec3 Normal(float u, float v) const;
};

// 3 次 clamped 均匀 B 样条：返回 24×16 采样的三角形网格
Mesh TessellateSurface(const BSplineSurface& surf, int segU, int segV, int objId, const std::string& name);

// 场景素材：波浪展台（3.0 × 1.3，面高 0.9）
BSplineSurface MakeExhibitStand();

// 场景素材：8 m × 6 m 棋盘地面（纹理 1，兼阴影接收面）
Mesh MakeFloor();

// 实验 1 用的那块地面：x ∈ [-0.10, 0.70]，z ∈ [-3.00, -1.85]，含 e1–e2 这条格子缝
Mesh MakeClipTestPatch();

}  // namespace exhibit
