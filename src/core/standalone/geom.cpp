// geom.cpp —— 几何与裁剪管线实现（成员：徐）
#include "geom.h"

#include <algorithm>
#include <cstdio>
#include <iomanip>
#include <limits>

namespace exhibit {

// ---------------------------------------------------------------- 矩阵
Mat4 MatMul(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = s;
        }
    }
    return r;
}

Vec4 MatMulVec(const Mat4& a, const Vec4& v) {
    return Vec4(a.m[0] * v.x + a.m[4] * v.y + a.m[8] * v.z + a.m[12] * v.w,
                a.m[1] * v.x + a.m[5] * v.y + a.m[9] * v.z + a.m[13] * v.w,
                a.m[2] * v.x + a.m[6] * v.y + a.m[10] * v.z + a.m[14] * v.w,
                a.m[3] * v.x + a.m[7] * v.y + a.m[11] * v.z + a.m[15] * v.w);
}

Vec3 TransformPoint(const Mat4& a, const Vec3& p) {
    Vec4 h = MatMulVec(a, Vec4(p.x, p.y, p.z, 1.0f));
    if (std::fabs(h.w) > 1e-8f && std::fabs(h.w - 1.0f) > 1e-6f) {
        return Vec3(h.x / h.w, h.y / h.w, h.z / h.w);
    }
    return Vec3(h.x, h.y, h.z);
}

Vec3 TransformDir(const Mat4& a, const Vec3& d) {
    Vec4 h = MatMulVec(a, Vec4(d.x, d.y, d.z, 0.0f));
    return Vec3(h.x, h.y, h.z);
}

Mat4 MatTranslate(const Vec3& t) {
    Mat4 r;
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

Mat4 MatScale(const Vec3& s) {
    Mat4 r;
    r.m[0] = s.x;
    r.m[5] = s.y;
    r.m[10] = s.z;
    return r;
}

Mat4 MatRotateY(float deg) {
    float a = deg * 3.14159265358979f / 180.0f;
    float c = std::cos(a), s = std::sin(a);
    Mat4 r;
    r.m[0] = c;  r.m[2] = s;
    r.m[8] = -s; r.m[10] = c;
    return r;
}

// ---------------------------------------------------------------- 相机
bool CameraBasis(const Camera& cam, Vec3& fwd, Vec3& right, Vec3& upv) {
    fwd = cam.look - cam.eye;
    if (Length(fwd) < 1e-6f) return false;
    fwd = Normalize(fwd);
    right = Cross(fwd, cam.up);
    if (Length(right) < 1e-6f) return false;
    right = Normalize(right);
    upv = Cross(right, fwd);
    return true;
}

Mat4 CameraViewMatrix(const Camera& cam) {
    Vec3 f, r, u;
    Mat4 m;
    if (!CameraBasis(cam, f, r, u)) return m;
    m.m[0] = r.x; m.m[4] = r.y; m.m[8] = r.z;
    m.m[1] = u.x; m.m[5] = u.y; m.m[9] = u.z;
    m.m[2] = -f.x; m.m[6] = -f.y; m.m[10] = -f.z;
    m.m[12] = -Dot(r, cam.eye);
    m.m[13] = -Dot(u, cam.eye);
    m.m[14] = Dot(f, cam.eye);
    return m;
}

Mat4 CameraProjMatrix(const Camera& cam) {
    // 只用于 CPU 光追那一侧的射线生成，光栅化流程走的是下面的相机空间裁剪
    Mat4 m;
    float t = std::tan(cam.fovDeg * 0.5f * 3.14159265358979f / 180.0f);
    float n = cam.nearZ, f = cam.farZ;
    m.m[0] = 1.0f / (t * cam.aspect);
    m.m[5] = 1.0f / t;
    m.m[10] = -(f + n) / (f - n);
    m.m[11] = -1.0f;
    m.m[14] = -2.0f * f * n / (f - n);
    m.m[15] = 0.0f;
    return m;
}

// ---------------------------------------------------------------- 视锥
namespace {

struct Plane {
    Vec3 n;
    float d = 0.0f;
};

inline float PlaneDist(const Plane& p, const Vec3& v) { return Dot(p.n, v) + p.d; }

// 相机坐标系下的 6 个裁剪面，内部为正
void BuildCullPlanes(const Camera& cam, Plane planes[6]) {
    float tanHalf = std::tan(cam.fovDeg * 0.5f * 3.14159265358979f / 180.0f);
    float tx = tanHalf * cam.aspect;
    planes[0] = {Vec3(0.0f, 0.0f, -1.0f), -cam.nearZ};              // 近裁剪面 z <= -near
    planes[1] = {Vec3(0.0f, 0.0f, 1.0f), cam.farZ};                 // 远裁剪面 z >= -far
    planes[2] = {Vec3(-1.0f, 0.0f, -tx), 0.0f};                     // 右
    planes[3] = {Vec3(1.0f, 0.0f, -tx), 0.0f};                      // 左
    planes[4] = {Vec3(0.0f, -1.0f, -tanHalf), 0.0f};                // 上
    planes[5] = {Vec3(0.0f, 1.0f, -tanHalf), 0.0f};                 // 下
}

// 摄像机背后（z >= 0）不参与背面判定
bool IsBackFacing(const Vec3& a, const Vec3& b, const Vec3& c) {
    if (a.z > -1e-4f || b.z > -1e-4f || c.z > -1e-4f) return false;
    float ax = a.x / -a.z, ay = a.y / -a.z;
    float bx = b.x / -b.z, by = b.y / -b.z;
    float cx = c.x / -c.z, cy = c.y / -c.z;
    float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    return area <= 0.0f;   // 标准：正视（逆时针）为正
}

// Sutherland–Hodgman：单个裁剪面，位置/法线/UV 一起按 t 线性插值
bool ClipAgainstPlane(const std::vector<CamVertex>& in, const Plane& pl, std::vector<CamVertex>& out) {
    out.clear();
    bool cut = false;
    const size_t n = in.size();
    if (n == 0) return false;
    for (size_t i = 0; i < n; ++i) {
        const CamVertex& cur = in[i];
        const CamVertex& nxt = in[(i + 1) % n];
        float dc = PlaneDist(pl, cur.pos);
        float dn = PlaneDist(pl, nxt.pos);
        bool cin = dc >= 0.0f;
        bool nin = dn >= 0.0f;
        if (cin) out.push_back(cur);
        if (cin != nin) {
            cut = true;
            float t = dc / (dc - dn);
            CamVertex v;
            v.pos = Lerp(cur.pos, nxt.pos, t);
            v.normal = Normalize(Lerp(cur.normal, nxt.normal, t));
            v.uv = Lerp(cur.uv, nxt.uv, t);
            v.depth = -v.pos.z;
            out.push_back(v);
        }
    }
    return cut;
}

}  // namespace

const char* ClipCodeName(ClipCode code) {
    switch (code) {
        case CLIP_KEPT: return "keep";
        case CLIP_CUT: return "cut";
        case CLIP_CULLED: return "culled";
        case CLIP_OUTSIDE: return "outside";
    }
    return "?";
}

// ---------------------------------------------------------------- 裁剪
ClipCode ClipTriangle(const Tri& tri, const Mat4& model, const Camera& cam,
                      std::vector<ClipTri>& out, bool cullBackface) {
    const Mat4 view = CameraViewMatrix(cam);

    CamVertex cv[3];
    for (int i = 0; i < 3; ++i) {
        Vec3 wp = TransformPoint(model, tri.v[i].pos);
        cv[i].pos = TransformPoint(view, wp);
        cv[i].normal = Normalize(TransformDir(view, TransformDir(model, tri.v[i].normal)));
        cv[i].uv = tri.v[i].uv;
        cv[i].depth = -cv[i].pos.z;
    }

    if (cullBackface && IsBackFacing(cv[0].pos, cv[1].pos, cv[2].pos)) return CLIP_CULLED;

    Plane planes[6];
    BuildCullPlanes(cam, planes);

    // 整块落在某一个裁剪面外侧 → 直接丢弃
    for (int p = 0; p < 6; ++p) {
        bool outside = PlaneDist(planes[p], cv[0].pos) < 0.0f &&
                       PlaneDist(planes[p], cv[1].pos) < 0.0f &&
                       PlaneDist(planes[p], cv[2].pos) < 0.0f;
        if (outside) return CLIP_OUTSIDE;
    }

    std::vector<CamVertex> poly(cv, cv + 3);
    std::vector<CamVertex> tmp;
    bool cut = false;
    for (int p = 0; p < 6; ++p) {
        if (ClipAgainstPlane(poly, planes[p], tmp)) cut = true;
        poly.swap(tmp);
        if (poly.size() < 3) return CLIP_OUTSIDE;
    }

    for (size_t i = 1; i + 1 < poly.size(); ++i) {
        ClipTri t;
        t.v[0] = poly[0];
        t.v[1] = poly[i];
        t.v[2] = poly[i + 1];
        t.objId = tri.objId;
        t.srcIndex = tri.srcIndex;
        out.push_back(t);
    }
    return cut ? CLIP_CUT : CLIP_KEPT;
}

ClipResult ClipMesh(const Mesh& mesh, const Mat4& model, const Camera& cam, bool cullBackface) {
    ClipResult res;
    for (const Tri& tri : mesh.tris) {
        ++res.stats.inTris;
        switch (ClipTriangle(tri, model, cam, res.tris, cullBackface)) {
            case CLIP_KEPT: ++res.stats.keptWhole; break;
            case CLIP_CUT: ++res.stats.clipped; break;
            case CLIP_CULLED: ++res.stats.culled; break;
            case CLIP_OUTSIDE: ++res.stats.dropped; break;
        }
    }
    res.stats.outTris = static_cast<int>(res.tris.size());
    return res;
}

Vec2 ProjectToPixel(const CamVertex& cv, const Camera& cam, int fbW, int fbH) {
    float tanHalf = std::tan(cam.fovDeg * 0.5f * 3.14159265358979f / 180.0f);
    float z = (cv.pos.z < -1e-4f) ? -cv.pos.z : 1e-4f;
    float ndcX = (cv.pos.x / z) / (tanHalf * cam.aspect);
    float ndcY = (cv.pos.y / z) / tanHalf;
    return Vec2((ndcX + 1.0f) * 0.5f * fbW, (1.0f - ndcY) * 0.5f * fbH);
}

// ---------------------------------------------------------------- 日志
void WriteClipLog(std::ostream& os, const ClipLogLine& line) {
    os << "[" << line.screen << "] " << line.obj
       << "  cameraDepth=" << std::fixed << std::setprecision(2) << line.cameraDepth;
    if (line.t >= 0.0f) os << "  t=" << std::setprecision(3) << line.t;
    os << "  uv=(" << std::setprecision(3) << line.uv.x << ", " << line.uv.y << ")"
       << "  " << ClipCodeName(line.code);
    if (!line.note.empty()) os << "  " << line.note;
    os << "\n";
}

// ---------------------------------------------------------------- B 样条
namespace {

void ClampedKnots(int n, int p, std::vector<float>& knots) {
    const int count = n + p + 1;
    knots.assign(count, 0.0f);
    for (int i = 0; i < count; ++i) {
        if (i <= p) knots[i] = 0.0f;
        else if (i >= n) knots[i] = 1.0f;
        else knots[i] = static_cast<float>(i - p) / static_cast<float>(n - p);
    }
}

float Basis(int i, int p, float u, const std::vector<float>& k) {
    if (p == 0) {
        if (i + 1 >= static_cast<int>(k.size())) return 0.0f;
        if (u >= k[i] && u < k[i + 1]) return 1.0f;
        // 端点：u == 1 时归到最后一个非空区间
        if (u >= 1.0f && k[i] < 1.0f && k[i + 1] >= 1.0f) return 1.0f;
        return 0.0f;
    }
    float left = 0.0f, right = 0.0f;
    float d1 = k[i + p] - k[i];
    if (d1 > 1e-8f) left = (u - k[i]) / d1 * Basis(i, p - 1, u, k);
    float d2 = k[i + p + 1] - k[i + 1];
    if (d2 > 1e-8f) right = (k[i + p + 1] - u) / d2 * Basis(i + 1, p - 1, u, k);
    return left + right;
}

}  // namespace

Vec3 BSplineSurface::Eval(float u, float v) const {
    const int p = 3;
    u = std::min(std::max(u, 0.0f), 1.0f);
    v = std::min(std::max(v, 0.0f), 1.0f);
    std::vector<float> ku, kv;
    ClampedKnots(nu, p, ku);
    ClampedKnots(nv, p, kv);

    Vec3 sum;
    float wsum = 0.0f;
    for (int i = 0; i < nu; ++i) {
        float bu = Basis(i, p, u, ku);
        if (bu <= 0.0f) continue;
        for (int j = 0; j < nv; ++j) {
            float bv = Basis(j, p, v, kv);
            if (bv <= 0.0f) continue;
            float w = bu * bv;
            sum += ctrl[static_cast<size_t>(i) * nv + j] * w;
            wsum += w;
        }
    }
    if (wsum > 1e-6f) sum = sum * (1.0f / wsum);
    return sum;
}

Vec3 BSplineSurface::Normal(float u, float v) const {
    const float h = 1e-3f;
    float u0 = std::max(0.0f, u - h), u1 = std::min(1.0f, u + h);
    float v0 = std::max(0.0f, v - h), v1 = std::min(1.0f, v + h);
    Vec3 du = Eval(u1, v) - Eval(u0, v);
    Vec3 dv = Eval(u, v1) - Eval(u, v0);
    Vec3 n = Cross(du, dv);
    if (Length(n) < 1e-8f) return Vec3(0.0f, 1.0f, 0.0f);
    n = Normalize(n);
    if (n.y < 0.0f) n = n * -1.0f;   // 保证朝上，便于后续光照
    return n;
}

Mesh TessellateSurface(const BSplineSurface& surf, int segU, int segV, int objId, const std::string& name) {
    Mesh mesh;
    mesh.objId = objId;
    mesh.name = name;

    std::vector<Vertex> grid(static_cast<size_t>(segU + 1) * (segV + 1));
    for (int i = 0; i <= segU; ++i) {
        float u = static_cast<float>(i) / segU;
        for (int j = 0; j <= segV; ++j) {
            float v = static_cast<float>(j) / segV;
            Vertex& vert = grid[static_cast<size_t>(i) * (segV + 1) + j];
            vert.pos = surf.Eval(u, v);
            vert.normal = surf.Normal(u, v);
            vert.uv = Vec2(u, v);
        }
    }

    int index = 0;
    for (int i = 0; i < segU; ++i) {
        for (int j = 0; j < segV; ++j) {
            const Vertex& a = grid[static_cast<size_t>(i) * (segV + 1) + j];
            const Vertex& b = grid[static_cast<size_t>(i + 1) * (segV + 1) + j];
            const Vertex& c = grid[static_cast<size_t>(i + 1) * (segV + 1) + j + 1];
            const Vertex& d = grid[static_cast<size_t>(i) * (segV + 1) + j + 1];

            Tri t1;
            t1.v[0] = a; t1.v[1] = b; t1.v[2] = c;
            t1.objId = objId; t1.srcIndex = index++;
            mesh.tris.push_back(t1);

            Tri t2;
            t2.v[0] = a; t2.v[1] = c; t2.v[2] = d;
            t2.objId = objId; t2.srcIndex = index++;
            mesh.tris.push_back(t2);
        }
    }
    return mesh;
}

BSplineSurface MakeExhibitStand() {
    // 中心 (0, 0.9, 0.2)，外廓 3.0 × 1.3，控制网 5 × 4，面高 0.9
    BSplineSurface s;
    s.nu = 5;
    s.nv = 4;
    s.ctrl.resize(static_cast<size_t>(s.nu) * s.nv);
    const float x0 = -1.5f, x1 = 1.5f;
    const float z0 = -0.45f, z1 = 0.85f;   // 0.2 ± 0.65
    const float pi = 3.14159265358979f;
    for (int i = 0; i < s.nu; ++i) {
        float fu = static_cast<float>(i) / (s.nu - 1);
        for (int j = 0; j < s.nv; ++j) {
            float fv = static_cast<float>(j) / (s.nv - 1);
            float x = x0 + (x1 - x0) * fu;
            float z = z0 + (z1 - z0) * fv;
            float y = 0.9f + 0.06f * std::sin(pi * fu) + 0.03f * std::cos(2.0f * pi * fv);
            s.ctrl[static_cast<size_t>(i) * s.nv + j] = Vec3(x, y, z);
        }
    }
    return s;
}

Mesh MakeFloor() {
    // 8 × 6 的地面，格子 0.8；x = -0.10 处留一条缝，供实验 1 使用
    std::vector<float> xs, zs;
    for (int k = 5; k >= 1; --k) xs.push_back(-0.10f - 0.8f * k);
    xs.push_back(-0.10f);
    for (int k = 1; k <= 5; ++k) xs.push_back(-0.10f + 0.8f * k);
    if (xs.front() > -4.0f) xs.insert(xs.begin(), -4.0f);
    if (xs.back() < 4.0f) xs.push_back(4.0f);
    for (int k = 0; k <= 7; ++k) {
        float z = 3.0f - 0.8f * k;
        if (z > -3.0f) zs.push_back(z);
    }
    zs.push_back(-3.0f);

    Mesh mesh;
    mesh.objId = 6;
    mesh.name = "floor";
    int index = 0;
    for (size_t i = 0; i + 1 < xs.size(); ++i) {
        for (size_t j = 0; j + 1 < zs.size(); ++j) {
            Vertex v[4];
            v[0].pos = Vec3(xs[i], 0.0f, zs[j]);
            v[1].pos = Vec3(xs[i + 1], 0.0f, zs[j]);
            v[2].pos = Vec3(xs[i + 1], 0.0f, zs[j + 1]);
            v[3].pos = Vec3(xs[i], 0.0f, zs[j + 1]);
            for (int k = 0; k < 4; ++k) {
                v[k].normal = Vec3(0.0f, 1.0f, 0.0f);
                v[k].uv = Vec2((v[k].pos.x + 4.0f) / 8.0f, (3.0f - v[k].pos.z) / 6.0f);  // 纹理 1
            }
            const int order[6] = {0, 1, 2, 0, 2, 3};
            for (int t = 0; t < 6; t += 3) {
                Tri tri;
                for (int k = 0; k < 3; ++k) tri.v[k] = v[order[t + k]];
                tri.objId = mesh.objId;
                tri.srcIndex = index++;
                mesh.tris.push_back(tri);
            }
        }
    }
    return mesh;
}

Mesh MakeClipTestPatch() {
    // 实验 1 的那块地面：左边界就是 e1–e2 这条格子缝
    Mesh mesh;
    mesh.objId = 6;
    mesh.name = "clip-test-patch";
    const float xa = -0.10f, xb = 0.70f;
    const float za = -1.85f, zb = -3.00f;
    Vertex v[4];
    v[0].pos = Vec3(xa, 0.0f, za);
    v[1].pos = Vec3(xb, 0.0f, za);
    v[2].pos = Vec3(xb, 0.0f, zb);
    v[3].pos = Vec3(xa, 0.0f, zb);
    for (int k = 0; k < 4; ++k) {
        v[k].normal = Vec3(0.0f, 1.0f, 0.0f);
        v[k].uv = Vec2((v[k].pos.x + 4.0f) / 8.0f, (3.0f - v[k].pos.z) / 6.0f);
    }
    const int order[6] = {0, 1, 2, 0, 2, 3};
    for (int t = 0; t < 6; t += 3) {
        Tri tri;
        for (int k = 0; k < 3; ++k) tri.v[k] = v[order[t + k]];
        tri.objId = mesh.objId;
        tri.srcIndex = t / 3;
        mesh.tris.push_back(tri);
    }
    return mesh;
}

}  // namespace exhibit
