/**
 * GeometryClip.cpp —— 徐晓婕：几何与裁剪管线
 *
 * 负责内容：
 *   1) 三次均匀 B 样条求值（路线控制点、自由曲面展台控制网）
 *   2) 过程几何：旋转体、圆环弧、圆管、三件展品、B 样条展台、四边形、长方体
 *   3) 视景体裁剪：Sutherland–Hodgman 六面裁剪 + 透视除法与视口变换
 *
 * 输入：世界空间顶点 / 模型矩阵 / 相机视投影矩阵 / 视口尺寸
 * 输出：裁剪后的多边形顶点（ClipVertex）、屏幕空间顶点（ScreenVertex）
 */

#include "Common.h"

namespace mg {

// ---------------------------------------------------------------------------
// 三次均匀 B 样条（端点钳制，过首末控制点）
// 输入：控制点序列 P、参数 t∈[0,1]
// 输出：曲线上对应点
// ---------------------------------------------------------------------------
Vec3 bsplinePoint(const std::vector<Vec3>& P, float t) {
    const int p = 3;
    const int n = (int)P.size() - 1;
    if (n <= 0) return P.empty() ? Vec3() : P[0];
    if (n < p) {
        float u = clampf(t, 0.0f, 1.0f) * n;
        int i = std::min((int)u, n - 1);
        return P[i] * (1.0f - (u - i)) + P[i + 1] * (u - i);
    }
    const int m = n + p + 1;
    std::vector<float> U(m + 1, 0.0f);
    for (int i = 0; i <= p; ++i) U[i] = 0.0f;
    for (int i = m - p; i <= m; ++i) U[i] = 1.0f;
    for (int i = p + 1; i <= m - p - 1; ++i) U[i] = float(i - p) / float(n - p + 1);
    float tt = clampf(t, 0.0f, 1.0f);
    int k = p;
    for (int i = p; i <= n; ++i)
        if (tt >= U[i]) k = i;
    Vec3 d[4];
    for (int j = 0; j <= p; ++j) d[j] = P[k - p + j];
    for (int r = 1; r <= p; ++r)
        for (int j = p; j >= r; --j) {
            float den = U[j + 1 + k - r] - U[j + k - p];
            float a = (den > 1e-9f) ? (tt - U[j + k - p]) / den : 0.0f;
            d[j] = d[j - 1] * (1.0f - a) + d[j] * a;
        }
    return d[p];
}

// ---------------------------------------------------------------------------
// 过程几何（输入：母线/参数；输出：写入 VBuf 的顶点与索引）
// ---------------------------------------------------------------------------
namespace geo {

// 旋转体：二维母线 (r,y) 绕 Y 轴旋转
void revolve(VBuf& b, const std::vector<Vec2>& prof, int seg, bool capBottom, bool capTop) {
    int n = (int)prof.size();
    std::vector<std::vector<uint32_t>> rings(n);
    for (int j = 0; j < n; ++j) {
        float r0 = prof[std::max(j - 1, 0)].x, y0 = prof[std::max(j - 1, 0)].y;
        float r1 = prof[std::min(j + 1, n - 1)].x, y1 = prof[std::min(j + 1, n - 1)].y;
        float dr = r1 - r0, dy = y1 - y0;
        Vec3 rad = normalize(Vec3(dy, -dr, 0));
        if (length(Vec3(dy, -dr, 0)) < 1e-8f) rad = Vec3(1, 0, 0);
        rings[j].resize(seg + 1);
        for (int i = 0; i <= seg; ++i) {
            float a = 2.0f * PI_F * i / seg;
            float ca = std::cos(a), sa = std::sin(a);
            rings[j][i] = b.add(Vec3(prof[j].x * ca, prof[j].y, prof[j].x * sa),
                                Vec3(rad.x * ca, rad.y, rad.x * sa),
                                Vec2((float)i / seg, (float)j / (n - 1)));
        }
    }
    for (int j = 0; j < n - 1; ++j)
        for (int i = 0; i < seg; ++i)
            b.quad(rings[j][i], rings[j + 1][i], rings[j + 1][i + 1], rings[j][i + 1]);
    if (capBottom && prof[0].x > 1e-5f) {
        uint32_t c = b.add(Vec3(0, prof[0].y, 0), Vec3(0, -1, 0), Vec2(0.5f, 0));
        std::vector<uint32_t> ring(seg + 1);
        for (int i = 0; i <= seg; ++i) {
            float a = 2.0f * PI_F * i / seg;
            ring[i] = b.add(Vec3(prof[0].x * std::cos(a), prof[0].y, prof[0].x * std::sin(a)),
                            Vec3(0, -1, 0), Vec2((float)i / seg, 0));
        }
        for (int i = 0; i < seg; ++i) b.tri(c, ring[i], ring[i + 1]);
    }
    if (capTop && prof[n - 1].x > 1e-5f) {
        uint32_t c = b.add(Vec3(0, prof[n - 1].y, 0), Vec3(0, 1, 0), Vec2(0.5f, 1));
        std::vector<uint32_t> ring(seg + 1);
        for (int i = 0; i <= seg; ++i) {
            float a = 2.0f * PI_F * i / seg;
            ring[i] = b.add(Vec3(prof[n - 1].x * std::cos(a), prof[n - 1].y, prof[n - 1].x * std::sin(a)),
                            Vec3(0, 1, 0), Vec2((float)i / seg, 1));
        }
        for (int i = 0; i < seg; ++i) b.tri(c, ring[i + 1], ring[i]);
    }
}

// 圆环弧（提梁、耳）
void torusArc(VBuf& b, const Vec3& center, float R, float r, float a0, float a1, int su, int sv) {
    std::vector<std::vector<uint32_t>> g(su + 1);
    for (int i = 0; i <= su; ++i) {
        float a = lerpf(a0, a1, (float)i / su);
        g[i].resize(sv + 1);
        for (int j = 0; j <= sv; ++j) {
            float bb = 2.0f * PI_F * j / sv;
            float ca = std::cos(a), sa = std::sin(a), cb = std::cos(bb), sb = std::sin(bb);
            g[i][j] = b.add(Vec3(center.x + (R + r * cb) * ca, center.y + (R + r * cb) * sa, center.z + r * sb),
                            Vec3(cb * ca, cb * sa, sb), Vec2((float)i / su, (float)j / sv));
        }
    }
    for (int i = 0; i < su; ++i)
        for (int j = 0; j < sv; ++j) b.quad(g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]);
}

// 圆管（壶嘴、炉足）
void tube(VBuf& b, const Vec3& p0, const Vec3& p1, float r0, float r1, int seg) {
    Vec3 w = normalize(p1 - p0);
    Vec3 helper = std::fabs(w.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    Vec3 u = normalize(cross(w, helper));
    Vec3 v = cross(w, u);
    if (seg > 64) seg = 64;
    uint32_t ring[2][65];
    for (int k = 0; k < 2; ++k) {
        Vec3 c = k ? p1 : p0;
        float r = k ? r1 : r0;
        for (int i = 0; i <= seg; ++i) {
            float a = 2.0f * PI_F * i / seg;
            Vec3 d = u * std::cos(a) + v * std::sin(a);
            ring[k][i] = b.add(c + d * r, d, Vec2((float)i / seg, (float)k));
        }
    }
    for (int i = 0; i < seg; ++i) b.quad(ring[0][i], ring[0][i + 1], ring[1][i + 1], ring[1][i]);
}

}  // namespace geo

// ---------------------------------------------------------------------------
// 程序化兜底展品（输入：无；输出：展品网格）
// ---------------------------------------------------------------------------
Mesh makeVaseMesh() {
    geo::VBuf b;
    std::vector<Vec2> prof = {{0.060f, 0.000f}, {0.090f, 0.015f}, {0.125f, 0.070f}, {0.153f, 0.150f},
                              {0.162f, 0.225f}, {0.155f, 0.295f}, {0.132f, 0.360f}, {0.098f, 0.415f},
                              {0.072f, 0.455f}, {0.058f, 0.495f}, {0.060f, 0.540f}, {0.075f, 0.575f},
                              {0.092f, 0.600f}, {0.100f, 0.615f}, {0.088f, 0.618f}, {0.072f, 0.600f},
                              {0.064f, 0.570f}};
    geo::revolve(b, prof, 64, true, false);
    Mesh m;
    b.moveTo(m, "procedural:vase");
    return m;
}

Mesh makePotMesh() {
    geo::VBuf b;
    std::vector<Vec2> prof = {{0.070f, 0.000f}, {0.100f, 0.020f}, {0.138f, 0.070f}, {0.165f, 0.140f},
                              {0.172f, 0.210f}, {0.162f, 0.280f}, {0.140f, 0.345f}, {0.108f, 0.400f},
                              {0.085f, 0.435f}, {0.080f, 0.465f}, {0.092f, 0.478f}, {0.078f, 0.482f},
                              {0.066f, 0.462f}, {0.062f, 0.430f}};
    geo::revolve(b, prof, 56, true, false);
    geo::torusArc(b, Vec3(0.170f, 0.315f, 0), 0.105f, 0.020f, -1.55f, 1.55f, 24, 10);
    geo::tube(b, Vec3(0.150f, 0.285f, 0), Vec3(0.330f, 0.400f, 0), 0.042f, 0.026f, 20);
    Mesh m;
    b.moveTo(m, "procedural:pot");
    return m;
}

Mesh makeCenserMesh() {
    geo::VBuf b;
    std::vector<Vec2> prof = {{0.085f, 0.075f}, {0.120f, 0.082f}, {0.158f, 0.105f}, {0.180f, 0.150f},
                              {0.186f, 0.200f}, {0.176f, 0.240f}, {0.158f, 0.262f}, {0.170f, 0.272f},
                              {0.150f, 0.276f}, {0.132f, 0.250f}, {0.128f, 0.210f}};
    geo::revolve(b, prof, 56, true, false);
    for (int k = 0; k < 3; ++k) {
        float a = radians(90.0f + 120.0f * k);
        geo::tube(b, Vec3(0.115f * std::cos(a), 0.095f, 0.115f * std::sin(a)),
                  Vec3(0.150f * std::cos(a), 0.0f, 0.150f * std::sin(a)), 0.030f, 0.018f, 14);
    }
    for (int s = -1; s <= 1; s += 2)
        geo::torusArc(b, Vec3(0.150f * s, 0.262f, 0), 0.048f, 0.014f, 0.0f, PI_F, 18, 8);
    Mesh m;
    b.moveTo(m, "procedural:censer");
    return m;
}

// B 样条自由曲面展台：5×4 控制网，默认 24×16 采样，外廓 3.0×1.3，面高 0.9
Mesh makePedestalMesh(int nu, int nv, float sx, float sz, float h) {
    nu = std::max(nu, 4);
    nv = std::max(nv, 4);
    Vec3 cp[5][4];
    for (int i = 0; i < 5; ++i)
        for (int j = 0; j < 4; ++j) {
            float u = i / 4.0f, v = j / 3.0f;
            float zx = (2 * v - 1), xx = (2 * u - 1);
            cp[i][j] = Vec3((-0.5f + u) * sx, h - 0.10f * zx * zx - 0.02f * xx * xx * xx * xx,
                            (-0.5f + v) * sz);
        }
    std::vector<std::vector<Vec3>> grid(nu, std::vector<Vec3>(nv));
    for (int a = 0; a < nu; ++a) {
        float u = (float)a / (nu - 1);
        std::vector<Vec3> alongV(4);
        for (int j = 0; j < 4; ++j) {
            std::vector<Vec3> col(5);
            for (int i = 0; i < 5; ++i) col[i] = cp[i][j];
            alongV[j] = bsplinePoint(col, u);
        }
        for (int b = 0; b < nv; ++b) grid[a][b] = bsplinePoint(alongV, (float)b / (nv - 1));
    }
    geo::VBuf vb;
    auto normalAt = [&](int a, int b) {
        Vec3 du = grid[std::min(a + 1, nu - 1)][b] - grid[std::max(a - 1, 0)][b];
        Vec3 dv = grid[a][std::min(b + 1, nv - 1)] - grid[a][std::max(b - 1, 0)];
        Vec3 n = normalize(cross(dv, du));
        return length(n) < 0.1f ? Vec3(0, 1, 0) : n;
    };
    std::vector<std::vector<uint32_t>> id(nu, std::vector<uint32_t>(nv));
    for (int a = 0; a < nu; ++a)
        for (int b = 0; b < nv; ++b)
            id[a][b] = vb.add(grid[a][b], normalAt(a, b), Vec2(grid[a][b].x, grid[a][b].z));
    for (int a = 0; a + 1 < nu; ++a)
        for (int b = 0; b + 1 < nv; ++b)
            vb.quad(id[a][b], id[a][b + 1], id[a + 1][b + 1], id[a + 1][b]);
    // 侧裙：沿边界下延至地面
    std::vector<Vec3> loop;
    std::vector<Vec2> loopUV;
    float per = 0;
    auto pushLoop = [&](const Vec3& p) { loop.push_back(p); loopUV.push_back(Vec2(per += 0.05f, 0)); };
    for (int a = 0; a < nu; ++a) pushLoop(grid[a][0]);
    for (int b = 1; b < nv; ++b) pushLoop(grid[nu - 1][b]);
    for (int a = nu - 2; a >= 0; --a) pushLoop(grid[a][nv - 1]);
    for (int b = nv - 2; b >= 1; --b) pushLoop(grid[0][b]);
    for (size_t i = 0; i < loop.size(); ++i) {
        size_t k = (i + 1) % loop.size();
        Vec3 p0 = loop[i], p1 = loop[k];
        Vec3 b0(p0.x, 0.0f, p0.z), b1(p1.x, 0.0f, p1.z);
        Vec3 nrm = normalize(cross(p1 - p0, b0 - p0));
        Vec3 outward(p0.x, 0, p0.z);
        if (dot(nrm, outward) < 0) nrm = nrm * -1.0f;
        uint32_t i0 = vb.add(p0, nrm, Vec2(loopUV[i].x, p0.y));
        uint32_t i1 = vb.add(p1, nrm, Vec2(loopUV[k].x, p1.y));
        uint32_t i2 = vb.add(b1, nrm, Vec2(loopUV[k].x, 0));
        uint32_t i3 = vb.add(b0, nrm, Vec2(loopUV[i].x, 0));
        if (dot(cross(p1 - p0, b0 - p0), outward) >= 0)
            vb.quad(i0, i1, i2, i3);
        else
            vb.quad(i0, i3, i2, i1);
    }
    Mesh m;
    vb.moveTo(m, "pedestal:bspline");
    return m;
}

// 通用四边形（接影墙、地面）
Mesh makeQuadMesh(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
                  const Vec2& t0, const Vec2& t1, const Vec2& t2, const Vec2& t3, const Vec3& normal) {
    Mesh m;
    m.name = "quad";
    m.vertices = {{p0, normal, t0}, {p1, normal, t1}, {p2, normal, t2}, {p3, normal, t3}};
    m.indices = {0, 1, 2, 0, 2, 3};
    m.computeBounds();
    return m;
}

// 长方体（挡光板）
Mesh makeBoxMesh(const Vec3& half) {
    Mesh m;
    m.name = "box";
    Vec3 c[8] = {{-half.x, -half.y, -half.z}, {half.x, -half.y, -half.z}, {half.x, half.y, -half.z},
                 {-half.x, half.y, -half.z}, {-half.x, -half.y, half.z}, {half.x, -half.y, half.z},
                 {half.x, half.y, half.z}, {-half.x, half.y, half.z}};
    struct Face { int a, b, c, d; Vec3 n; };
    Face faces[6] = {{4, 5, 6, 7, Vec3(0, 0, 1)},  {0, 3, 2, 1, Vec3(0, 0, -1)},
                     {3, 2, 6, 7, Vec3(0, 1, 0)},  {0, 1, 5, 4, Vec3(0, -1, 0)},
                     {1, 2, 6, 5, Vec3(1, 0, 0)},  {0, 3, 7, 4, Vec3(-1, 0, 0)}};
    for (auto& fc : faces) {
        uint32_t base = (uint32_t)m.vertices.size();
        m.vertices.push_back({c[fc.a], fc.n, Vec2(0, 0)});
        m.vertices.push_back({c[fc.b], fc.n, Vec2(1, 0)});
        m.vertices.push_back({c[fc.c], fc.n, Vec2(1, 1)});
        m.vertices.push_back({c[fc.d], fc.n, Vec2(0, 1)});
        m.indices.push_back(base); m.indices.push_back(base + 1); m.indices.push_back(base + 2);
        m.indices.push_back(base); m.indices.push_back(base + 2); m.indices.push_back(base + 3);
    }
    m.computeBounds();
    return m;
}

// ---------------------------------------------------------------------------
// 视景体裁剪与视口变换
// 输入：裁剪空间三角形（3 个 ClipVertex）、视口矩形
// 输出：裁剪后多边形（≤7 个顶点）/ 屏幕空间顶点
// ---------------------------------------------------------------------------
namespace {

// 视锥六面的有符号距离：>=0 表示在内侧
inline float planeDist(const Vec4& p, int plane) {
    switch (plane) {
        case 0: return p.x + p.w;   // 左
        case 1: return p.w - p.x;   // 右
        case 2: return p.y + p.w;   // 下
        case 3: return p.w - p.y;   // 上
        case 4: return p.z + p.w;   // 近
        default: return p.w - p.z;  // 远
    }
}

inline ClipVertex mixv(const ClipVertex& a, const ClipVertex& b, float t) {
    ClipVertex r;
    r.clip = Vec4(lerpf(a.clip.x, b.clip.x, t), lerpf(a.clip.y, b.clip.y, t),
                  lerpf(a.clip.z, b.clip.z, t), lerpf(a.clip.w, b.clip.w, t));
    r.world = a.world * (1 - t) + b.world * t;
    r.normal = a.normal * (1 - t) + b.normal * t;
    r.uv = Vec2(lerpf(a.uv.x, b.uv.x, t), lerpf(a.uv.y, b.uv.y, t));
    r.color = a.color * (1 - t) + b.color * t;
    return r;
}

}  // namespace

// Sutherland–Hodgman：6 个视锥面裁剪，返回顶点数（<=7）
int clipTriangle(const ClipVertex in[3], ClipVertex out[7]) {
    ClipVertex bufA[16], bufB[16];
    int n = 3;
    for (int i = 0; i < 3; ++i) bufA[i] = in[i];
    for (int plane = 0; plane < 6; ++plane) {
        int m = 0;
        for (int i = 0; i < n && m < 15; ++i) {
            const ClipVertex& cur = bufA[i];
            const ClipVertex& nxt = bufA[(i + 1) % n];
            float d0 = planeDist(cur.clip, plane);
            float d1 = planeDist(nxt.clip, plane);
            bool in0 = d0 >= 0.0f, in1 = d1 >= 0.0f;
            if (in0) bufB[m++] = cur;
            if (in0 != in1) {
                float t = d0 / (d0 - d1);
                bufB[m++] = mixv(cur, nxt, clampf(t, 0.0f, 1.0f));
            }
        }
        n = m;
        for (int i = 0; i < n; ++i) bufA[i] = bufB[i];
        if (n < 3) return 0;
    }
    for (int i = 0; i < n && i < 7; ++i) out[i] = bufA[i];
    return n > 7 ? 7 : n;
}

// 透视除法 + 视口映射（原点左上，y 向下）
ScreenVertex toScreen(const ClipVertex& v, int vx, int vy, int vw, int vh) {
    ScreenVertex s;
    float invW = v.clip.w != 0.0f ? 1.0f / v.clip.w : 0.0f;
    float ndcX = v.clip.x * invW, ndcY = v.clip.y * invW, ndcZ = v.clip.z * invW;
    s.x = vx + (ndcX * 0.5f + 0.5f) * (float)vw;
    s.y = vy + (0.5f - ndcY * 0.5f) * (float)vh;
    s.z = ndcZ * 0.5f + 0.5f;
    s.invW = invW;
    s.world = v.world;
    s.normal = v.normal;
    s.uv = v.uv;
    s.color = v.color;
    return s;
}

}  // namespace mg
