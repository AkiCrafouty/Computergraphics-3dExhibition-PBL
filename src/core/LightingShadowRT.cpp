/**
 * LightingShadowRT.cpp —— 陈丽雅：光照、阴影与 CPU 光追
 *
 * 负责内容：
 *   1) Blinn-Phong 局部光照、光源深度图灰度可视化
 *   2) 阴影：光源视角投影、深度图采样、3×3 PCF 深度比较
 *   3) 纹理采样接口（双线性，见 Common.h）
 *   4) CPU 光追：射线-三角形求交（Möller–Trumbore）、BVH、直接光遮挡测试、一次漫反射回弹
 *
 * 输入：世界空间点/法线、材质、光源、阴影图、相机射线
 * 输出：着色颜色（Vec3）、可见度（0…1）、光追图像（Texture）
 */

#include "Common.h"

namespace mg {

// ---------------------------------------------------------------------------
// 阴影图：世界点 → 光源裁剪空间 → 纹理坐标与深度
// ---------------------------------------------------------------------------
bool ShadowMap::project(const Vec3& w, float& u, float& v, float& d) const {
    Vec4 c = viewProj.mul(Vec4(w, 1.0f));
    if (c.w <= 1e-6f) return false;
    float x = c.x / c.w, y = c.y / c.w, z = c.z / c.w;
    if (x < -1.0f || x > 1.0f || y < -1.0f || y > 1.0f || z < -1.0f || z > 1.0f) return false;
    u = (x * 0.5f + 0.5f) * size;
    v = (0.5f - y * 0.5f) * size;
    d = z * 0.5f + 0.5f;
    return true;
}

float ShadowMap::sampleDepth(int x, int y) const {
    x = x < 0 ? 0 : (x >= size ? size - 1 : x);
    y = y < 0 ? 0 : (y >= size ? size - 1 : y);
    return depth[(size_t)y * size + x];
}

// 3x3 PCF：返回可见度 0/…/1
float ShadowMap::visibility(const Vec3& world) const {
    float u, v, d;
    if (size <= 0 || !project(world, u, v, d)) return 1.0f;
    int cx = (int)u, cy = (int)v, lit = 0;
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
            if (d - bias <= sampleDepth(cx + dx, cy + dy)) ++lit;
    return lit / 9.0f;
}

// 光源视角：透视 fov=95°，near=0.5，far=10，看向展台中心
void computeLightMatrices(const Light& light, const Vec3& target, ShadowMap& sm) {
    sm.viewProj = matPerspective(radians(95.0f), 1.0f, 0.5f, 10.0f) *
                  matLookAt(light.pos, target, Vec3(0, 1, 0));
}

// 局部光照（Blinn-Phong）；shadow ∈ [0,1]
Vec3 shadePoint(const Light& light, const Material& mat, const Vec3& world, const Vec3& normal,
                const Vec3& eye, const Vec3& texColor, float shadow) {
    Vec3 N = normalize(normal);
    Vec3 toLight = light.pos - world;
    float dist = length(toLight);
    Vec3 L = dist > 1e-6f ? toLight / dist : Vec3(0, 1, 0);
    Vec3 V = normalize(eye - world);
    Vec3 H = normalize(L + V);
    float att = light.intensity / (1.0f + 0.10f * dist + 0.035f * dist * dist);
    float ndl = std::max(0.0f, dot(N, L));
    float spec = std::pow(std::max(0.0f, dot(N, H)), mat.shininess) * mat.specStrength;
    Vec3 ambient(0.15f, 0.155f, 0.17f);
    Vec3 col = (mat.albedo * texColor) * (ambient + light.color * (ndl * att * shadow));
    col += mat.specColor * (light.color * (spec * att * shadow));
    return col;
}

// 光源深度图灰度可视化（近亮远暗）
uint32_t depthPreviewColor(float d) {
    float v = std::pow(1.0f - clampf(d, 0.0f, 1.0f), 0.65f) * 0.92f + 0.04f;
    int g = (int)(v * 255.0f);
    return rgb(g, g, (int)(g * 0.96f));
}

// ---------------------------------------------------------------------------
// 渲染器的阴影通道与采样接口
// ---------------------------------------------------------------------------
void Renderer::renderShadowPass() {
    if (!sceneObjects) return;
    Mat4 vp = shadow.viewProj;
    for (const auto& obj : *sceneObjects) {
        if (!obj.visible || !obj.castShadow || !obj.mesh) continue;
        const Mesh& m = *obj.mesh;
        std::vector<Vec3> wp(m.vertices.size());
        for (size_t i = 0; i < m.vertices.size(); ++i) wp[i] = obj.model.point(m.vertices[i].p);
        for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            ClipVertex in[3], poly[7];
            for (int k = 0; k < 3; ++k) in[k].clip = vp.mul(Vec4(wp[m.indices[t + k]], 1.0f));
            int n = clipTriangle(in, poly);
            if (n < 3) continue;
            ScreenVertex sv[7];
            for (int k = 0; k < n; ++k) sv[k] = toScreen(poly[k], 0, 0, shadowSize, shadowSize);
            for (int k = 1; k + 1 < n; ++k)
                raster::depthTriangle(shadow.depth.data(), shadowSize, shadowSize, sv[0], sv[k],
                                      sv[k + 1], false);
        }
    }
}

uint32_t Renderer::sampleTexture(int texId, const Vec2& uv) const {
    if (texId < 0 || !sceneTextures || texId >= (int)sceneTextures->size()) return 0x00FFFFFF;
    return (*sceneTextures)[texId].sampleBilinear(uv.x, uv.y);
}

float Renderer::shadowAt(const Vec3& world) const {
    return params.enableShadow ? shadow.visibility(world) : 1.0f;
}

void Renderer::renderDepthMapPreview() {
    fb.clear(0x00000000);
    int side = std::min(fb.width, fb.height);
    int ox = (fb.width - side) / 2, oy = (fb.height - side) / 2;
    for (int y = 0; y < side; ++y)
        for (int x = 0; x < side; ++x) {
            int sx = x * shadowSize / side, sy = y * shadowSize / side;
            uint32_t c = depthPreviewColor(shadow.depth[(size_t)sy * shadowSize + sx]);
            if (sx % 128 == 0) c = 0x0020C0E0;  // 参考线
            fb.color[(size_t)(y + oy) * fb.width + (x + ox)] = c;
        }
}

// ---------------------------------------------------------------------------
// 光追基础：包围盒、三角形求交、余弦半球采样
// ---------------------------------------------------------------------------
namespace {

bool rayBox(const Vec3& bmin, const Vec3& bmax, const Vec3& ro, const Vec3& inv, float tmax) {
    float t0 = 1e-4f, t1 = tmax, a, b;
    a = (bmin.x - ro.x) * inv.x; b = (bmax.x - ro.x) * inv.x;
    if (a > b) std::swap(a, b);
    t0 = std::max(t0, a); t1 = std::min(t1, b);
    if (t0 > t1) return false;
    a = (bmin.y - ro.y) * inv.y; b = (bmax.y - ro.y) * inv.y;
    if (a > b) std::swap(a, b);
    t0 = std::max(t0, a); t1 = std::min(t1, b);
    if (t0 > t1) return false;
    a = (bmin.z - ro.z) * inv.z; b = (bmax.z - ro.z) * inv.z;
    if (a > b) std::swap(a, b);
    t0 = std::max(t0, a); t1 = std::min(t1, b);
    return t0 <= t1;
}

// Möller–Trumbore 射线-三角形求交
bool triIntersect(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& ro, const Vec3& rd,
                  float& t, float& u, float& v) {
    Vec3 e1 = p1 - p0, e2 = p2 - p0;
    Vec3 pv = cross(rd, e2);
    float det = dot(e1, pv);
    if (std::fabs(det) < 1e-9f) return false;
    float inv = 1.0f / det;
    Vec3 tv = ro - p0;
    u = dot(tv, pv) * inv;
    if (u < 0.0f || u > 1.0f) return false;
    Vec3 qv = cross(tv, e1);
    v = dot(rd, qv) * inv;
    if (v < 0.0f || u + v > 1.0f) return false;
    t = dot(e2, qv) * inv;
    return t > 1e-4f;
}

// 余弦加权半球方向采样（一次漫反射回弹）
Vec3 cosineHemisphere(const Vec3& n, Rng& rng) {
    float u1 = rng.next(), u2 = rng.next();
    float r = std::sqrt(u1), phi = 2.0f * PI_F * u2;
    Vec3 w = normalize(n);
    Vec3 helper = std::fabs(w.y) < 0.99f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    Vec3 u = normalize(cross(helper, w));
    Vec3 v = cross(w, u);
    return normalize(u * (r * std::cos(phi)) + v * (r * std::sin(phi)) +
                     w * std::sqrt(std::max(0.0f, 1 - u1)));
}

}  // namespace

// ---------------------------------------------------------------------------
// 光追场景：输入渲染对象与纹理，输出同相机视图的光追图像
// ---------------------------------------------------------------------------
void RayTraceScene::build(const std::vector<RenderObject>& objs, const std::vector<Texture>& texs,
                          const Light& l) {
    tris.clear();
    mats.clear();
    textures = texs;
    light = l;
    for (const auto& o : objs) {
        if (!o.visible || !o.mesh) continue;
        int matId = (int)mats.size();
        mats.push_back(o.material);
        const Mesh& m = *o.mesh;
        std::vector<Vec3> wp(m.vertices.size()), wn(m.vertices.size());
        for (size_t i = 0; i < m.vertices.size(); ++i) {
            wp[i] = o.model.point(m.vertices[i].p);
            wn[i] = normalize(o.model.dir(m.vertices[i].n));
        }
        for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            RTri tr;
            uint32_t i0 = m.indices[t], i1 = m.indices[t + 1], i2 = m.indices[t + 2];
            tr.p0 = wp[i0]; tr.p1 = wp[i1]; tr.p2 = wp[i2];
            tr.n0 = wn[i0]; tr.n1 = wn[i1]; tr.n2 = wn[i2];
            tr.t0 = m.vertices[i0].uv; tr.t1 = m.vertices[i1].uv; tr.t2 = m.vertices[i2].uv;
            tr.mat = matId;
            tris.push_back(tr);
        }
    }
    nodes.clear();
    order.resize(tris.size());
    for (size_t i = 0; i < tris.size(); ++i) order[i] = (int)i;
    if (!tris.empty()) {
        nodes.reserve(tris.size() * 2);
        nodes.push_back(Node());
        buildNode(0, 0, (int)tris.size());
    }
}

Texture RayTraceScene::render(int w, int h, const RenderCamera& cam, bool indirect, uint32_t seed) {
    Texture out;
    out.width = w;
    out.height = h;
    out.name = "raytrace";
    out.pixels.resize((size_t)w * h);
    eye = cam.eye;
    Vec3 f = normalize(cam.look - cam.eye);
    Vec3 right = normalize(cross(f, Vec3(0, 1, 0)));
    Vec3 up = cross(right, f);
    float tanHalf = std::tan(radians(cam.fovDeg) * 0.5f);
    float aspect = (float)w / (float)h;
    int side = (int)std::lround(std::sqrt((double)spp));
    if (side < 1) side = 1;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            Vec3 sum;
            for (int sy = 0; sy < side; ++sy)
                for (int sx = 0; sx < side; ++sx) {
                    Rng rng(seed ^ ((uint32_t)y * 1973u + (uint32_t)x * 9277u +
                                    (uint32_t)(sy * side + sx) * 26699u));
                    float jx = ((float)sx + rng.next()) / side;
                    float jy = ((float)sy + rng.next()) / side;
                    float ndcX = ((x + jx) / w) * 2.0f - 1.0f;
                    float ndcY = 1.0f - ((y + jy) / h) * 2.0f;
                    Vec3 dir = normalize(f + right * (ndcX * tanHalf * aspect) + up * (ndcY * tanHalf));
                    sum += trace(cam.eye, dir, indirect, rng);
                }
            out.pixels[(size_t)y * w + x] = vecToRgb(sum / (float)(side * side));
        }
    return out;
}

// BVH：中位数切分，叶节点三角形数 ≤6
void RayTraceScene::buildNode(int idx, int start, int count) {
    Vec3 bmin(1e30f), bmax(-1e30f), cmin(1e30f), cmax(-1e30f);
    for (int i = start; i < start + count; ++i) {
        const RTri& t = tris[order[i]];
        bmin = vmin(bmin, vmin(t.p0, vmin(t.p1, t.p2)));
        bmax = vmax(bmax, vmax(t.p0, vmax(t.p1, t.p2)));
        Vec3 c = (t.p0 + t.p1 + t.p2) / 3.0f;
        cmin = vmin(cmin, c);
        cmax = vmax(cmax, c);
    }
    nodes[idx].bmin = bmin;
    nodes[idx].bmax = bmax;
    nodes[idx].start = start;
    nodes[idx].count = count;
    nodes[idx].left = nodes[idx].right = -1;
    if (count <= 6) return;
    Vec3 ext = cmax - cmin;
    int axis = (ext.x > ext.y) ? ((ext.x > ext.z) ? 0 : 2) : ((ext.y > ext.z) ? 1 : 2);
    int mid = start + count / 2;
    std::nth_element(order.begin() + start, order.begin() + mid, order.begin() + start + count,
                     [&](int a, int b) {
                         Vec3 ca = (tris[a].p0 + tris[a].p1 + tris[a].p2) * (1.0f / 3.0f);
                         Vec3 cb = (tris[b].p0 + tris[b].p1 + tris[b].p2) * (1.0f / 3.0f);
                         return axis == 0 ? ca.x < cb.x : (axis == 1 ? ca.y < cb.y : ca.z < cb.z);
                     });
    int leftIdx = (int)nodes.size();
    nodes.push_back(Node());
    int rightIdx = (int)nodes.size();
    nodes.push_back(Node());
    nodes[idx].left = leftIdx;
    nodes[idx].right = rightIdx;
    nodes[idx].count = 0;
    buildNode(leftIdx, start, mid - start);
    buildNode(rightIdx, mid, start + count - mid);
}

bool RayTraceScene::intersect(const Vec3& ro, const Vec3& rd, float tmax, RayHit& hit) const {
    if (nodes.empty()) return false;
    Vec3 inv(1.0f / (std::fabs(rd.x) > 1e-9f ? rd.x : 1e-9f),
             1.0f / (std::fabs(rd.y) > 1e-9f ? rd.y : 1e-9f),
             1.0f / (std::fabs(rd.z) > 1e-9f ? rd.z : 1e-9f));
    int stack[96];
    int sp = 0;
    stack[sp++] = 0;
    float best = tmax;
    bool found = false;
    while (sp > 0) {
        const Node& nd = nodes[stack[--sp]];
        if (!rayBox(nd.bmin, nd.bmax, ro, inv, best)) continue;
        if (nd.count > 0) {
            for (int i = nd.start; i < nd.start + nd.count; ++i) {
                const RTri& tr = tris[order[i]];
                float t, u, v;
                if (triIntersect(tr.p0, tr.p1, tr.p2, ro, rd, t, u, v) && t < best) {
                    best = t;
                    found = true;
                    hit.t = t;
                    hit.p = ro + rd * t;
                    float w0 = 1.0f - u - v;
                    hit.n = normalize(tr.n0 * w0 + tr.n1 * u + tr.n2 * v);
                    hit.uv = Vec2(tr.t0.x * w0 + tr.t1.x * u + tr.t2.x * v,
                                  tr.t0.y * w0 + tr.t1.y * u + tr.t2.y * v);
                    hit.mat = tr.mat;
                }
            }
        } else if (sp + 2 <= 96) {
            stack[sp++] = nd.left;
            stack[sp++] = nd.right;
        }
    }
    return found;
}

bool RayTraceScene::occluded(const Vec3& ro, const Vec3& rd, float dist) const {
    RayHit h;
    return intersect(ro, rd, dist, h);
}

Vec3 RayTraceScene::sampleTex(int matId, const Vec2& uv) const {
    if (matId < 0 || matId >= (int)mats.size()) return Vec3(1, 1, 1);
    int id = mats[matId].texId;
    if (id < 0 || id >= (int)textures.size()) return Vec3(1, 1, 1);
    return rgbToVec(textures[id].sampleBilinear(uv.x, uv.y));
}

// 直接光（含阴影测试与镜面高光）
Vec3 RayTraceScene::direct(const Vec3& p, const Vec3& n, const Material& m, const Vec3& tex) const {
    Vec3 toL = light.pos - p;
    float dist = length(toL);
    if (dist < 1e-5f) return Vec3();
    Vec3 L = toL / dist;
    float ndl = std::max(0.0f, dot(n, L));
    if (ndl <= 0.0f) return Vec3();
    if (occluded(p + n * 1.5e-3f, L, dist - 2e-3f)) return Vec3();
    float att = light.intensity / (1.0f + 0.10f * dist + 0.035f * dist * dist);
    Vec3 col = (m.albedo * tex) * (light.color * (ndl * att));
    Vec3 H = normalize(L + normalize(eye - p));
    float spec = std::pow(std::max(0.0f, dot(n, H)), m.shininess) * m.specStrength;
    col += m.specColor * (light.color * (spec * att));
    return col;
}

Vec3 RayTraceScene::trace(const Vec3& ro, const Vec3& rd, bool indirect, Rng& rng) const {
    Vec3 bg = Vec3(0.045f, 0.052f, 0.065f) + Vec3(0.05f, 0.06f, 0.08f) * clampf(rd.y * 0.5f + 0.5f, 0, 1);
    RayHit h;
    if (!intersect(ro, rd, 1e9f, h)) return bg;
    const Material& m = mats[h.mat];
    Vec3 tex = sampleTex(h.mat, h.uv);
    Vec3 n = normalize(h.n);
    if (dot(n, rd) > 0) n = n * -1.0f;  // 双面法线
    Vec3 albedo = m.albedo * tex;
    Vec3 col = albedo * Vec3(0.15f, 0.155f, 0.17f) + direct(h.p, n, m, tex);
    if (indirect) {  // 一次漫反射回弹
        Vec3 d = cosineHemisphere(n, rng);
        RayHit h2;
        if (intersect(h.p + n * 1.5e-3f, d, 1e9f, h2)) {
            const Material& m2 = mats[h2.mat];
            Vec3 n2 = normalize(h2.n);
            if (dot(n2, d) > 0) n2 = n2 * -1.0f;
            col += albedo * direct(h2.p, n2, m2, sampleTex(h2.mat, h2.uv)) * 0.9f;
        }
    }
    return col;
}

}  // namespace mg
