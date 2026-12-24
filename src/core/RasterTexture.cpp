/**
 * RasterTexture.cpp —— 吕和谐：光栅化管线
 *
 * 负责内容：
 *   1) 三角形光栅化：边函数 + 重心坐标 + Z-buffer + 透视校正插值（彩色通道与纯深度通道）
 *   2) 纹理：PPM/BMP 文件加载、棋盘格/接影墙/石材程序化生成
 *   3) 渲染调度：彩色通道遍历、Flat/Gouraud/Phong 三种着色分流、逐片元着色回调
 *
 * 输入：屏幕空间顶点（ScreenVertex）、场景对象列表、相机与光照参数
 * 输出：帧缓冲像素（0x00RRGGBB）与深度缓冲（[0,1]，小者更近）
 */

#include "Common.h"

namespace mg {

RasterStats g_rasterStats;

// ---------------------------------------------------------------------------
// 光栅化：输入屏幕空间三角形，输出帧缓冲颜色/深度
// ---------------------------------------------------------------------------
namespace raster {

inline float edge(float ax, float ay, float bx, float by, float px, float py) {
    return (ax - px) * (by - py) - (ay - py) * (bx - px);
}

// 彩色 + 深度；屏幕 y 向下时 area<0 为正面，area>=0 被背面剔除
void triangle(Framebuffer& fb, const ScreenVertex& a, const ScreenVertex& b, const ScreenVertex& c,
              FragmentFn fn, void* user, bool cullBackface, int clipX0, int clipY0, int clipX1,
              int clipY1, RasterDebugInfo* debug) {
    g_rasterStats.tris++;

    float area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);

    if (std::fabs(area) < 1e-9f) return;

    if (cullBackface && area >= 0.0f) {
        g_rasterStats.culled++;
        return;
    }

    g_rasterStats.rasterized++;

    float invArea = 1.0f / area;

    int minX = std::max(clipX0, (int)std::floor(std::min({a.x, b.x, c.x})));
    int maxX = std::min(clipX1, (int)std::ceil(std::max({a.x, b.x, c.x})));
    int minY = std::max(clipY0, (int)std::floor(std::min({a.y, b.y, c.y})));
    int maxY = std::min(clipY1, (int)std::ceil(std::max({a.y, b.y, c.y})));

    if (minX > maxX || minY > maxY) return;

    bool neg = area < 0.0f;

    for (int y = minY; y <= maxY; ++y) {
        float py = y + 0.5f;

        for (int x = minX; x <= maxX; ++x) {
            float px = x + 0.5f;

            float e0 = edge(b.x, b.y, c.x, c.y, px, py);
            float e1 = edge(c.x, c.y, a.x, a.y, px, py);
            float e2 = edge(a.x, a.y, b.x, b.y, px, py);

            if (neg ? (e0 > 0 || e1 > 0 || e2 > 0)
                    : (e0 < 0 || e1 < 0 || e2 < 0)) {
                continue;
            }

            // 屏幕空间重心坐标
            float w0 = e0 * invArea;
            float w1 = e1 * invArea;
            float w2 = e2 * invArea;

            // 插值得到深度
            float z = w0 * a.z + w1 * b.z + w2 * c.z;

            if (z < 0.0f || z > 1.0f) continue;

            size_t idx = (size_t)y * fb.width + x;

            // 透视校正插值所需的权重
            float iw = w0 * a.invW + w1 * b.invW + w2 * c.invW;

            if (iw <= 1e-9f) continue;

            float pw0 = w0 * a.invW / iw;
            float pw1 = w1 * b.invW / iw;
            float pw2 = w2 * c.invW / iw;

            // 透视校正后的纹理坐标
            Vec2 uv(
                a.uv.x * pw0 + b.uv.x * pw1 + c.uv.x * pw2,
                a.uv.y * pw0 + b.uv.y * pw1 + c.uv.y * pw2
            );

            // 判断是否通过深度测试
            bool depthPassed = z < fb.depth[idx] - 1e-7f;

            
            // 记录目标像素，只保留当前物体最靠近相机的三角形片元
            if (debug && x == debug->targetX && y == debug->targetY) {
                // 第一次命中，或者当前片元比之前记录的片元更近
                if (!debug->covered || z < debug->depth - 1e-7f) {
                    debug->x = x;
                    debug->y = y;
            
                    debug->w0 = w0;
                    debug->w1 = w1;
                    debug->w2 = w2;
            
                    debug->depth = z;
                    debug->u = uv.x;
                    debug->v = uv.y;
            
                    debug->covered = true;
                    debug->depthPassed = depthPassed;
            
                    debug->world = a.world * pw0 + b.world * pw1 + c.world * pw2;
                    debug->hasWorld = true;
                }
            }


            // 未通过深度测试的片元不参与后续着色
            if (!depthPassed) continue;

            Vec3 world = a.world * pw0 + b.world * pw1 + c.world * pw2;
            Vec3 nrm = a.normal * pw0 + b.normal * pw1 + c.normal * pw2;
            Vec3 lit = a.color * pw0 + b.color * pw1 + c.color * pw2;

            fb.color[idx] = fn(user, world, nrm, uv, lit);
            fb.depth[idx] = z;

            g_rasterStats.fragments++;
        }
    }
}

// 仅深度（阴影图生成）
void depthTriangle(float* depth, int w, int h, const ScreenVertex& a, const ScreenVertex& b,
                   const ScreenVertex& c, bool cullBackface) {
    float area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
    if (std::fabs(area) < 1e-9f) return;
    if (cullBackface && area >= 0.0f) return;
    float invArea = 1.0f / area;
    int minX = std::max(0, (int)std::floor(std::min({a.x, b.x, c.x})));
    int maxX = std::min(w - 1, (int)std::ceil(std::max({a.x, b.x, c.x})));
    int minY = std::max(0, (int)std::floor(std::min({a.y, b.y, c.y})));
    int maxY = std::min(h - 1, (int)std::ceil(std::max({a.y, b.y, c.y})));
    bool neg = area < 0.0f;
    for (int y = minY; y <= maxY; ++y) {
        float py = y + 0.5f;
        for (int x = minX; x <= maxX; ++x) {
            float px = x + 0.5f;
            float e0 = edge(b.x, b.y, c.x, c.y, px, py);
            float e1 = edge(c.x, c.y, a.x, a.y, px, py);
            float e2 = edge(a.x, a.y, b.x, b.y, px, py);
            if (neg ? (e0 > 0 || e1 > 0 || e2 > 0) : (e0 < 0 || e1 < 0 || e2 < 0)) continue;
            float z = (e0 * a.z + e1 * b.z + e2 * c.z) * invArea;
            if (z < 0.0f || z > 1.0f) continue;
            size_t idx = (size_t)y * w + x;
            if (z < depth[idx]) depth[idx] = z;
        }
    }
}

}  // namespace raster

// ---------------------------------------------------------------------------
// 纹理：文件加载与程序化生成
// 输入：文件路径 / 尺寸参数；输出：Texture（RGB32 像素）
// ---------------------------------------------------------------------------
namespace {

inline void skipSpace(std::ifstream& f) {
    while (f.good()) {
        int c = f.peek();
        if (c == '#') {
            while (f.good() && f.get() != '\n') {}
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            f.get();
        } else {
            break;
        }
    }
}
inline int readInt(std::ifstream& f) {
    skipSpace(f);
    int v = 0;
    f >> v;
    return v;
}

bool loadPPM(std::ifstream& f, Texture& out) {
    std::string magic;
    f >> magic;
    if (magic != "P6") return false;
    int w = readInt(f), h = readInt(f), maxv = readInt(f);
    if (w <= 0 || h <= 0 || maxv != 255) return false;
    f.get();
    std::vector<unsigned char> buf((size_t)w * h * 3);
    f.read((char*)buf.data(), (std::streamsize)buf.size());
    if (f.gcount() != (std::streamsize)buf.size()) return false;
    out.width = w;
    out.height = h;
    out.pixels.resize((size_t)w * h);
    for (int i = 0; i < w * h; ++i)
        out.pixels[i] = ((uint32_t)buf[i * 3] << 16) | ((uint32_t)buf[i * 3 + 1] << 8) | buf[i * 3 + 2];
    return true;
}

bool loadBMP(std::ifstream& f, Texture& out) {
    unsigned char hdr[54];
    f.read((char*)hdr, 54);
    if (f.gcount() != 54) return false;
    if (hdr[0] != 'B' || hdr[1] != 'M') return false;
    uint32_t off = *(uint32_t*)(hdr + 10);
    int32_t w = *(int32_t*)(hdr + 18);
    int32_t h = *(int32_t*)(hdr + 22);
    uint16_t bpp = *(uint16_t*)(hdr + 28);
    uint32_t comp = *(uint32_t*)(hdr + 30);
    if (w <= 0 || h == 0 || (bpp != 24 && bpp != 32) || comp != 0) return false;
    bool bottomUp = h > 0;
    int hh = h < 0 ? -h : h;
    int rowSize = ((w * bpp + 31) / 32) * 4;
    std::vector<unsigned char> buf((size_t)rowSize * hh);
    f.seekg(off, std::ios::beg);
    f.read((char*)buf.data(), (std::streamsize)buf.size());
    if (!f) return false;
    out.width = w;
    out.height = hh;
    out.pixels.resize((size_t)w * hh);
    for (int y = 0; y < hh; ++y) {
        const unsigned char* row = buf.data() + (size_t)(bottomUp ? hh - 1 - y : y) * rowSize;
        for (int x = 0; x < w; ++x) {
            const unsigned char* p = row + x * (bpp / 8);
            out.pixels[(size_t)y * w + x] = ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0];
        }
    }
    return true;
}

// 确定性哈希 + 值噪声 + fbm（不依赖随机库，保证可复现）
inline uint32_t hash2(int x, int y, uint32_t seed) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}
float vnoise(float x, float y, uint32_t seed) {
    int xi = (int)std::floor(x), yi = (int)std::floor(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    float a = (hash2(xi, yi, seed) & 65535) / 65535.0f;
    float b = (hash2(xi + 1, yi, seed) & 65535) / 65535.0f;
    float c = (hash2(xi, yi + 1, seed) & 65535) / 65535.0f;
    float d = (hash2(xi + 1, yi + 1, seed) & 65535) / 65535.0f;
    return lerpf(lerpf(a, b, fx), lerpf(c, d, fx), fy);
}
float fbm(float x, float y, uint32_t seed, int oct = 4) {
    float v = 0, amp = 0.5f, f = 1.0f;
    for (int i = 0; i < oct; ++i) {
        v += vnoise(x * f, y * f, seed + i * 17) * amp;
        f *= 2.07f;
        amp *= 0.5f;
    }
    return v;
}

}  // namespace

bool loadImageFile(const std::string& path, Texture& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::string lower = path;
    for (auto& ch : lower) ch = (char)std::tolower((unsigned char)ch);
    bool ok = (lower.size() > 4 && lower.substr(lower.size() - 4) == ".ppm") ? loadPPM(f, out)
                                                                           : loadBMP(f, out);
    if (ok) out.name = path;
    return ok;
}

// 棋盘格地面：2×2 格一循环，1.6m 一循环 → 0.8m 格
Texture makeCheckerTexture(int size) {
    Texture t;
    t.width = t.height = size;
    t.name = "procedural:checker";
    t.pixels.resize((size_t)size * size);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            int cell = ((x * 2 / size) + (y * 2 / size)) & 1;
            int n = (int)((vnoise(x * 0.15f, y * 0.15f, 61) - 0.5f) * 22);
            t.pixels[(size_t)y * size + x] =
                cell ? rgb(74 + n, 76 + n, 82 + n) : rgb(176 + n, 170 + n, 158 + n);
        }
    return t;
}

// 接影墙：分层抹面 + 一处圆斑 + 细颗粒
Texture makeWallTexture(int w, int h) {
    Texture t;
    t.width = w;
    t.height = h;
    t.name = "procedural:wall";
    t.pixels.resize((size_t)w * h);
    for (int y = 0; y < h; ++y) {
        float v = (float)y / (h - 1);
        for (int x = 0; x < w; ++x) {
            float u = (float)x / (w - 1);
            float base = 238.0f - 26.0f * v;
            Vec3 c(base, base + 2, base - 4);
            for (int layer = 0; layer < 3; ++layer) {
                float amp = 0.16f - 0.04f * layer, off = 0.52f + 0.08f * layer;
                float ridge = off + (fbm(u * 3.2f, 2.7f + layer, 11 + layer * 7) - 0.5f) * amp * 2.0f;
                if (v > ridge) {
                    float d = std::min(1.0f, (v - ridge) * 4.0f) * (18 + 12 * layer) / 255.0f;
                    c = c - Vec3(d, d, d * 0.85f);
                }
            }
            float mr = std::sqrt((u - 0.76f) * (u - 0.76f) * 2.0f + (v - 0.24f) * (v - 0.24f) * 3.2f);
            if (mr < 0.11f) {
                float k = (1 - mr / 0.11f);
                k = k * k * 0.55f;
                c = c * (1 - k) + Vec3(0.94f, 0.94f, 0.91f) * k;
            }
            float n = (fbm(u * 30.0f, v * 30.0f, 101, 2) - 0.5f) * 0.04f;
            t.pixels[(size_t)y * w + x] = vecToRgb(c + Vec3(n));
        }
    }
    return t;
}

// 石材（展台）：噪声 + 斜向纹理脉
Texture makeStoneTexture(int size) {
    Texture t;
    t.width = t.height = size;
    t.name = "procedural:stone";
    t.pixels.resize((size_t)size * size);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            float u = (float)x / size, v = (float)y / size;
            float n = fbm(u * 6.0f, v * 6.0f, 71);
            float vein = std::fabs(std::sin((u * 3.0f + n * 2.2f) * PI_F));
            float base = 118 + 40 * n - 30 * std::pow(1 - vein, 6.0f);
            t.pixels[(size_t)y * size + x] = rgb((int)base, (int)base + 2, (int)base + 6);
        }
    return t;
}

// ---------------------------------------------------------------------------
// 渲染调度：输入场景/相机/光照，输出彩色帧缓冲
// ---------------------------------------------------------------------------
void Renderer::init(int w, int h, int shadowRes) {
    fb.resize(w, h);
    shadowSize = shadowRes;
    shadow.init(shadowRes);
}

void Renderer::setScene(const std::vector<RenderObject>* objs, const std::vector<Texture>* texs) {
    sceneObjects = objs;
    sceneTextures = texs;
}

void Renderer::render() {
    camera.update();
    eyeForShading = camera.eye;
    shadow.bias = params.shadowBias;
    computeLightMatrices(light, Vec3(0.35f, 1.05f, -2.40f), shadow);
    shadow.depth.assign((size_t)shadowSize * shadowSize, 1.0f);
    renderShadowPass();  // 陈丽雅：光源深度图
    renderColorPass();
}

void Renderer::renderColorPass() {
    // 绘制背景
    for (int y = 0; y < fb.height; ++y) {
        float t = (fb.height > 1) ? (float)y / (fb.height - 1) : 0.0f;
        uint32_t c = rgb(
            (int)lerpf(26, 54, t),
            (int)lerpf(30, 60, t),
            (int)lerpf(40, 70, t)
        );

        for (int x = 0; x < fb.width; ++x) {
            fb.color[(size_t)y * fb.width + x] = c;
        }
    }

    std::fill(fb.depth.begin(), fb.depth.end(), 1.0f);
    g_rasterStats = RasterStats();

    if (!sceneObjects) return;

    Mat4 vp = camera.viewProj;
    const Vec3 eye = camera.eye;
    const int mode = params.shadingMode;

    // 为每个物体准备独立的像素调试数据
    rasterDebugByObject.assign(sceneObjects->size(), RasterDebugInfo());

    // 使用带索引的循环，保证调试数据与场景物体索引对应
    for (size_t objIndex = 0; objIndex < sceneObjects->size(); ++objIndex) {
        const auto& obj = (*sceneObjects)[objIndex];

        if (!obj.visible || !obj.mesh) continue;

        const Mesh& m = *obj.mesh;
        if (m.vertices.empty()) continue;

        // 以物体包围盒中心作为目标采样点
        Vec3 centerLocal = (m.bbMin + m.bbMax) * 0.5f;
        Vec3 centerWorld = obj.model.point(centerLocal);

        float sx = 0.0f;
        float sy = 0.0f;
        float centerDepth = 0.0f;

        RasterDebugInfo* debug = nullptr;

        if (projectPoint(centerWorld, sx, sy, centerDepth)) {
            int targetX = (int)sx;
            int targetY = (int)sy;

            if (targetX >= 0 && targetY >= 0 &&
                targetX < fb.width && targetY < fb.height) {

                rasterDebugByObject[objIndex].targetX = targetX;
                rasterDebugByObject[objIndex].targetY = targetY;

                debug = &rasterDebugByObject[objIndex];
            }
        }

        std::vector<Vec3> wp(m.vertices.size());
        std::vector<Vec3> wn(m.vertices.size());

        for (size_t i = 0; i < m.vertices.size(); ++i) {
            wp[i] = obj.model.point(m.vertices[i].p);
            wn[i] = normalize(obj.model.dir(m.vertices[i].n));
        }

        currentMaterial = &obj.material;

        for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            uint32_t ia = m.indices[t];
            uint32_t ib = m.indices[t + 1];
            uint32_t ic = m.indices[t + 2];

            ClipVertex in[3];
            Vec3 flatColor(1, 1, 1);

            if (mode == 0) {
                Vec3 fn = cross(wp[ib] - wp[ia], wp[ic] - wp[ia]);

                if (length(fn) < 1e-9f) continue;

                fn = normalize(fn);

                Vec3 faceCenter = (wp[ia] + wp[ib] + wp[ic]) / 3.0f;

                flatColor = shadePoint(
                    light, obj.material, faceCenter, fn,
                    eye, Vec3(1, 1, 1), shadowAt(faceCenter)
                );
            }

            for (int k = 0; k < 3; ++k) {
                uint32_t idx = m.indices[t + k];

                in[k].clip = vp.mul(Vec4(wp[idx], 1.0f));
                in[k].world = wp[idx];
                in[k].normal = wn[idx];
                in[k].uv = m.vertices[idx].uv;

                if (mode == 0) {
                    in[k].color = flatColor;
                } else if (mode == 1) {
                    in[k].color = shadePoint(
                        light, obj.material, wp[idx], wn[idx],
                        eye, Vec3(1, 1, 1), shadowAt(wp[idx])
                    );
                } else {
                    in[k].color = Vec3(1, 1, 1);
                }
            }

            // 视景体裁剪
            ClipVertex poly[7];
            int n = clipTriangle(in, poly);

            if (n < 3) continue;

            // 转换到屏幕空间
            ScreenVertex sv[7];

            for (int k = 0; k < n; ++k) {
                sv[k] = toScreen(poly[k], 0, 0, fb.width, fb.height);
            }

            // 裁剪后形成的三角形逐个光栅化
            for (int k = 1; k + 1 < n; ++k) {
                raster::triangle(
                    fb,
                    sv[0],
                    sv[k],
                    sv[k + 1],
                    &Renderer::fragmentShader,
                    this,
                    true,
                    0,
                    0,
                    fb.width - 1,
                    fb.height - 1,
                    debug
                );
            }
        }
    }
}

uint32_t Renderer::fragmentShader(void* user, const Vec3& world, const Vec3& normal, const Vec2& uv,
                                  const Vec3& litColor) {
    Renderer* r = (Renderer*)user;
    if (!r->currentMaterial) return 0x00FF00FF;
    Vec3 texColor = rgbToVec(r->sampleTexture(r->currentMaterial->texId, uv));
    Vec3 col;
    if (r->params.shadingMode == 2) {  // Phong：逐像素光照
        col = shadePoint(r->light, *r->currentMaterial, world, normal, r->eyeForShading, texColor,
                         r->shadowAt(world));
    } else {
        col = litColor * texColor;
    }
    return vecToRgb(col);
}

}  // namespace mg
