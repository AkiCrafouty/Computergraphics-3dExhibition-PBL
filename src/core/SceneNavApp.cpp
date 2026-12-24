/**
 * SceneNavApp.cpp —— 邱诗雨：OBJ 解析与场景装配、HUD 与二维导航、日志与窗口入口
 *
 * 负责内容：
 *   1) OBJ 文件解析（缺失时回退到徐晓婕的过程几何）
 *   2) 场景装配：三件展品 + B 样条展台 + 接影墙 + 棋盘格地面 + 挡光板；B 样条参观路线
 *   3) 二维导航地图：线段/圆/区域填充、二维平移缩放、面板裁剪
 *   4) Win32 + GDI 窗口与键鼠输入、UTF-8 → 宽字符运行时转换、HUD 文字
 *   5) 统一日志字段输出、离屏出图与命令行入口
 *
 * 输入：assets 目录下的 obj / ppm 资源（可选）、命令行参数、键鼠事件
 * 输出：窗口画面、日志行（obj/screen/cameraDepth/texSample/lightDepth/shadowDepth/bias/judgement）、BMP 文件
 */

#include "Common.h"

namespace mg {

// ---------------------------------------------------------------------------
// OBJ 解析：输入 .obj 路径，输出顶点/索引（v/vt/vn/f，支持负索引与多边形扇形三角化）
// ---------------------------------------------------------------------------
bool loadOBJ(const std::string& path, Mesh& out) {
    std::ifstream f(path);
    if (!f) return false;
    std::vector<Vec3> P, N;
    std::vector<Vec2> T;
    struct Key {
        int v, t, n;
        bool operator<(const Key& o) const {
            if (v != o.v) return v < o.v;
            if (t != o.t) return t < o.t;
            return n < o.n;
        }
    };
    std::map<Key, uint32_t> cache;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "v") {
            float x, y, z;
            ss >> x >> y >> z;
            P.push_back(Vec3(x, y, z));
        } else if (tag == "vn") {
            float x, y, z;
            ss >> x >> y >> z;
            N.push_back(Vec3(x, y, z));
        } else if (tag == "vt") {
            float u, v;
            ss >> u >> v;
            T.push_back(Vec2(u, 1.0f - v));
        } else if (tag == "f") {
            std::vector<uint32_t> face;
            std::string tok;
            while (ss >> tok) {
                int vi = 0, ti = 0, ni = 0;
                size_t s1 = tok.find('/');
                if (s1 == std::string::npos) {
                    vi = std::stoi(tok);
                } else {
                    vi = std::stoi(tok.substr(0, s1));
                    size_t s2 = tok.find('/', s1 + 1);
                    if (s2 != std::string::npos && s2 > s1 + 1) ti = std::stoi(tok.substr(s1 + 1, s2 - s1 - 1));
                    if (s2 != std::string::npos && s2 + 1 < tok.size()) ni = std::stoi(tok.substr(s2 + 1));
                }
                if (vi < 0) vi = (int)P.size() + vi + 1;
                if (ti < 0) ti = (int)T.size() + ti + 1;
                if (ni < 0) ni = (int)N.size() + ni + 1;
                Key k{vi - 1, ti - 1, ni - 1};
                auto it = cache.find(k);
                if (it == cache.end()) {
                    Vertex vert;
                    vert.p = (vi >= 1 && vi <= (int)P.size()) ? P[vi - 1] : Vec3();
                    vert.n = (ni >= 1 && ni <= (int)N.size()) ? normalize(N[ni - 1]) : Vec3(0, 1, 0);
                    vert.uv = (ti >= 1 && ti <= (int)T.size()) ? T[ti - 1] : Vec2(0, 0);
                    uint32_t id = (uint32_t)out.vertices.size();
                    out.vertices.push_back(vert);
                    cache[k] = id;
                    it = cache.find(k);
                }
                face.push_back(it->second);
            }
            for (size_t i = 1; i + 1 < face.size(); ++i) {
                out.indices.push_back(face[0]);
                out.indices.push_back(face[i]);
                out.indices.push_back(face[i + 1]);
            }
        }
    }
    if (out.indices.empty()) return false;
    // OBJ 未提供法线时，按三角面拆点并计算面法线
    bool missingN = true;
    for (auto& v : out.vertices)
        if (length(v.n) > 0.1f) { missingN = false; break; }
    if (missingN) {
        std::vector<Vertex> nv;
        std::vector<uint32_t> ni;
        for (size_t i = 0; i + 2 < out.indices.size(); i += 3) {
            Vertex a = out.vertices[out.indices[i]], b = out.vertices[out.indices[i + 1]],
                   c = out.vertices[out.indices[i + 2]];
            Vec3 n = normalize(cross(b.p - a.p, c.p - a.p));
            uint32_t base = (uint32_t)nv.size();
            a.n = b.n = c.n = n;
            nv.push_back(a); nv.push_back(b); nv.push_back(c);
            ni.push_back(base); ni.push_back(base + 1); ni.push_back(base + 2);
        }
        out.vertices.swap(nv);
        out.indices.swap(ni);
    }
    out.name = path;
    out.computeBounds();
    return true;
}

// ---------------------------------------------------------------------------
// 三次 B 样条参观路线：起点 S → ①陶壶 → ②青瓷瓶 → ③铜香炉 → 观察点 A
// ---------------------------------------------------------------------------
void Route::build() {
    eyeCP = {{-2.60f, 1.55f, 1.80f}, {-1.70f, 1.55f, 0.30f}, {0.00f, 1.55f, -0.20f},
             {1.35f, 1.55f, 0.35f},  {0.50f, 1.55f, -1.05f}};
    lookCP = {{0.00f, 1.10f, -2.40f}, {-0.95f, 1.10f, -2.30f}, {0.00f, 1.15f, -2.30f},
              {0.95f, 1.10f, -2.30f}, {1.20f, 1.20f, -3.00f}};
    stopNames = {"S", "1", "2", "3", "A"};
    eyeSamples.clear();
    lookSamples.clear();
    for (int i = 0; i <= 160; ++i) {
        float t = (float)i / 160.0f;
        eyeSamples.push_back(bsplinePoint(eyeCP, t));
        lookSamples.push_back(bsplinePoint(lookCP, t));
    }
    stopPoints.clear();
    for (int i = 0; i < 5; ++i) stopPoints.push_back(bsplinePoint(eyeCP, i * 0.25f));
}

void Route::eval(float t, Vec3& eye, Vec3& look) const {
    eye = bsplinePoint(eyeCP, t);
    look = bsplinePoint(lookCP, t);
}

// ---------------------------------------------------------------------------
// 资源加载（缺失时程序化兜底）
// ---------------------------------------------------------------------------
namespace {

bool loadTextureOr(const char* rel, Texture& out, Texture (*proc)()) {
    if (loadImageFile(rel, out)) return true;
    if (loadImageFile(std::string("../") + rel, out)) return true;
    out = proc();
    printf("[asset] %s 未找到，使用程序化纹理兜底\n", rel);
    return false;
}

std::unique_ptr<Mesh> loadMeshOr(const char* rel, Mesh (*proc)()) {
    Mesh m;
    if (loadOBJ(rel, m)) return std::unique_ptr<Mesh>(new Mesh(std::move(m)));
    if (loadOBJ(std::string("../") + rel, m)) return std::unique_ptr<Mesh>(new Mesh(std::move(m)));
    printf("[asset] %s 未找到，使用程序化几何体兜底\n", rel);
    return std::unique_ptr<Mesh>(new Mesh(proc()));
}

}  // namespace

// ---------------------------------------------------------------------------
// 场景装配：统一 SceneState 的相机/光源/挡光板/阴影偏置/着色模式
// ---------------------------------------------------------------------------
void Scene::build() {
    route.build();
    textures.clear();
    Texture wall, floor, stone;
    loadTextureOr("assets/wall.ppm", wall, [] { return makeWallTexture(); });
    loadTextureOr("assets/floor.ppm", floor, [] { return makeCheckerTexture(256); });
    loadTextureOr("assets/stone.ppm", stone, [] { return makeStoneTexture(); });
    textures.push_back(wall);   // 0
    textures.push_back(floor);  // 1
    textures.push_back(stone);  // 2

// 补充：加载三件展品的纹理。
// 如果 assets 文件夹中暂时没有真实贴图，
// loadTextureOr 会使用后面的程序化纹理兜底，保证程序仍能运行。
// ============================================================
    Texture vaseTex, potTex, bronzeTex;

    loadTextureOr("assets/vase.ppm", vaseTex, [] {
        return makeStoneTexture();
    });

    loadTextureOr("assets/pot.ppm", potTex, [] {
        return makeCheckerTexture(128);
    });

    loadTextureOr("assets/censer.ppm", bronzeTex, [] {
        return makeStoneTexture();
    });

    // 纹理编号：
    // 0：接影墙
    // 1：地面
    // 2：石材
    // 3：青瓷瓶
    // 4：陶壶
    // 5：铜香炉
    textures.push_back(vaseTex);    // 3
    textures.push_back(potTex);     // 4
    textures.push_back(bronzeTex);  // 5

// ============================================================


    meshStore.clear();
    objects.clear();
    Mesh* vase = addMesh(loadMeshOr("assets/vase.obj", &makeVaseMesh));
    Mesh* pot = addMesh(loadMeshOr("assets/pot.obj", &makePotMesh));
    Mesh* censer = addMesh(loadMeshOr("assets/censer.obj", &makeCenserMesh));
    Mesh* pedestal = addMesh(std::unique_ptr<Mesh>(
        new Mesh(makePedestalMesh(state.pedestalNu, state.pedestalNv, 3.0f, 1.3f, 0.9f))));

    // 接影墙 z=-3，x∈[-2.5,2.5]，y∈[0,3]，法线 +z
    Mesh* wallMesh = addMesh(std::unique_ptr<Mesh>(new Mesh(
        makeQuadMesh(Vec3(-2.5f, 0, -3.0f), Vec3(2.5f, 0, -3.0f), Vec3(2.5f, 3.0f, -3.0f),
                     Vec3(-2.5f, 3.0f, -3.0f), Vec2(0, 1), Vec2(1, 1), Vec2(1, 0), Vec2(0, 0),
                     Vec3(0, 0, 1)))));
    wallMesh->name = "wall";
    // 8m×6m 棋盘格地面 y=0（纹理 2×2 格，1.6m 一循环 → 0.8m 格）
    Mesh* floorMesh = addMesh(std::unique_ptr<Mesh>(new Mesh(
        makeQuadMesh(Vec3(-4, 0, 3), Vec3(4, 0, 3), Vec3(4, 0, -3), Vec3(-4, 0, -3),
                     Vec2(-4 / 1.6f, 3 / 1.6f), Vec2(4 / 1.6f, 3 / 1.6f), Vec2(4 / 1.6f, -3 / 1.6f),
                     Vec2(-4 / 1.6f, -3 / 1.6f), Vec3(0, 1, 0)))));
    floorMesh->name = "floor";
    // 挡光板 1.0×0.9，z=-2.0
    Mesh* blockerMesh = addMesh(std::unique_ptr<Mesh>(new Mesh(makeBoxMesh(Vec3(0.5f, 0.45f, 0.03f)))));
    blockerMesh->name = "blocker";

    Material matWall{Vec3(0.96f, 0.96f, 0.94f), Vec3(1, 1, 1), 8, 0.03f, 0};
    Material matFloor{Vec3(0.95f, 0.95f, 0.95f), Vec3(1, 1, 1), 24, 0.10f, 1};
    Material matStone{Vec3(0.86f, 0.85f, 0.82f), Vec3(1, 1, 1), 16, 0.08f, 2};
    Material matVase{Vec3(0.46f, 0.72f, 0.62f), Vec3(0.92f, 1.0f, 0.95f), 96, 0.55f, -1};   // 青瓷
    Material matPot{Vec3(0.68f, 0.38f, 0.24f), Vec3(1, 1, 1), 20, 0.10f, -1};               // 陶土
    Material matBronze{Vec3(0.52f, 0.40f, 0.20f), Vec3(1.0f, 0.86f, 0.55f), 64, 0.62f, -1}; // 铜
    Material matBlocker{Vec3(0.16f, 0.17f, 0.20f), Vec3(1, 1, 1), 48, 0.35f, -1};

    auto addObj = [&](Mesh* mesh, const char* name, const Mat4& model, const Material& mat) -> int {
        RenderObject o;
        o.mesh = mesh;
        o.name = name;
        o.model = model;
        o.material = mat;
        o.castShadow = true;
        objects.push_back(o);
        return (int)objects.size() - 1;
    };

    idxWall = addObj(wallMesh, "wall", Mat4(), matWall);
    idxFloor = addObj(floorMesh, "floor", Mat4(), matFloor);
    idxPedestal = addObj(pedestal, "pedestal", matTranslate(Vec3(0, 0, -2.30f)), matStone);
    addObj(pot, "pot", matTranslate(Vec3(-0.95f, 0.893f, -2.30f)) * matRotY(radians(35)), matPot);
    addObj(vase, "vase", matTranslate(Vec3(0.0f, 0.893f, -2.32f)), matVase);
    addObj(censer, "censer", matTranslate(Vec3(0.95f, 0.893f, -2.30f)) * matRotY(radians(15)), matBronze);
    idxBlocker = addObj(blockerMesh, "blocker",
                        matTranslate(Vec3(state.blockerX, state.blockerY, state.blockerZ)), matBlocker);

    applyCamera();
}

// ---------------------------------------------------------------------------
// 二维导航地图：线段/圆/区域填充 + 二维平移缩放 + 面板裁剪
// ---------------------------------------------------------------------------
void NavMap::plot(Framebuffer& fb, int x, int y, uint32_t c) {
    if (x < cx0 || x > cx1 || y < cy0 || y > cy1) return;
    if (x < 0 || y < 0 || x >= fb.width || y >= fb.height) return;
    fb.color[(size_t)y * fb.width + x] = c;
}

void NavMap::fillRect(Framebuffer& fb, int x0, int y0, int x1, int y1, uint32_t c) {
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) plot(fb, x, y, c);
}

void NavMap::line(Framebuffer& fb, const Vec2& a, const Vec2& b, uint32_t c, int thick) {
    float dx = b.x - a.x, dy = b.y - a.y;
    int steps = (int)std::max(std::fabs(dx), std::fabs(dy));
    int off = thick / 2;
    if (steps <= 0) {
        plot(fb, (int)a.x, (int)a.y, c);
        return;
    }
    for (int i = 0; i <= steps; ++i) {
        float t = (float)i / steps;
        int x = (int)(a.x + dx * t), y = (int)(a.y + dy * t);
        for (int oy = -off; oy <= off; ++oy)
            for (int ox = -off; ox <= off; ++ox) plot(fb, x + ox, y + oy, c);
    }
}

void NavMap::circle(Framebuffer& fb, const Vec2& c, float r, uint32_t color, bool fill) {
    int x0 = (int)std::floor(c.x - r), x1 = (int)std::ceil(c.x + r);
    int y0 = (int)std::floor(c.y - r), y1 = (int)std::ceil(c.y + r);
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            float d = std::sqrt((x + 0.5f - c.x) * (x + 0.5f - c.x) + (y + 0.5f - c.y) * (y + 0.5f - c.y));
            if (fill ? (d <= r) : (d <= r && d >= r - 1.8f)) plot(fb, x, y, color);
        }
}

// 扫描线区域填充
void NavMap::fillPolygon(Framebuffer& fb, const std::vector<Vec2>& pts, uint32_t color) {
    if (pts.size() < 3) return;
    float minY = pts[0].y, maxY = pts[0].y;
    for (auto& p : pts) {
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
    }
    int y0 = std::max(cy0, (int)std::floor(minY));
    int y1 = std::min(cy1, (int)std::ceil(maxY));
    std::vector<float> xs;
    for (int y = y0; y <= y1; ++y) {
        float sy = y + 0.5f;
        xs.clear();
        for (size_t i = 0; i < pts.size(); ++i) {
            const Vec2& a = pts[i];
            const Vec2& b = pts[(i + 1) % pts.size()];
            if ((a.y <= sy && b.y > sy) || (b.y <= sy && a.y > sy))
                xs.push_back(a.x + (sy - a.y) / (b.y - a.y) * (b.x - a.x));
        }
        std::sort(xs.begin(), xs.end());
        for (size_t i = 0; i + 1 < xs.size(); i += 2) {
            int xa = std::max(cx0, (int)std::ceil(xs[i] - 0.5f));
            int xb = std::min(cx1, (int)std::floor(xs[i + 1] - 0.5f));
            for (int x = xa; x <= xb; ++x) plot(fb, x, y, color);
        }
    }
}

void NavMap::draw(Framebuffer& fb, const Scene& scene) {
    setClip(panelX, panelY, panelX + panelW - 1, panelY + panelH - 1);
    fillRect(fb, panelX, panelY, panelX + panelW - 1, panelY + panelH - 1, 0x00131820);
    fillRect(fb, panelX, panelY, panelX + 1, panelY + panelH - 1, 0x002A3442);

    setClip(mapX, mapY, mapX + mapW - 1, mapY + mapH - 1);
    fillRect(fb, mapX, mapY, mapX + mapW - 1, mapY + mapH - 1, 0x000C1015);

    // 可行走区（8m×6m 地面）区域填充
    std::vector<Vec2> walk = {toScreen(-4, -3), toScreen(4, -3), toScreen(4, 3), toScreen(-4, 3)};
    fillPolygon(fb, walk, 0x00222B33);
    for (size_t i = 0; i < walk.size(); ++i) line(fb, walk[i], walk[(i + 1) % walk.size()], 0x004A5666);

    for (int i = -4; i <= 4; ++i) line(fb, toScreen((float)i, -3), toScreen((float)i, 3), 0x001B232B);
    for (int j = -3; j <= 3; ++j) line(fb, toScreen(-4, (float)j), toScreen(4, (float)j), 0x001B232B);

    // 接影墙 z=-3
    line(fb, toScreen(-2.5f, -3.0f), toScreen(2.5f, -3.0f), 0x00B0A890, 3);

    // 展台区域填充
    std::vector<Vec2> ped = {toScreen(-1.5f, -2.95f), toScreen(1.5f, -2.95f), toScreen(1.5f, -1.65f),
                             toScreen(-1.5f, -1.65f)};
    fillPolygon(fb, ped, 0x003D4752);
    for (size_t i = 0; i < ped.size(); ++i) line(fb, ped[i], ped[(i + 1) % ped.size()], 0x007A8898);

    // 展品位置
    exhibitScreen.clear();
    struct Ex { float x, z; uint32_t c; };
    Ex exs[3] = {{-0.95f, -2.30f, 0x00C07A50}, {0.0f, -2.32f, 0x0060C09A}, {0.95f, -2.30f, 0x00D0B060}};
    for (auto& e : exs) {
        Vec2 s = toScreen(e.x, e.z);
        circle(fb, s, 4.0f, e.c, true);
        exhibitScreen.push_back(s);
    }

    // B 样条路线（线段）
    for (size_t i = 0; i + 1 < scene.route.eyeSamples.size(); ++i)
        line(fb, toScreen(scene.route.eyeSamples[i]), toScreen(scene.route.eyeSamples[i + 1]), 0x0032C8F0);

    // 停靠点（圆）
    stopScreen.clear();
    for (auto& p : scene.route.stopPoints) {
        Vec2 s = toScreen(p);
        circle(fb, s, 7.0f, 0x00F0C040, true);
        circle(fb, s, 7.0f, 0x00FFF0C0, false);
        stopScreen.push_back(s);
    }

    // 挡光板
    float bx = scene.state.blockerX;
    line(fb, toScreen(bx - 0.5f, -2.0f), toScreen(bx + 0.5f, -2.0f), 0x00E0A020, 2);
    // 点光源
    Vec2 ls = toScreen(scene.state.light.pos);
    circle(fb, ls, 5.0f, 0x00FFE080, true);
    circle(fb, ls, 9.0f, 0x00605020, false);

    // 当前位置与朝向
    Vec3 eye = scene.state.cam.eye;
    Vec3 dir = scene.state.cam.look - eye;
    Vec2 cs = toScreen(eye);
    line(fb, cs, toScreen(eye.x + dir.x * 0.6f, eye.z + dir.z * 0.6f), 0x00FFFFFF, 1);
    circle(fb, cs, 5.0f, 0x00FFFFFF, true);
    circle(fb, cs, 8.0f, 0x0080FFFF, false);
}

// ---------------------------------------------------------------------------
// 日志输出：统一字段 obj / screen / cameraDepth / texSample / lightDepth / shadowDepth / bias / judgement
// ---------------------------------------------------------------------------
void Renderer::printLog(const PixelLog& log) {
    printf("[LOG] obj=%s screen=(%d,%d) cameraDepth=%.4f texSample=(%.3f,%.3f) lightDepth=%.4f "
           "shadowDepth=%.4f bias=%.4f judgement=%s\n",
           log.obj.c_str(), log.screenX, log.screenY, log.cameraDepth, log.texU, log.texV,
           log.lightDepth, log.shadowDepth, log.bias,
           log.occluded ? "occluded" : (log.shadowed ? "shadowed" : "lit"));
    fflush(stdout);
}

bool Renderer::projectPoint(const Vec3& world, float& sx, float& sy, float& depth) const {
    Vec4 c = camera.viewProj.mul(Vec4(world, 1.0f));
    if (c.w <= 1e-6f) return false;
    float x = c.x / c.w, y = c.y / c.w, z = c.z / c.w;
    if (z < -1.0f || z > 1.0f) return false;
    sx = (x * 0.5f + 0.5f) * (float)fb.width;
    sy = (0.5f - y * 0.5f) * (float)fb.height;
    depth = z * 0.5f + 0.5f;
    return true;
}

bool Renderer::sampleLog(int objIndex, PixelLog& out) const {
    if (!sceneObjects ||
        objIndex < 0 ||
        objIndex >= (int)sceneObjects->size()) {
        return false;
    }

    if (objIndex >= (int)rasterDebugByObject.size()) {
        return false;
    }

    const RenderObject& obj = (*sceneObjects)[objIndex];
    const RasterDebugInfo& debug = rasterDebugByObject[objIndex];

    if (!obj.mesh || debug.targetX < 0 || debug.targetY < 0) {
        return false;
    }

    if (!debug.covered || !debug.hasWorld) {
        return false;
    }

    out = PixelLog();

    out.obj = obj.name;
    out.screenX = debug.x;
    out.screenY = debug.y;

    // 相机空间正深度：相机朝向 -Z，因此取 -view-space Z
    Vec4 cameraPos = camera.view.mul(Vec4(debug.world, 1.0f));
    out.cameraDepth = -cameraPos.z;

    // 读取光栅化阶段透视校正后的 UV
    out.texU = debug.u;
    out.texV = debug.v;

    // 读取实际纹理采样颜色
    out.texSampleRGB = sampleTexture(
        obj.material.texId,
        Vec2(debug.u, debug.v)
    );

    // 世界空间光源距离
    out.lightDistance = length(debug.world - light.pos);

    // 阴影偏置
    out.bias = params.shadowBias;

    // 阴影图深度比较
    float u = 0.0f;
    float v = 0.0f;
    float lightDepth = 0.0f;

    if (shadow.project(debug.world, u, v, lightDepth)) {
        out.lightDepth = lightDepth;
        out.shadowDepth = shadow.sampleDepth(
            (int)u,
            (int)v
        );

        out.shadowed =
            (lightDepth - params.shadowBias > out.shadowDepth);
    } else {
        out.lightDepth = -1.0f;
        out.shadowDepth = -1.0f;
        out.shadowed = false;
    }
   
    // 检查最终深度缓冲，判断目标像素是否被其他物体遮挡
    if (debug.x < 0 || debug.y < 0 ||
        debug.x >= fb.width || debug.y >= fb.height ||
        fb.depth.size() != (size_t)fb.width * fb.height) {
        return false;
    }
    
    size_t pixelIndex =
        (size_t)debug.y * fb.width + debug.x;
    
    out.occluded =
        fb.depth[pixelIndex] < debug.depth - 1e-4f;


    return true;
}

// ---------------------------------------------------------------------------
// Win32 + GDI 窗口：输入窗口标题与尺寸，输出 DIB 像素缓冲与键鼠状态
// ---------------------------------------------------------------------------
Canvas* Canvas::s_instance = nullptr;

LRESULT CALLBACK Canvas::wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    Canvas* self = s_instance;
    switch (msg) {
        case WM_KEYDOWN:
            if (self) {
                self->in.key[wp & 255] = true;
                if (!(lp & 0x40000000)) self->in.pressed[wp & 255] = true;
            }
            return 0;
        case WM_KEYUP:
            if (self) self->in.key[wp & 255] = false;
            return 0;
        case WM_MOUSEMOVE:
            if (self) {
                self->in.mouseX = GET_X_LPARAM(lp);
                self->in.mouseY = GET_Y_LPARAM(lp);
                self->in.lbutton = (wp & MK_LBUTTON) != 0;
            }
            return 0;
        case WM_LBUTTONDOWN:
            if (self) {
                self->in.lbutton = true;
                self->in.mouseX = GET_X_LPARAM(lp);
                self->in.mouseY = GET_Y_LPARAM(lp);
                SetCapture(hwnd);
            }
            return 0;
        case WM_LBUTTONUP:
            if (self) self->in.lbutton = false;
            ReleaseCapture();
            return 0;
        case WM_MOUSEWHEEL:
            if (self) self->in.wheel += GET_WHEEL_DELTA_WPARAM(wp);
            return 0;
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC dc = BeginPaint(hwnd, &ps);
            if (self) BitBlt(dc, 0, 0, self->m_w, self->m_h, self->m_memDC, 0, 0, SRCCOPY);
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_ERASEBKGND:
            return 1;
        case WM_CLOSE:
            if (self) self->m_running = false;
            return 0;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProc(hwnd, msg, wp, lp);
}

bool Canvas::create(HINSTANCE hInst, const wchar_t* title, int w, int h) {
    s_instance = this;
    m_w = w;
    m_h = h;
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = &Canvas::wndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = L"MiniGalleryCPU";
    RegisterClassExW(&wc);
    RECT rc = {0, 0, w, h};
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    m_hwnd = CreateWindowExW(0, L"MiniGalleryCPU", title, WS_OVERLAPPEDWINDOW, CW_USEDEFAULT,
                             CW_USEDEFAULT, rc.right - rc.left, rc.bottom - rc.top, nullptr, nullptr,
                             hInst, nullptr);
    if (!m_hwnd) return false;
    HDC wdc = GetDC(m_hwnd);
    m_memDC = CreateCompatibleDC(wdc);
    ReleaseDC(m_hwnd, wdc);
    BITMAPINFO bmi = {};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = w;
    bmi.bmiHeader.biHeight = -h;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    m_bmp = CreateDIBSection(m_memDC, &bmi, DIB_RGB_COLORS, &m_bits, nullptr, 0);
    if (!m_bmp) return false;
    m_oldBmp = SelectObject(m_memDC, m_bmp);
    SetBkMode(m_memDC, TRANSPARENT);
    ShowWindow(m_hwnd, SW_SHOW);
    UpdateWindow(m_hwnd);
    return true;
}

bool Canvas::pump() {
    MSG msg;
    while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE)) {
        if (msg.message == WM_QUIT) return false;
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }
    return m_running;
}

// ---------------------------------------------------------------------------
// 文本与输出工具：运行时 UTF-8 → UTF-16，避免依赖编译器宽字符编码
// ---------------------------------------------------------------------------
std::wstring u82w(const char* s) {
    if (!s || !*s) return std::wstring();
    int n = MultiByteToWideChar(CP_UTF8, 0, s, -1, nullptr, 0);
    if (n <= 0) return std::wstring();
    std::wstring r(n - 1, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s, -1, &r[0], n);
    return r;
}

std::wstring wfmtU8(const char* fmt, ...) {
    std::wstring wf = u82w(fmt);
    wchar_t buf[512];
    va_list ap;
    va_start(ap, fmt);
    vswprintf(buf, 512, wf.c_str(), ap);
    va_end(ap);
    return std::wstring(buf);
}

void fillUi(Framebuffer& ui, int x0, int y0, int x1, int y1, uint32_t c) {
    for (int y = std::max(0, y0); y <= std::min(ui.height - 1, y1); ++y)
        for (int x = std::max(0, x0); x <= std::min(ui.width - 1, x1); ++x)
            ui.color[(size_t)y * ui.width + x] = c;
}

bool saveBMP(const char* path, const uint32_t* px, int w, int h) {
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    uint32_t dataSize = (uint32_t)w * h * 4;
    unsigned char hdr[54] = {};
    hdr[0] = 'B'; hdr[1] = 'M';
    *(uint32_t*)(hdr + 2) = 54 + dataSize;
    *(uint32_t*)(hdr + 10) = 54;
    *(uint32_t*)(hdr + 14) = 40;
    *(int32_t*)(hdr + 18) = w;
    *(int32_t*)(hdr + 22) = -h;
    *(uint16_t*)(hdr + 26) = 1;
    *(uint16_t*)(hdr + 28) = 32;
    *(uint32_t*)(hdr + 34) = dataSize;
    fwrite(hdr, 1, 54, f);
    fwrite(px, 1, dataSize, f);
    fclose(f);
    return true;
}

// ---------------------------------------------------------------------------
// 应用层：初始化、渲染合成、HUD、键鼠交互
// ---------------------------------------------------------------------------
void App::init() {
    scene.build();
    renderer.init(VIEW_W, VIEW_H, 1024);
    renderer.setScene(&scene.objects, &scene.textures);
    ui.resize(UI_W, UI_H);
    syncRenderer();
}

void App::syncRenderer() {
    scene.applyCamera();
    const auto& c = scene.state.cam;
    renderer.camera.eye = c.eye;
    renderer.camera.look = c.look;
    renderer.camera.fovDeg = c.fovDeg;
    renderer.camera.aspect = c.aspect;
    renderer.camera.nearZ = c.nearZ;
    renderer.camera.farZ = c.farZ;
    renderer.camera.update();
    renderer.light = scene.state.light;
    renderer.params.shadingMode = scene.state.shadingMode;
    renderer.params.shadowBias = scene.state.shadowBias;
    renderer.params.enableShadow = true;
}

// 同相机参数生成 CPU 光追图（320×240）
void App::renderRaytrace() {
    syncRenderer();
    scene.syncTransforms();
    RayTraceScene rt;
    rt.build(scene.objects, scene.textures, scene.state.light);
    rtImage = rt.render(320, 240, renderer.camera, scene.state.indirect, scene.state.seed);
    hasRT = true;
    scene.state.showRaytrace = true;
    printf("[raytrace] 320x240 完成，间接光=%s，seed=%u\n", scene.state.indirect ? "开" : "关",
           scene.state.seed);
    fflush(stdout);
}

void App::compose() {
    syncRenderer();
    renderer.render();
    if (hasRT && scene.state.showRaytrace) {
        for (int y = 0; y < VIEW_H; ++y)
            for (int x = 0; x < VIEW_W; ++x)
                ui.color[(size_t)y * ui.width + x] =
                    rtImage.pixels[(size_t)(y * rtImage.height / VIEW_H) * rtImage.width +
                                   (x * rtImage.width / VIEW_W)];
    } else {
        if (scene.state.showDepthMap) renderer.renderDepthMapPreview();
        for (int y = 0; y < VIEW_H; ++y)
            memcpy(&ui.color[(size_t)y * ui.width], &renderer.fb.color[(size_t)y * VIEW_W],
                   (size_t)VIEW_W * 4);
    }
    if (scene.state.showNavMap) {
        nav.draw(ui, scene);
    } else {
        fillUi(ui, 800, 0, UI_W - 1, UI_H - 1, 0x00131820);
        fillUi(ui, 800, 0, 801, UI_H - 1, 0x002A3442);
    }
    // 底部状态条 + 顶部分隔线
    fillUi(ui, 0, 520, VIEW_W - 1, VIEW_H - 1, 0x00121922);
    fillUi(ui, 0, 520, VIEW_W - 1, 520, 0x00304050);
    // 顶部信息半透明压暗
    for (int y = 0; y < 78; ++y)
        for (int x = 0; x < 520; ++x) {
            uint32_t& d = ui.color[(size_t)y * ui.width + x];
            d = ((d >> 1) & 0x007F7F7F) + ((0x000A0E14 >> 1) & 0x007F7F7F);
        }
}

// 补充：把采样日志写入 CSV 文件
// ============================================================
void App::writeLogFile(const PixelLog& log) {
    // 日志文件只打开一次。
    // static 变量会在程序运行期间一直保留，
    // 所以第二次按 B 时可以继续往同一个文件里追加内容。
    static std::ofstream out;
    static bool opened = false;

    if (!opened) {
        // 创建 logs 文件夹。
        // 如果文件夹已经存在，Windows 会返回“已存在”，但不会影响程序。
        CreateDirectoryA("logs", nullptr);

        // 获取当前系统时间，用时间作为日志文件名，避免多次运行覆盖。
        SYSTEMTIME st;
        GetLocalTime(&st);

        char name[256];
        sprintf_s(
            name,
            sizeof(name),
            "logs/experiment_%04d%02d%02d_%02d%02d%02d.log",
            st.wYear, st.wMonth, st.wDay,
            st.wHour, st.wMinute, st.wSecond
        );

        // 以追加模式打开文件。
        out.open(name, std::ios::app);
        opened = true;

        // 第一次创建文件时写入 CSV 表头。
        if (out.is_open()) {
            out << "exp,obj,screenX,screenY,cameraDepth,texU,texV,"
                   "texSampleRGB,lightDistance,lightDepth,shadowDepth,bias,judgement\n";
        }
    }

    if (!out.is_open()) return;

    // 把 PixelLog 中的字段按逗号分隔写入一行。
    // 最后一个字段根据遮挡、阴影状态转换成文字，方便后续用 Excel 打开。
    const char* judgement = "lit";
    if (log.occluded) judgement = "occluded";
    else if (log.shadowed) judgement = "shadowed";

    out << expMode << ","
        << log.obj << ","
        << log.screenX << ","
        << log.screenY << ","
        << log.cameraDepth << ","
        << log.texU << ","
        << log.texV << ","
        << log.texSampleRGB << ","
        << log.lightDistance << ","
        << log.lightDepth << ","
        << log.shadowDepth << ","
        << log.bias << ","
        << judgement << "\n";

    // 立即把缓冲区内容写入文件，防止程序异常退出时日志丢失。
    out.flush();
}
// ============================================================


// 补充：保存当前场景参数
// 后续可以根据这个文本文件恢复相机、光源、挡光板和渲染设置。
// ============================================================
void App::saveSceneState() {
    // 确保 logs 文件夹存在。
    CreateDirectoryA("logs", nullptr);

    std::ofstream f("logs/scene_state.txt");
    if (!f.is_open()) {
        printf("[save] 无法创建 logs/scene_state.txt\n");
        return;
    }

    const SceneState& st = scene.state;

    // 保存相机和路线进度。
    f << "expMode=" << expMode << "\n";
    f << "routeT=" << st.routeT << "\n";
    f << "paused=" << (st.paused ? 1 : 0) << "\n";
    f << "yaw=" << st.yaw << "\n";
    f << "pitch=" << st.pitch << "\n";
    f << "eye=" << st.cam.eye.x << "," << st.cam.eye.y << "," << st.cam.eye.z << "\n";
    f << "look=" << st.cam.look.x << "," << st.cam.look.y << "," << st.cam.look.z << "\n";
    f << "fovDeg=" << st.cam.fovDeg << "\n";

    // 保存光源参数。
    f << "lightPos=" << st.light.pos.x << ","
      << st.light.pos.y << ","
      << st.light.pos.z << "\n";
    f << "lightColor=" << st.light.color.x << ","
      << st.light.color.y << ","
      << st.light.color.z << "\n";
    f << "lightIntensity=" << st.light.intensity << "\n";

    // 保存挡光板参数。
    f << "blocker=" << st.blockerX << ","
      << st.blockerY << ","
      << st.blockerZ << "\n";
    f << "blockerSize=" << st.blockerW << "," << st.blockerH << "\n";

    // 保存阴影和渲染设置。
    f << "shadowBias=" << st.shadowBias << "\n";
    f << "shadingMode=" << st.shadingMode << "\n";
    f << "indirect=" << (st.indirect ? 1 : 0) << "\n";
    f << "seed=" << st.seed << "\n";
    f << "showNavMap=" << (st.showNavMap ? 1 : 0) << "\n";
    f << "showDepthMap=" << (st.showDepthMap ? 1 : 0) << "\n";
    f << "showRaytrace=" << (st.showRaytrace ? 1 : 0) << "\n";

    f.close();
    printf("[save] 场景状态已保存到 logs/scene_state.txt\n");
}
// ============================================================


// 统一日志：7 个核心物体各打印一行
void App::logSamples() {
    const char* names[7] = {
        "wall", "floor", "pedestal", "vase",
        "pot", "censer", "blocker"
    };

    for (const char* n : names) {
        int id = scene.findObject(n);
        if (id < 0) continue;

        PixelLog log;

        if (renderer.sampleLog(id, log)) {
            Renderer::printLog(log);

            // 同时写入 logs 目录下的 CSV 文件
            writeLogFile(log);
        }
    }
}

void App::drawHud() {
    const auto& st = scene.state;
    const wchar_t* modeName = st.shadingMode == 0 ? L"Flat" : (st.shadingMode == 1 ? L"Gouraud" : L"Phong");
    auto txt = [&](int x, int y, const std::wstring& s, uint32_t c, int px = 14, bool bold = false) {
        win->text(x + 1, y + 1, s, 0x00000000, px, bold);
        win->text(x, y, s, c, px, bold);
    };
    auto u8 = [](const char* s) { return u82w(s); };
    txt(12, 8, u8("迷你三维展厅 · 一器一世界"), 0x00EAF4FF, 18, true);
    txt(12, 32, wfmtU8("着色: %s [F]   视图: %s   阴影 bias: %.4f", modeName,
                       st.showRaytrace ? u8("CPU 光追 320×240").c_str()
                                       : (st.showDepthMap ? u8("光源深度图").c_str() : u8("彩色画面").c_str()),
                       st.shadowBias), 0x00C8D8E8, 13);
    txt(12, 52, wfmtU8("eye=(%.2f, %.2f, %.2f)  look=(%.2f, %.2f, %.2f)  fov=%.0f°  near=%.1f far=%.0f",
                       st.cam.eye.x, st.cam.eye.y, st.cam.eye.z, st.cam.look.x, st.cam.look.y, st.cam.look.z,
                       st.cam.fovDeg, st.cam.nearZ, st.cam.farZ), 0x00AFC2D4, 12);
    txt(12, 70, wfmtU8("光源(%.2f, %.2f, %.2f) 强度%.2f | 挡光板 x=%.2f (1.0×0.9, z=-2.0) | 移动目标: %s",
                       st.light.pos.x, st.light.pos.y, st.light.pos.z, st.light.intensity, st.blockerX,
                       mover == 0 ? u8("光源").c_str() : u8("挡光板").c_str()), 0x00AFC2D4, 12);

    txt(12, 528, wfmtU8("三角形 %lld  背面剔除 %lld  光栅化 %lld  片元 %lld   FPS %.0f",
                        g_rasterStats.tris, g_rasterStats.culled, g_rasterStats.rasterized,
                        g_rasterStats.fragments, fps), 0x008FA4B8, 12);
    if (showHelp) {
        txt(12, 548, u8("←/→ 沿 B 样条路线移动   Space 暂停/继续   R 回起点   M 导航地图   F 切换 Flat/Gouraud/Phong"),
            0x00D8E4F0, 13);
        txt(12, 567, u8("1/2 选择光源或挡光板   WASD+Q/E 移动   ,/. 强度   [/] 阴影偏置   D 深度图   P CPU光追   O 一次间接光   B 日志   H 帮助"),
            0x00D8E4F0, 13);
        txt(12, 586, u8("鼠标左键拖动环视 / 滚轮改变 FOV；鼠标在右侧地图上拖动平移、滚轮缩放。Esc 退出。"),
            0x00C0D0E0, 12);
    } else {
        txt(12, 548, u8("←/→ 路线   Space 暂停   R 回起点   M 地图   F 着色   1/2 移动光源/挡光板   D 深度图   P 光追   O 间接光   B 日志   H 帮助"),
            0x00D8E4F0, 13);
    }

    if (st.showNavMap) {
        txt(822, 20, u8("二维导航地图  [M]"), 0x00EAF4FF, 16, true);
        txt(822, 42, u8("可行走区 8m×6m · 路线 S→①→②→③→A"), 0x0090A8BC, 11);
        for (size_t i = 0; i < nav.stopScreen.size() && i < scene.route.stopNames.size(); ++i) {
            std::wstring name = std::wstring(scene.route.stopNames[i].begin(), scene.route.stopNames[i].end());
            if (name == L"1") name = u8("①");
            if (name == L"2") name = u8("②");
            if (name == L"3") name = u8("③");
            txt((int)nav.stopScreen[i].x - 5, (int)nav.stopScreen[i].y - 24, name, 0x00FFE8A0, 14, true);
        }
        int y = 264;
        txt(822, y, u8("图例"), 0x00EAF4FF, 14, true);
        txt(822, y + 22, u8("——  三次 B 样条参观路线"), 0x0060D8F8, 12);
        txt(822, y + 40, u8("●   停靠点 S / ① / ② / ③ / A"), 0x00F0C040, 12);
        txt(822, y + 58, u8("■   展台 3.0 × 1.3m，面高 0.9m"), 0x0090A0B0, 12);
        txt(822, y + 76, u8("●   展品：青瓷瓶 / 陶壶 / 铜香炉"), 0x0080D8B8, 12);
        txt(822, y + 94, u8("○   点光源位置   ▬ 挡光板"), 0x00FFE080, 12);
        txt(822, y + 118, wfmtU8("缩放 %.2f×   平移 (%.0f, %.0f) px", nav.zoom, nav.panX, nav.panY),
            0x008FA4B8, 12);
        txt(822, y + 142, wfmtU8("路线参数 t = %.3f  %s", st.routeT,
                                 st.paused ? u8("(暂停)").c_str() : u8("(漫游中)").c_str()), 0x00AFC2D4, 12);
        txt(822, y + 166, wfmtU8("当前段: %s", st.routeT < 0.25f ? u8("S→①").c_str()
                                                          : st.routeT < 0.5f ? u8("①→②").c_str()
                                                          : st.routeT < 0.75f ? u8("②→③").c_str()
                                                                             : u8("③→A").c_str()),
            0x00AFC2D4, 12);
    } else {
        txt(822, 20, u8("导航地图已关闭"), 0x00EAF4FF, 16, true);
        txt(822, 50, u8("按 M 打开二维导航地图"), 0x00AFC2D4, 13);
    }

    if (hasRT && st.showRaytrace)
        txt(12, 96, wfmtU8("CPU 光追 320×240 · 一次间接光: %s · seed=%u · 按 P 返回光栅视图",
                           st.indirect ? u8("开").c_str() : u8("关").c_str(), st.seed), 0x00FFD890, 13);
    else if (st.showDepthMap)
        txt(12, 96, u8("光源深度图（阴影图）预览 · 按 D 返回彩色画面"), 0x00FFD890, 13);
}

void App::handleMouse() {
    InputState& in = win->input();
    int dx = prevMouseX < 0 ? 0 : in.mouseX - prevMouseX;
    int dy = prevMouseY < 0 ? 0 : in.mouseY - prevMouseY;
    bool inView = in.mouseY < VIEW_H && in.mouseX < VIEW_W;
    bool inMap = in.mouseX >= nav.mapX && in.mouseX < nav.mapX + nav.mapW &&
                 in.mouseY >= nav.mapY && in.mouseY < nav.mapY + nav.mapH;
    if (in.lbutton && prevLButton) {
        if (inView) {  // 主视图环视
            scene.state.yaw += dx * 0.0045f;
            scene.state.pitch = clampf(scene.state.pitch - dy * 0.0045f, -0.9f, 0.9f);
        } else if (inMap) {  // 地图面板平移
            nav.panX += dx;
            nav.panY += dy;
        }
    }
    if (in.wheel != 0) {
        if (inMap)
            nav.zoom = clampf(nav.zoom * (in.wheel > 0 ? 1.12f : 0.89f), 0.6f, 3.0f);
        else if (inView)
            scene.state.cam.fovDeg = clampf(scene.state.cam.fovDeg - in.wheel / 120.0f * 2.0f, 25.0f, 90.0f);
    }
    prevMouseX = in.mouseX;
    prevMouseY = in.mouseY;
    prevLButton = in.lbutton;
}

void App::handleInput(float dt) {
    InputState& in = win->input();
    auto pressed = [&](int k) { return in.pressed[k]; };
    handleMouse();

    if (pressed(VK_ESCAPE)) win->requestClose();
    if (pressed('F')) scene.state.shadingMode = (scene.state.shadingMode + 1) % 3;
    if (pressed('M')) scene.state.showNavMap = !scene.state.showNavMap;
    if (pressed('D')) scene.state.showDepthMap = !scene.state.showDepthMap;
    if (pressed('H')) showHelp = !showHelp;
    if (pressed('1')) mover = 0;
    if (pressed('2')) mover = 1;
    if (pressed('B')) logRequested = true;
    if (pressed(VK_SPACE)) scene.state.paused = !scene.state.paused;
    if (pressed('R')) scene.resetTour();

// 补充：`Ctrl+S` 保存场景的按键处理
// ============================================================
    // S 键目前可能已经用于移动光源，所以这里使用 Ctrl+S。
    // GetAsyncKeyState 用来判断 Ctrl 是否被按住。
    if (pressed('S') && (GetAsyncKeyState(VK_CONTROL) & 0x8000)) {
        saveSceneState();
    }
// ============================================================

    if (pressed('P')) {
        if (scene.state.showRaytrace)
            scene.state.showRaytrace = false;
        else
            renderRaytrace();
    }
    if (pressed('O')) {
        scene.state.indirect = !scene.state.indirect;
        if (scene.state.showRaytrace) renderRaytrace();
    }
    if (pressed(VK_OEM_4)) scene.state.shadowBias = clampf(scene.state.shadowBias - 0.0003f, 0.0002f, 0.02f);
    if (pressed(VK_OEM_6)) scene.state.shadowBias = clampf(scene.state.shadowBias + 0.0003f, 0.0002f, 0.02f);
    if (pressed(VK_OEM_COMMA)) scene.state.light.intensity = clampf(scene.state.light.intensity - 0.1f, 0.05f, 3.0f);
    if (pressed(VK_OEM_PERIOD)) scene.state.light.intensity = clampf(scene.state.light.intensity + 0.1f, 0.05f, 3.0f);

    float sp = 0.9f * dt;
    if (mover == 0) {  // 移动点光源
        if (in.key['A']) scene.state.light.pos.x -= sp;
        if (in.key['D']) scene.state.light.pos.x += sp;
        if (in.key['W']) scene.state.light.pos.y += sp;
        if (in.key['S']) scene.state.light.pos.y -= sp;
        if (in.key['Q']) scene.state.light.pos.z -= sp;
        if (in.key['E']) scene.state.light.pos.z += sp;
        scene.state.light.pos.x = clampf(scene.state.light.pos.x, -3.5f, 3.5f);
        scene.state.light.pos.y = clampf(scene.state.light.pos.y, 0.4f, 4.2f);
        scene.state.light.pos.z = clampf(scene.state.light.pos.z, -2.9f, 2.6f);
    } else {  // 移动挡光板
        if (in.key['A']) scene.setBlockerX(scene.state.blockerX - sp);
        if (in.key['D']) scene.setBlockerX(scene.state.blockerX + sp);
        if (in.key['W']) scene.state.blockerY = clampf(scene.state.blockerY + sp, 0.6f, 2.7f);
        if (in.key['S']) scene.state.blockerY = clampf(scene.state.blockerY - sp, 0.6f, 2.7f);
        scene.syncTransforms();
    }

    float move = 0;
    if (in.key[VK_LEFT]) move -= 0.20f * dt;
    if (in.key[VK_RIGHT]) move += 0.20f * dt;
    if (move != 0.0f) scene.state.routeT = clampf(scene.state.routeT + move, 0.0f, 1.0f);
    if (!scene.state.paused) {  // 自动漫游
        scene.state.routeT += 0.035f * dt;
        if (scene.state.routeT >= 1.0f) {
            scene.state.routeT = 1.0f;
            scene.state.paused = true;
        }
    }
}

// ---------------------------------------------------------------------------
// 离屏出图与命令行入口
// ---------------------------------------------------------------------------
int runShot(const std::string& path, bool ray, bool depth, int shading, float blockerX, bool indirect,
            bool logs, float routeT) {
    App app;
//补充
// ============================================================
    app.expMode = g_expMode;
// ============================================================
    app.init();
    app.scene.state.shadingMode = shading;
    app.scene.state.indirect = indirect;
    if (routeT >= 0) {
        app.scene.state.routeT = clampf(routeT, 0.0f, 1.0f);
        app.scene.state.yaw = app.scene.state.pitch = 0.0f;
    }
    if (blockerX >= 0) app.scene.setBlockerX(blockerX);
    if (depth) app.scene.state.showDepthMap = true;
    if (ray) app.renderRaytrace();
    app.compose();
    if (!saveBMP(path.c_str(), app.ui.color.data(), UI_W, UI_H)) {
        printf("保存失败: %s\n", path.c_str());
        return 1;
    }
    printf("已保存 %s (%dx%d)  对象=%d 三角形=%lld 剔除=%lld 光栅=%lld 片元=%lld\n", path.c_str(), UI_W, UI_H,
           (int)app.scene.objects.size(), g_rasterStats.tris, g_rasterStats.culled, g_rasterStats.rasterized,
           g_rasterStats.fragments);
    if (logs) app.logSamples();
    return 0;
}

int runMain(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8);  // 控制台按 UTF-8 解释输出
    std::string shot;
    bool ray = false, depth = false, indirect = true, logs = false;
    int shading = 2;
    float blockerX = -1.0f, routeT = -1.0f;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--shot" && i + 1 < argc) shot = argv[++i];
        else if (a == "--ray") ray = true;
        else if (a == "--depth") depth = true;
        else if (a == "--no-indirect") indirect = false;
        else if (a == "--logs") logs = true;
        else if (a == "--blocker" && i + 1 < argc) blockerX = (float)atof(argv[++i]);
        else if (a == "--route" && i + 1 < argc) routeT = (float)atof(argv[++i]);
        else if (a == "--shading" && i + 1 < argc) shading = atoi(argv[++i]);
// 补充：`--exp 1/2/3` 命令行参数
// ============================================================
        else if (a == "--exp" && i + 1 < argc) {
            // 记录当前实验编号：
            // 1：几何、纹理与基础光照对照
            // 2：挡光板移动与阴影变化
            // 3：间接光、光追或参数对照
            //
            // 这里先保存到 App 中，后续日志会自动带上 exp 字段。
            // 因为 runShot() 暂时没有接收 expMode，
            // 所以命令行截图模式下先记录到全局变量。
            g_expMode = atoi(argv[++i]);
        }
// ============================================================

    }
    if (!shot.empty()) return runShot(shot, ray, depth, shading, blockerX, indirect, logs, routeT);

    App app;
    app.init();
    Canvas canvas;
    if (!canvas.create(GetModuleHandleW(nullptr), u82w("迷你三维展厅 · 一器一世界").c_str(), UI_W, UI_H)) {
        printf("窗口创建失败\n");
        return 1;
    }
    app.win = &canvas;
    printf("操作: ←/→ 路线  Space 暂停  R 回起点  M 地图  F 着色  1/2 移动光源/挡光板  D 深度图  P 光追  O 间接光  B 日志\n");

    auto last = std::chrono::high_resolution_clock::now();
    int frames = 0;
    float fpsAcc = 0;
    while (canvas.pump()) {
        auto now = std::chrono::high_resolution_clock::now();
        float dt = std::chrono::duration<float>(now - last).count();
        last = now;
        if (dt > 0.2f) dt = 0.2f;
        fpsAcc += dt;
        ++frames;
        if (fpsAcc > 0.5f) {
            app.fps = frames / fpsAcc;
            frames = 0;
            fpsAcc = 0;
        }
        app.handleInput(dt);
        app.compose();
        canvas.blit(app.ui.color.data());
        app.drawHud();
        canvas.present();
        canvas.input().clearEdges();
        if (app.logRequested) {
            app.logSamples();
            app.logRequested = false;
        }
        Sleep(1);
    }
    return 0;
}

}  // namespace mg

int main(int argc, char** argv) { return mg::runMain(argc, argv); }
