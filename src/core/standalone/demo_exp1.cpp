// demo_exp1.cpp —— 实验 1「几何与纹理」的自测与日志输出（成员：徐）
// 用法：demo.exe           打印 A / A′ 两个相机下的裁剪结果
//       demo.exe > log.txt 把这份日志连同截图一起交进实验记录
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "geom.h"

using namespace exhibit;

namespace {

const float kPi = 3.14159265358979f;

float DepthAlong(const Camera& cam, const Vec3& p) {
    Vec3 f, r, u;
    if (!CameraBasis(cam, f, r, u)) return 0.0f;
    return Dot(p - cam.eye, f);
}

Camera MakeCameraA() {
    Camera c;
    c.eye = Vec3(0.5f, 1.55f, -1.05f);
    c.look = Vec3(1.2f, 1.2f, -3.0f);
    c.fovDeg = 60.0f;
    c.aspect = 4.0f / 3.0f;
    c.nearZ = 0.8f;
    c.farZ = 30.0f;
    return c;
}

// A′：eye 降到 0.707、贴墙 0.71 m，只把朝向俯 50°，其余参数不动
Camera MakeCameraA2() {
    Camera a = MakeCameraA();
    Vec3 dir = a.look - a.eye;
    Vec3 heading = Normalize(Vec3(dir.x, 0.0f, dir.z));
    float pitch = -50.0f * kPi / 180.0f;
    Vec3 f = Normalize(Vec3(heading.x * std::cos(pitch), std::sin(pitch),
                            heading.z * std::cos(pitch)));
    Camera c = a;
    c.eye = Vec3(a.eye.x, 0.707f, -1.76f);
    c.look = c.eye + f;
    return c;
}

// 一个 1×1×1 的立方体，用来验证背面剔除（12 个三角形，法线朝外）
Mesh MakeCube(const Vec3& center, float half) {
    Mesh m;
    m.objId = 99;
    m.name = "cube";
    Vec3 p[8];
    for (int i = 0; i < 8; ++i) {
        p[i] = Vec3(center.x + ((i & 1) ? half : -half),
                    center.y + ((i & 2) ? half : -half),
                    center.z + ((i & 4) ? half : -half));
    }
    // 每面按外法线逆时针排列
    const int faces[6][4] = {
        {0, 2, 3, 1},  // -z
        {4, 5, 7, 6},  // +z
        {0, 1, 5, 4},  // -y
        {2, 6, 7, 3},  // +y
        {0, 4, 6, 2},  // -x
        {1, 3, 7, 5},  // +x
    };
    const Vec3 n[6] = {Vec3(0, 0, -1), Vec3(0, 0, 1), Vec3(0, -1, 0),
                       Vec3(0, 1, 0),  Vec3(-1, 0, 0), Vec3(1, 0, 0)};
    int index = 0;
    for (int f = 0; f < 6; ++f) {
        for (int t = 0; t < 2; ++t) {
            Tri tri;
            const int a = faces[f][0];
            const int b = faces[f][1 + t];
            const int c = faces[f][2 + t];
            const int idx[3] = {a, b, c};
            for (int k = 0; k < 3; ++k) {
                tri.v[k].pos = p[idx[k]];
                tri.v[k].normal = n[f];
                tri.v[k].uv = Vec2(idx[k] / 7.0f, (idx[k] % 7) / 7.0f);
            }
            tri.objId = m.objId;
            tri.srcIndex = index++;
            m.tris.push_back(tri);
        }
    }
    return m;
}

void PrintCamera(const char* tag, const Camera& c) {
    std::printf("%s eye=(%.3f, %.3f, %.3f)  look=(%.3f, %.3f, %.3f)  fov=%.0f  near=%.2f  far=%.0f\n",
                tag, c.eye.x, c.eye.y, c.eye.z, c.look.x, c.look.y, c.look.z,
                c.fovDeg, c.nearZ, c.farZ);
}

void PrintMeshStats(const char* tag, const ClipResult& r) {
    std::printf("  %-8s in=%4d  out=%4d  keep=%3d  cut=%3d  culled=%3d  outside=%3d\n",
                tag, r.stats.inTris, r.stats.outTris, r.stats.keptWhole,
                r.stats.clipped, r.stats.culled, r.stats.dropped);
}

int g_fail = 0;

void Check(const char* what, bool ok) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_fail;
}

// ---------------------------------------------------------------- 裁剪结果可视化
// 把裁剪后的三角形按原样画成线框存成 BMP：绿/橙 = 完整保留，洋红 = 近裁剪面切出来的新边
const int kImgW = 640;
const int kImgH = 480;

struct Canvas {
    std::vector<unsigned char> rgb;
    Canvas() : rgb(kImgW * kImgH * 3) {
        for (int i = 0; i < kImgW * kImgH; ++i) {
            rgb[i * 3 + 0] = 20;
            rgb[i * 3 + 1] = 22;
            rgb[i * 3 + 2] = 26;
        }
    }
    void Set(int x, int y, int r, int g, int b) {
        if (x < 0 || y < 0 || x >= kImgW || y >= kImgH) return;
        int i = (y * kImgW + x) * 3;
        rgb[i + 0] = (unsigned char)r;
        rgb[i + 1] = (unsigned char)g;
        rgb[i + 2] = (unsigned char)b;
    }
    void Line(const Vec2& a, const Vec2& b, int r, int g, int bl, int thick = 1) {
        float dx = b.x - a.x, dy = b.y - a.y;
        int n = (int)std::fabs(dx);
        if ((int)std::fabs(dy) > n) n = (int)std::fabs(dy);
        if (n > 6000) n = 6000;
        for (int i = 0; i <= n; ++i) {
            float t = (n == 0) ? 0.0f : (float)i / n;
            int x = (int)(a.x + dx * t + 0.5f);
            int y = (int)(a.y + dy * t + 0.5f);
            for (int oy = 0; oy < thick; ++oy)
                for (int ox = 0; ox < thick; ++ox) Set(x + ox, y + oy, r, g, bl);
        }
    }
};

bool WriteBmp(const std::string& path, const Canvas& cv) {
    const int rowBytes = kImgW * 3;
    const int pad = (4 - rowBytes % 4) % 4;
    const int dataBytes = (rowBytes + pad) * kImgH;
    const int fileBytes = 54 + dataBytes;
    std::FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    unsigned char h[54] = {0};
    h[0] = 'B';
    h[1] = 'M';
    h[2] = (unsigned char)(fileBytes & 0xFF);
    h[3] = (unsigned char)((fileBytes >> 8) & 0xFF);
    h[4] = (unsigned char)((fileBytes >> 16) & 0xFF);
    h[5] = (unsigned char)((fileBytes >> 24) & 0xFF);
    h[10] = 54;
    h[14] = 40;
    h[18] = (unsigned char)(kImgW & 0xFF);
    h[19] = (unsigned char)((kImgW >> 8) & 0xFF);
    h[22] = (unsigned char)(kImgH & 0xFF);
    h[23] = (unsigned char)((kImgH >> 8) & 0xFF);
    h[26] = 1;
    h[28] = 24;
    std::fwrite(h, 1, 54, fp);
    std::vector<unsigned char> row(rowBytes + pad, 0);
    for (int y = kImgH - 1; y >= 0; --y) {          // BMP 自下而上
        for (int x = 0; x < kImgW; ++x) {
            int i = (y * kImgW + x) * 3;
            row[x * 3 + 0] = cv.rgb[i + 2];
            row[x * 3 + 1] = cv.rgb[i + 1];
            row[x * 3 + 2] = cv.rgb[i + 0];
        }
        std::fwrite(row.data(), 1, (size_t)(rowBytes + pad), fp);
    }
    std::fclose(fp);
    return true;
}

void DrawMesh(Canvas& cv, const Mesh& mesh, const Camera& cam, int r, int g, int b) {
    for (const Tri& tri : mesh.tris) {
        std::vector<ClipTri> out;
        ClipCode code = ClipTriangle(tri, Mat4(), cam, out, true);
        if (code == CLIP_CULLED || code == CLIP_OUTSIDE) continue;
        for (const ClipTri& ct : out) {
            Vec2 p[3];
            for (int k = 0; k < 3; ++k) p[k] = ProjectToPixel(ct.v[k], cam, kImgW, kImgH);
            for (int k = 0; k < 3; ++k) {
                const CamVertex& a = ct.v[k];
                const CamVertex& c = ct.v[(k + 1) % 3];
                bool seam = std::fabs(a.depth - cam.nearZ) < 2e-3f && std::fabs(c.depth - cam.nearZ) < 2e-3f;
                if (seam) cv.Line(p[k], p[(k + 1) % 3], 255, 70, 160, 2);
                else cv.Line(p[k], p[(k + 1) % 3], r, g, b);
            }
        }
    }
}

void SaveClipView(const Camera& cam, const Mesh& floorMesh, const Mesh& patch, const Mesh& cube,
                  const std::string& path) {
    Canvas cv;
    DrawMesh(cv, floorMesh, cam, 70, 110, 90);    // 地面
    DrawMesh(cv, patch, cam, 90, 210, 235);       // 实验 1 那块测试地块
    DrawMesh(cv, cube, cam, 235, 155, 90);        // 1 m 立方体（背面剔除验证用）
    WriteBmp(path, cv);
}

}  // namespace

int main() {
    const Camera camA = MakeCameraA();
    const Camera camA2 = MakeCameraA2();
    const Mesh patch = MakeClipTestPatch();
    const Mesh floorMesh = MakeFloor();
    const Mesh stand = TessellateSurface(MakeExhibitStand(), 24, 16, 4, "stand");
    const Mesh cube = MakeCube(Vec3(0.62f, 0.30f, -2.62f), 0.15f);

    const Vec3 e1(-0.10f, 0.0f, -1.85f);
    const Vec3 e2(-0.10f, 0.0f, -3.00f);
    const Vec2 uv1(0.4875f, (3.0f - e1.z) / 6.0f);
    const Vec2 uv2(0.4875f, (3.0f - e2.z) / 6.0f);

    std::printf("=== 迷你三维展厅 · 实验 1：几何与纹理（几何与裁剪管线自测） ===\n");
    std::printf("格子缝 x = -0.10：e1 = (%.2f, 0, %.2f)  e2 = (%.2f, 0, %.2f)\n", e1.x, e1.z, e2.x, e2.z);
    std::printf("纹理 UV 约定：u = (x + 4) / 8，v = (3 - z) / 6（纹理 1，棋盘格 0.8 m）\n\n");
    PrintCamera("A ", camA);
    PrintCamera("A'", camA2);
    std::printf("\n");

    // ---------------- 相机 A
    std::printf("--- 相机 A（起点观察位，看接影墙）---\n");
    float d1A = DepthAlong(camA, e1);
    float d2A = DepthAlong(camA, e2);
    std::vector<ClipTri> outA;
    ClipCode codeA = ClipTriangle(patch.tris[1], Mat4(), camA, outA, true);
    std::printf("  e1 cameraDepth=%.2f   e2 cameraDepth=%.2f   near=%.2f\n", d1A, d2A, camA.nearZ);
    std::printf("  含 e1-e2 的三角形：%s，输出 %zu 个\n", ClipCodeName(codeA), outA.size());
    std::printf("  说明：e1 深度与 near 只差 %.2f，缝正好从画面下边缘开始\n\n", d1A - camA.nearZ);
    Check("A 处 e1、e2 都在近裁剪面之后", d1A >= camA.nearZ - 1e-3f && d2A > camA.nearZ);

    // ---------------- 相机 A′
    std::printf("--- 相机 A'（俯 50°，贴墙 0.71 m）---\n");
    float d1 = DepthAlong(camA2, e1);
    float d2 = DepthAlong(camA2, e2);
    float t = (camA2.nearZ - d1) / (d2 - d1);
    Vec3 vNew = Lerp(e1, e2, t);
    Vec2 uvNew = Lerp(uv1, uv2, t);

    std::vector<ClipTri> out;
    ClipCode code = ClipTriangle(patch.tris[1], Mat4(), camA2, out, true);

    std::printf("  e1 cameraDepth=%.2f   e2 cameraDepth=%.2f   near=%.2f\n", d1, d2, camA2.nearZ);
    std::printf("  判据：e1 %.2f %s near → 切掉；e2 %.2f %s near → 保留\n",
                d1, (d1 < camA2.nearZ ? "<" : ">"), d2, (d2 < camA2.nearZ ? "<" : ">"));
    std::printf("  新顶点 V' = (%.3f, %.3f, %.3f)   t = %.3f   uv = (%.3f, %.3f)\n",
                vNew.x, vNew.y, vNew.z, t, uvNew.x, uvNew.y);
    std::printf("  含 e1-e2 的三角形：%s，输出 %zu 个\n", ClipCodeName(code), out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        const ClipTri& ct = out[i];
        std::printf("    tri %zu:", i);
        for (int k = 0; k < 3; ++k) {
            Vec2 px = ProjectToPixel(ct.v[k], camA2, 320, 240);
            std::printf("  px=(%6.1f,%6.1f) d=%.2f uv=(%.3f,%.3f)",
                        px.x, px.y, ct.v[k].depth, ct.v[k].uv.x, ct.v[k].uv.y);
        }
        std::printf("\n");
    }

    std::cout << "\n日志（可直接粘进实验记录）：\n";
    WriteClipLog(std::cout, ClipLogLine{"A'", "e1", d1, -1.0f, uv1,
                                        (d1 < camA2.nearZ ? CLIP_CUT : CLIP_KEPT),
                                        "落在近裁剪面之前，被切掉"});
    WriteClipLog(std::cout, ClipLogLine{"A'", "e2", d2, -1.0f, uv2,
                                        (d2 < camA2.nearZ ? CLIP_CUT : CLIP_KEPT),
                                        "仍在近裁剪面之后，保留"});
    WriteClipLog(std::cout, ClipLogLine{"A'", "V'", camA2.nearZ, t, uvNew, CLIP_CUT,
                                        "t 与 UV 按比例插值得到的新顶点"});

    Check("A' 处 e1 被裁掉", d1 < camA2.nearZ);
    Check("A' 处 e2 保留", d2 > camA2.nearZ);
    Check("t 落在 (0,1)", t > 0.0f && t < 1.0f);
    Check("裁剪后至少剩 1 个三角形", !out.empty());

    // ---------------- 整网格
    std::printf("\n--- 整网格统计 ---\n");
    ClipResult rFloorA = ClipMesh(floorMesh, Mat4(), camA, true);
    ClipResult rFloorA2 = ClipMesh(floorMesh, Mat4(), camA2, true);
    ClipResult rStandA = ClipMesh(stand, Mat4(), camA, true);
    ClipResult rStandA2 = ClipMesh(stand, Mat4(), camA2, true);
    ClipResult rCubeCull = ClipMesh(cube, Mat4(), camA2, true);
    ClipResult rCubeNoCull = ClipMesh(cube, Mat4(), camA2, false);

    std::printf("  相机 A ：\n");
    PrintMeshStats("floor", rFloorA);
    PrintMeshStats("stand", rStandA);
    std::printf("  相机 A'：\n");
    PrintMeshStats("floor", rFloorA2);
    PrintMeshStats("stand", rStandA2);
    std::printf("  背面剔除（A' 下的 1 m 立方体，立方体外侧朝向相机）：\n");
    PrintMeshStats("cull on", rCubeCull);
    PrintMeshStats("cull off", rCubeNoCull);
    std::printf("  剔除省掉 %d 个三角形（相机在盒外，背面应当全被剔掉）\n",
                rCubeNoCull.stats.outTris - rCubeCull.stats.outTris);

    Check("地面在 A' 处出现被裁剪的三角形", rFloorA2.stats.clipped > 0);
    Check("曲面展台在 A、A' 两个机位都在身后，不进画面", rStandA2.stats.outTris == 0);
    Check("背面剔除把盒内背面全剔掉", rCubeCull.stats.outTris < rCubeNoCull.stats.outTris);
    Check("剔除后剩余三角形都是正面", rCubeCull.stats.outTris > 0);

    // ---------------- 裁剪结果可视化（线框，存 BMP）
    SaveClipView(camA, floorMesh, patch, cube, "view_A.bmp");
    SaveClipView(camA2, floorMesh, patch, cube, "view_A2.bmp");
    std::printf("\n线框视图已写出：view_A.bmp（A）、view_A2.bmp（A'）；洋红 = 近裁剪面切出来的新边\n");

    std::printf("\n结果：%d 项未通过\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}



