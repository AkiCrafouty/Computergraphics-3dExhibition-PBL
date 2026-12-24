# 徐 · 几何与裁剪管线（独立自测模块）

> 这个目录是徐单独维护的**自测量子模块**：自带 `main`、不依赖 `Common.h`，用于单独验证视锥裁剪、背面剔除与 B 样条曲面求值。
> 团队正式管线是 `src/core/GeometryClip.cpp`（`mg` 命名空间，由根 `build.bat` 一起编译）；本目录**不参与**根构建。

只做一件事：把世界坐标的三角形变成**相机坐标系下、已在视锥内裁剪好的三角形**，位置、法线、UV 都已插值，背面已剔除。

## 文件

| 文件 | 说明 |
|---|---|
| `geom.h` / `geom.cpp` | 模块本体：向量矩阵、相机、视锥裁剪、背面剔除、B 样条曲面、场景素材、日志（命名空间 `exhibit`） |
| `demo_exp1.cpp` | 实验 1 自测：跑 A / A′ 两个机位，打印裁剪日志、断言，并输出线框 BMP |
| `build_standalone.bat` | 单独编译（MSVC），输出 `demo.exe` |

## 编译与运行

```bat
build_standalone.bat
demo.exe
```

只用 MSVC（`cl /utf-8`，源码为 UTF-8）。脚本里的 `VCVARS` 改成自己机器的 `vcvars64.bat` 路径。

## 对外接口

```cpp
// 拿裁剪后的三角形去光栅化
ClipResult ClipMesh(const Mesh& mesh, const Mat4& model, const Camera& cam, bool cullBackface = true);

// 相机坐标 → 像素坐标（FB 原点左上，y 向下）
Vec2 ProjectToPixel(const CamVertex& cv, const Camera& cam, int fbW, int fbH);

// 曲面采样成网格
Mesh TessellateSurface(const BSplineSurface& surf, int segU, int segV, int objId, const std::string& name);
```

`ClipTri` 里每个顶点带 `pos`（相机坐标）、`normal`、`uv`、`depth = -z`；透视校正用的 `1/w` 即 `1/depth`。

约定：

- 三角形绕序：逆时针为正面，背面剔除按屏幕空间有向面积判断。
- 裁剪在相机坐标系做，6 个面依次是近裁剪面、远裁剪面、左右上下；`t = d0 / (d0 - d1)`，位置、法线、UV 用同一个 `t` 线性插值。
- 纹理 UV 约定：地面 `u = (x + 4) / 8`、`v = (3 - z) / 6`（格子 0.8 m）。

## 实验 1 复跑

```bat
demo.exe > log_A_A2.txt
```

日志字段与计划书 3.1 一致（`screen / obj / cameraDepth / t / uv / code`），可直接粘进实验记录。当前实测：

| 项 | A | A′ |
|---|---|---|
| e1 = (−0.10, 0, −1.85) 相机深度 | 0.80（正好压在近裁剪面上） | 0.47 → 被切掉 |
| e2 = (−0.10, 0, −3.00) 相机深度 | 1.87 | 1.16 → 保留 |
| 新顶点 V′ | — | (−0.100, 0, −2.403)，t = 0.480，UV = (0.488, 0.900) |

A′ 下整张地面（176 tri）输出 17 个、被裁 9 个；曲面展台在 A、A′ 都落在相机身后，所以实验 1 只动地面。背面剔除用 1 m 立方体验证：开剔除 3 个三角形，关掉 16 个，省 13 个。

## 自测项（`0 项未通过` 才算过）

1. A 处 e1、e2 都在近裁剪面之后；
2. A′ 处 e1 被裁、e2 保留、t ∈ (0,1)；
3. 裁剪后至少剩 1 个三角形；
4. 地面在 A′ 处出现裁剪；
5. 背面剔除把盒内背面全剔掉，且仍有正面留下。

运行后还会在目录下生成 `view_A.bmp` / `view_A2.bmp`，洋红线即近裁剪面切出来的新边，可直接用于实验记录配图。
