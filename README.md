# MiniGallery — 迷你三维展厅 · 一器一世界

一个**完全在 CPU 上自行实现三维渲染管线**的课程项目。  
三件展品（青瓷瓶 · 陶壶 · 铜香炉）陈列在 B 样条自由曲面展台上，置于带纹理的接影墙前；棋盘格地面、可移动挡光板与可调点光源共同构成完整的实时光照 + 阴影 + 同相机 CPU 光追路径。

**无任何第三方图形库**：窗口/像素输出仅使用 MinGW + Win32 GDI。  
三维变换、视景体裁剪、背面剔除、扫描线光栅化、Z-buffer、Blinn-Phong 光照、阴影图 + PCF、纹理映射、射线—三角形求交与 BVH 光追，全部由本项目手写实现。

---

## 核心特性

- 自写 4×4 矩阵、视点矩阵、透视投影，右手系约定
- Sutherland–Hodgman 六面视体裁剪 + 背面剔除
- 重心坐标光栅化 + Z-buffer + 透视校正纹理插值
-  **Flat / Gouraud / Phong** 三种着色方式实时切换
- 光源视角阴影图（1024²）+ 3×3 PCF
-  Blinn-Phong 局部光照（高光、距离衰减）
-  **同相机 CPU 光追**：Möller–Trumbore 求交 + BVH 加速 + 一次漫反射回弹
-  三次 B 样条自由曲面展台（5×4 控制网）
- 三次 B 样条参观路线 S → ① → ② → ③ → A
- 右侧 800×600 主视图 + 300×600 UI/HUD + 二维导航地图（线段/圆/区域填充/平移缩放/面板裁剪）
- OBJ 模型加载，缺失时程序化几何自动兜底
- 统一日志输出（`obj / screen / cameraDepth / texSample / lightDepth / shadowDepth / bias / judgement`）

---

## 目录结构与四人分工



```
src/
├── Common.h               # 共享接口：数学、Mesh/Vertex、Framebuffer、Texture、
│                          #        光照/阴影、Renderer/Scene/NavMap/RayTraceScene/Canvas/App 类声明
│
├── GeometryClip.cpp       # 几何与裁剪管线
│                          #   - 三次 B 样条求值
│                          #   - 旋转体 / 圆环弧 / 圆管 / 三件展品
│                          #   - B 样条展台（5×4 控制网，外廓 3.0×1.3，面高 0.9）
│                          #   - 视体裁剪（Sutherland–Hodgman 六面）
│                          #   - 背面剔除判定 & 屏幕坐标变换
│
├── RasterTexture.cpp      # 光栅化管线
│                          #   - 扫描线 / 重心坐标光栅化
│                          #   - Z-buffer 深度测试 & 透视校正插值
│                          #   - Flat / Gouraud / Phong 着色分流
│                          #   - PPM/BMP 加载、程序化棋盘格/墙面/石材纹理
│
├── LightingShadowRT.cpp   # 光照、阴影与 CPU 光追
│                          #   - Blinn-Phong 局部光照 & 高光
│                          #   - 光源视角阴影图投影 & 3×3 PCF
│                          #   - 深度图可视化
│                          #   - Möller–Trumbore 射线—三角形求交
│                          #   - BVH 加速 & 一次漫反射回弹
│
└── SceneNavApp.cpp        # 场景与应用层
                           #   - OBJ 文件解析（v / vt / vn / f，负索引）
                           #   - 场景装配（展品/展台/接影墙/地面/挡光板）
                           #   - 参观路线 B 样条 & 停靠点
                           #   - 二维导航地图绘制（线段/圆/区域填充/平移缩放）
                           #   - Win32 + GDI 窗口、键鼠输入、UTF-8 中文标题
                           #   - HUD 状态条 / 日志输出 / 离屏出图 / main 入口
```

---

## 构建与运行

### 环境要求
- Windows 10/11，MinGW-w64（含 `g++`）

### 编译
```powershell
.\build.bat
# 输出：build\MiniGallery.exe
```

### 交互模式（窗口）
```powershell
.\build\MiniGallery.exe
```

### 快捷键

| 键 | 功能 |
|---|---|
| ← / → | 沿 B 样条参观路线前后移动 |
| Space | 暂停 / 继续自动漫游 |
| R | 回到起点 S |
| M | 开关右侧二维导航地图 |
| F | 循环切换 Flat / Gouraud / Phong 着色 |
| D | 切换光源深度图预览 |
| P | 同相机参数生成 CPU 光追图（320×240） |
| O | 一次间接光开关（光追路径） |
| 1 / 2 | 选择移动对象：点光源 / 挡光板 |
| WASD + QE | 移动所选对象 |
| , / . | 调整点光源强度 |
| \[ / \] | 调整阴影偏置 bias |
| B | 打印 7 个核心物体的统一日志 |
| H | 开关底部帮助条 |
| Esc | 退出 |

鼠标：左键拖动主视图环视（或地图面板平移），滚轮改变 FOV（或地图缩放）。

### 离屏出图（无窗口，自动出 BMP）
```powershell
# Phong 渲染 + 7 条统一日志
.\build\MiniGallery.exe --shot build\phong.bmp --shading 2 --route 1.0 --logs

# 光源深度图预览
.\build\MiniGallery.exe --shot build\depth.bmp --depth

# CPU 光追，路线参数 t=0.62
.\build\MiniGallery.exe --shot build\ray.bmp --ray --route 0.62
```

---

## 技术要点速记

| 约定 | 值 |
|---|---|
| 相机初始 | `eye=(0.5, 1.55, -1.05)`, `look=(1.2, 1.2, -3.0)`, `fov=60°`, `aspect=4:3`, `near=0.8`, `far=30` |
| 点光源 | 默认 `(0, 2.4, -1.2)`，强度可调 |
| 挡光板 | 1.0 × 0.9，`z=-2.0`，x 可调 |
| 阴影图 | 光源视角 `fov=95°`, `near=0.5`, `far=10`，1024²，默认 bias=0.0022 |
| 视体裁剪 | Sutherland–Hodgman 六面裁剪，输入 3 顶点最多输出 7 顶点 |
| 背面剔除 | 屏幕空间 area ≥ 0 视为背面 |
| Z-buffer | z ∈ [0, 1]，小者更近 |
| 光追 BVH | nth_element 中位数切分，叶节点 ≤ 6 三角形 |
| 光追采样 | 2×2 分层（spp=4），随机种子 20251217 |
| OUP / 输出编码 | 控制台 UTF-8；窗口中文标题走 `u82w()` 运行时转码，避免 MinGW 宽字符字面量编码问题 |

-
