# 迷你三维展厅 · 一器一世界

计算机图形学 PBL 课程项目仓库。围绕「一器一世界」主题构建可漫游的三维展厅，核心几何变换、视景体裁剪、光栅化、阴影图与 CPU 光线追踪均由 CPU 自行实现，窗口与像素输出使用 Win32 GDI（DIB 缓冲）与一键 MinGW 编译脚本，并支持资源缺失时的自动兜底。程序已实现并编译通过，离屏光栅化与 CPU 光追均已验证；三个对照实验留到后续阶段开展。

## 核心功能

- 自编 CPU 三维管线：模型/视点/投影矩阵变换、齐次空间 Sutherland-Hodgman 六面视体裁剪、视口变换、背面剔除、重心坐标扫描线光栅化、Z-buffer 深度消隐与透视校正插值。
- 多模式着色与阴影：支持 Flat / Gouraud / Phong 着色切换、PPM/BMP 纹理解码与程序化兜底纹理 + 双线性采样，以及 1024² ShadowMap + 3×3 PCF 深度比较与光源深度图预览。
- B 样条漫游与二维导航：沿三次 B 样条路线参观并支持暂停、回退与重置，右侧导航面板绘制路线线段、停靠点圆标记、可行走区域填充及二维平移缩放与裁剪。
- 同相机状态 CPU 光追：沿用当前相机与场景状态进行主射线求交（Möller–Trumbore + BVH 加速），支持直接光与一次漫反射回弹（固定随机种子 seed = 20251217），并支持统一日志输出。

## 目录结构与四人分工

```text

├── build.bat                         # MinGW + GDI 一键编译脚本
├── assets/                           # 资源（可缺失，自动兜底）
│   ├── vase.obj / pot.obj / censer.obj
│   └── wall.ppm / floor.ppm / stone.ppm
├── build/MiniGallery.exe             # 编译产物
├── tools/gen_assets.py               # 资源辅助脚本
└── src/
    ├── math3d.h                      # Vec2/3/4, Mat4, 视点/透视矩阵, 三次 B 样条 
    ├── geometry.{h,cpp}              # OBJ 解析与场景装配；旋转体/圆管/圆环建模，5×4 控制网 B 样条展台 (24×16) 
    ├── clip.{h,cpp}                  # 齐次空间 Sutherland-Hodgman 六面视体裁剪 + 视口变换 
    ├── raster.{h,cpp}                # 重心坐标扫描线光栅化, Z-buffer, 透视校正插值, 背面剔除, 阴影图光栅 
    ├── texture.{h,cpp}               # PPM/BMP 解码 + 程序化兜底纹理 + 双线性采样 
    ├── canvas.{h,cpp}                # Win32 DIB 像素缓冲, 键盘鼠标滚轮, 文本叠加 
    ├── navmap.{h,cpp}                # 线段/B 样条路线/圆停靠点/区域填充可行走区, 二维平移缩放面板裁剪 
    ├── lighting.{h,cpp}              # Blinn-Phong 局部光照, 1024² ShadowMap + 3×3 PCF 深度比较 
    ├── renderer.{h,cpp}              # 阴影 Pass → 彩色 Pass, Flat/Gouraud/Phong 切换, 统一日志 PixelLog 
    ├── scene.{h,cpp}                 # SceneState (相机/光源/挡光板/seed=20251217), 场景部件与 3 次 B 样条路线 
    ├── raytrace.{h,cpp}              # 射线-三角形求交 (Möller–Trumbore), BVH 加速, 直接光 + 一次漫反射回弹 
    └── main.cpp                      # 窗口循环, 键鼠/命令行交互, HUD 绘制, 离屏出图, 日志与回放 


```

## 快捷键

- ← / →：沿三次 B 样条参观路线移动
- Space：暂停 / 继续漫游
- R：回到起点 S
- M：开关二维导航地图（可行走区 8×6m / 路线 / 停靠点 S①②③A）
- F：循环切换 Flat → Gouraud → Phong 着色
- D：切换彩色画面 ↔ 光源深度图预览
- 1 / 2：选择移动目标：光源 / 挡光板
- WASD + Q/E：移动选中的光源或挡光板
- , / .：调光源强度（0.05 ~ 3.0）
- [ / ]：调阴影 bias（0.0002 ~ 0.02）
- P：同相机参数生成 CPU 光追 320×240 图
- O：一次漫反射间接光 开 / 关（seed 固定 20251217）
- B：触发统一日志打印
- H：开关帮助文字
- 鼠标左键拖动：主视角环视；在地图面板里平移
- 鼠标滚轮：主窗口调 FOV；在地图面板里缩放
- Esc：退出
