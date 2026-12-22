# -*- coding: utf-8 -*-
"""
资产生成脚本（非渲染核心）：生成 3 个 OBJ 展品与 3 张 PPM 纹理。
运行: python tools/gen_assets.py
输出: assets/vase.obj, pot.obj, censer.obj, wall.ppm, floor.ppm, stone.ppm
说明: 程序在 assets 缺失时会自动回退到 C++ 程序化几何体/纹理，因此本脚本产物可删除。
"""
import math, os, random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSETS = os.path.join(ROOT, "assets")
os.makedirs(ASSETS, exist_ok=True)


class Mesh:
    def __init__(self):
        self.v, self.n, self.uv, self.f = [], [], [], []

    def add(self, p, n, t):
        self.v.append(p)
        self.n.append(n)
        self.uv.append(t)
        return len(self.v) - 1

    def tri(self, a, b, c):
        self.f.append((a, b, c))

    def quad(self, a, b, c, d):
        self.tri(a, b, c)
        self.tri(a, c, d)

    def stats(self):
        return len(self.v), len(self.f)


def norm(v):
    l = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


def revolve(m, profile, seg=64, cap_bottom=True, cap_top=False):
    """profile: [(r,y)...] 由下到上；解析法线，逆时针外向。"""
    rings = []
    n = len(profile)
    for j, (r, y) in enumerate(profile):
        r0, y0 = profile[max(j - 1, 0)]
        r1, y1 = profile[min(j + 1, n - 1)]
        dr, dy = r1 - r0, y1 - y0
        radial = norm((dy, -dr, 0.0))
        ring = []
        for i in range(seg + 1):
            a = 2.0 * math.pi * i / seg
            ca, sa = math.cos(a), math.sin(a)
            p = (r * ca, y, r * sa)
            nr = (radial[0] * ca, radial[1], radial[0] * sa)
            ring.append(m.add(p, nr, (i / seg, j / (n - 1))))
        rings.append(ring)
    for j in range(n - 1):
        for i in range(seg):
            m.quad(rings[j][i], rings[j + 1][i], rings[j + 1][i + 1], rings[j][i + 1])
    if cap_bottom and profile[0][0] > 1e-5:
        r, y = profile[0]
        c = m.add((0, y, 0), (0, -1, 0), (0.5, 0.0))
        ring = []
        for i in range(seg + 1):
            a = 2.0 * math.pi * i / seg
            ring.append(m.add((r * math.cos(a), y, r * math.sin(a)), (0, -1, 0), (i / seg, 0)))
        for i in range(seg):
            m.tri(c, ring[i], ring[i + 1])
    if cap_top and profile[-1][0] > 1e-5:
        r, y = profile[-1]
        c = m.add((0, y, 0), (0, 1, 0), (0.5, 1.0))
        ring = []
        for i in range(seg + 1):
            a = 2.0 * math.pi * i / seg
            ring.append(m.add((r * math.cos(a), y, r * math.sin(a)), (0, 1, 0), (i / seg, 1)))
        for i in range(seg):
            m.tri(c, ring[i + 1], ring[i])


def torus_arc(m, center, R, r, a0, a1, su=28, sv=12, plane="xy"):
    """圆弧管道。plane='xy' 时环在 XY 平面，管半径 r。"""
    grid = []
    for i in range(su + 1):
        a = a0 + (a1 - a0) * i / su
        ca, sa = math.cos(a), math.sin(a)
        row = []
        for j in range(sv + 1):
            b = 2 * math.pi * j / sv
            cb, sb = math.cos(b), math.sin(b)
            if plane == "xy":
                p = (center[0] + (R + r * cb) * ca, center[1] + (R + r * cb) * sa, center[2] + r * sb)
                n = (cb * ca, cb * sa, sb)
            else:  # xz
                p = (center[0] + (R + r * cb) * ca, center[1] + r * sb, center[2] + (R + r * cb) * sa)
                n = (cb * ca, sb, cb * sa)
            row.append(m.add(p, n, (i / su, j / sv)))
        grid.append(row)
    for i in range(su):
        for j in range(sv):
            m.quad(grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1])


def tube(m, p0, p1, r0, r1, seg=20, caps=True):
    """两点之间的锥形圆管。"""
    w = norm((p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]))
    helper = (0, 1, 0) if abs(w[1]) < 0.9 else (1, 0, 0)
    u = norm((w[1] * helper[2] - w[2] * helper[1], w[2] * helper[0] - w[0] * helper[2],
              w[0] * helper[1] - w[1] * helper[0]))
    v = (w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0])
    rings = []
    for k, (c, r) in enumerate(((p0, r0), (p1, r1))):
        row = []
        for i in range(seg + 1):
            a = 2 * math.pi * i / seg
            ca, sa = math.cos(a), math.sin(a)
            p = (c[0] + r * (ca * u[0] + sa * v[0]), c[1] + r * (ca * u[1] + sa * v[1]),
                 c[2] + r * (ca * u[2] + sa * v[2]))
            row.append(m.add(p, (ca * u[0] + sa * v[0], ca * u[1] + sa * v[1], ca * u[2] + sa * v[2]),
                               (i / seg, k)))
        rings.append(row)
    for i in range(seg):
        m.quad(rings[0][i], rings[0][i + 1], rings[1][i + 1], rings[1][i])
    if caps:
        for ring, c, flip in ((rings[0], p0, True), (rings[1], p1, False)):
            ci = m.add(c, (0, 0, 0), (0.5, 0.5))
            m.n[ci] = norm(((-w[0] if flip else w[0]), (-w[1] if flip else w[1]), (-w[2] if flip else w[2])))
            for i in range(seg):
                if flip:
                    m.tri(ci, ring[i + 1], ring[i])
                else:
                    m.tri(ci, ring[i], ring[i + 1])


def transform_mesh(m, scale=1.0, rot_y=0.0, offset=(0, 0, 0), flip_normals=False):
    ca, sa = math.cos(rot_y), math.sin(rot_y)
    for k in range(len(m.v)):
        x, y, z = m.v[k]
        x, z = x * ca + z * sa, -x * sa + z * ca
        p = (x * scale + offset[0], y * scale + offset[1], z * scale + offset[2])
        nx, ny, nz = m.n[k]
        nx, nz = nx * ca + nz * sa, -nx * sa + nz * ca
        m.v[k] = p
        m.n[k] = norm((nx, ny, nz))
        if flip_normals:
            m.n[k] = (-m.n[k][0], -m.n[k][1], -m.n[k][2])


def write_obj(path, name, m):
    with open(path, "w", encoding="ascii") as f:
        f.write("# %s  generated by tools/gen_assets.py\n" % name)
        for p in m.v:
            f.write("v %.6f %.6f %.6f\n" % p)
        for t in m.uv:
            f.write("vt %.6f %.6f\n" % t)
        for n in m.n:
            f.write("vn %.6f %.6f %.6f\n" % n)
        for a, b, c in m.f:
            f.write("f %d/%d/%d %d/%d/%d %d/%d/%d\n" %
                    (a + 1, a + 1, a + 1, b + 1, b + 1, b + 1, c + 1, c + 1, c + 1))
    print("wrote", path, m.stats())


# ---------------- 青瓷瓶 ----------------
def make_vase():
    m = Mesh()
    prof = [(0.060, 0.000), (0.090, 0.015), (0.125, 0.070), (0.153, 0.150),
            (0.162, 0.225), (0.155, 0.295), (0.132, 0.360), (0.098, 0.415),
            (0.072, 0.455), (0.058, 0.495), (0.060, 0.540), (0.075, 0.575),
            (0.092, 0.600), (0.100, 0.615), (0.088, 0.618), (0.072, 0.600),
            (0.064, 0.570)]
    revolve(m, prof, seg=72, cap_bottom=True, cap_top=False)
    return m


# ---------------- 陶壶 ----------------
def make_pot():
    m = Mesh()
    prof = [(0.070, 0.000), (0.100, 0.020), (0.138, 0.070), (0.165, 0.140),
            (0.172, 0.210), (0.162, 0.280), (0.140, 0.345), (0.108, 0.400),
            (0.085, 0.435), (0.080, 0.465), (0.092, 0.478), (0.078, 0.482),
            (0.066, 0.462), (0.062, 0.430)]
    revolve(m, prof, seg=64, cap_bottom=True, cap_top=False)
    torus_arc(m, (0.170, 0.315, 0.0), 0.105, 0.020, -1.55, 1.55, su=32, sv=14, plane="xy")
    tube(m, (0.150, 0.285, 0.0), (0.330, 0.400, 0.0), 0.042, 0.026, seg=24, caps=True)
    return m


# ---------------- 铜香炉 ----------------
def make_censer():
    m = Mesh()
    prof = [(0.085, 0.075), (0.120, 0.082), (0.158, 0.105), (0.180, 0.150),
            (0.186, 0.200), (0.176, 0.240), (0.158, 0.262), (0.170, 0.272),
            (0.150, 0.276), (0.132, 0.250), (0.128, 0.210)]
    revolve(m, prof, seg=64, cap_bottom=True, cap_top=False)
    for ang in (math.radians(90), math.radians(210), math.radians(330)):
        ca, sa = math.cos(ang), math.sin(ang)
        tube(m, (0.115 * ca, 0.095, 0.115 * sa), (0.150 * ca, 0.000, 0.150 * sa), 0.030, 0.018, seg=16)
    for sx in (-1.0, 1.0):
        torus_arc(m, (0.150 * sx, 0.262, 0.0), 0.048, 0.014, 0.0, math.pi, su=20, sv=10, plane="xy")
    return m


# ---------------- 纹理 ----------------
def write_ppm(path, w, h, pix):
    with open(path, "wb") as f:
        f.write(b"P6\n%d %d\n255\n" % (w, h))
        f.write(bytes(pix))
    print("wrote", path, w, h)


def clamp8(x):
    return 0 if x < 0 else (255 if x > 255 else int(x + 0.5))


def smoothstep(t):
    return t * t * (3 - 2 * t)


def make_noise(seed, gw, gh):
    rnd = random.Random(seed)
    return [[rnd.random() for _ in range(gw + 1)] for _ in range(gh + 1)]


def noise_at(grid, gw, gh, u, v):
    x, y = u * gw, v * gh
    x0, y0 = int(x), int(y)
    fx, fy = smoothstep(x - x0), smoothstep(y - y0)
    x1, y1 = min(x0 + 1, gw), min(y0 + 1, gh)
    a = grid[y0][x0] * (1 - fx) + grid[y0][x1] * fx
    b = grid[y1][x0] * (1 - fx) + grid[y1][x1] * fx
    return a * (1 - fy) + b * fy


def make_wall_texture(w=512, h=384):
    g1 = make_noise(11, 8, 6)
    g2 = make_noise(23, 24, 16)
    g3 = make_noise(37, 64, 48)
    rnd = random.Random(20251217)
    strokes = [(rnd.random(), rnd.random(), 0.02 + rnd.random() * 0.10, rnd.random()) for _ in range(26)]
    pix = []
    for y in range(h):
        v = y / (h - 1)  # 0 顶部
        for x in range(w):
            u = x / (w - 1)
            # 宣纸底色，上浅下深
            base = 238 - 26 * v
            r, g, b = base, base + 2, base - 4
            # 远山：多层噪声阈值
            for layer, (amp, off, col) in enumerate(((0.16, 0.52, 18), (0.12, 0.60, 30), (0.08, 0.68, 44))):
                n = 0.55 * noise_at(g1, 8, 6, u, 0.3) + 0.30 * noise_at(g2, 24, 16, u, 0.2) + 0.15 * noise_at(g3, 64, 48, u, 0.1)
                ridge = off + (n - 0.5) * amp
                if v > ridge:
                    depth = min(1.0, (v - ridge) * 4.0)
                    r -= col * depth
                    g -= col * depth
                    b -= col * depth * 0.85
            # 淡月
            mx, my = 0.76 * w, 0.24 * h
            d = math.hypot(x - mx, y - my) / (0.085 * w)
            if d < 1.0:
                k = (1.0 - d) ** 2 * 0.55
                r, g, b = r * (1 - k) + 238 * k, g * (1 - k) + 240 * k, b * (1 - k) + 232 * k
            # 飞白笔触
            for su, sv, sl, sa in strokes:
                dy = v - sv
                if abs(dy) < 0.006:
                    sx = su + sa * dy * 3.0
                    ddx = abs(u - sx)
                    if ddx < sl * 0.5:
                        k = (1 - ddx / (sl * 0.5)) ** 2 * 0.35 * (0.5 + 0.5 * math.sin(u * 90))
                        r -= 70 * k
                        g -= 70 * k
                        b -= 66 * k
            # 细纹理
            n = noise_at(g3, 64, 48, u, v) - 0.5
            pix += [clamp8(r + n * 8), clamp8(g + n * 8), clamp8(b + n * 8)]
    write_ppm(os.path.join(ASSETS, "wall.ppm"), w, h, pix)


def make_floor_texture(w=256, h=256):
    g = make_noise(61, 32, 32)
    dark = (74, 76, 82)
    light = (176, 170, 158)
    pix = []
    for y in range(h):
        for x in range(w):
            cell = ((x * 2 // w) + (y * 2 // h)) & 1
            c = dark if cell else light
            n = (noise_at(g, 32, 32, x / w, y / h) - 0.5) * 26
            edge = 6 if (x % (w // 2) < 2 or y % (h // 2) < 2) else 0
            pix += [clamp8(c[0] + n - edge), clamp8(c[1] + n - edge), clamp8(c[2] + n - edge)]
    write_ppm(os.path.join(ASSETS, "floor.ppm"), w, h, pix)


def make_stone_texture(w=256, h=256):
    g1 = make_noise(71, 10, 10)
    g2 = make_noise(83, 40, 40)
    pix = []
    for y in range(h):
        for x in range(w):
            u, v = x / w, y / h
            n = 0.6 * noise_at(g1, 10, 10, u, v) + 0.4 * noise_at(g2, 40, 40, u, v)
            vein = abs(math.sin((u * 3.0 + n * 2.2) * math.pi))
            base = 118 + 40 * n - 30 * (1 - vein) ** 6
            pix += [clamp8(base), clamp8(base + 2), clamp8(base + 6)]
    write_ppm(os.path.join(ASSETS, "stone.ppm"), w, h, pix)


if __name__ == "__main__":
    write_obj(os.path.join(ASSETS, "vase.obj"), "qingci vase", make_vase())
    write_obj(os.path.join(ASSETS, "pot.obj"), "tao pot", make_pot())
    write_obj(os.path.join(ASSETS, "censer.obj"), "bronze censer", make_censer())
    make_wall_texture()
    make_floor_texture()
    make_stone_texture()
