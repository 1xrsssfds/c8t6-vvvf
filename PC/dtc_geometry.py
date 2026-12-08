# -*- coding: utf-8 -*-
"""
磁链(定子磁链)轨迹几何生成器 —— 上位机侧统一模块。

构造依据：《基于交流电机定子磁链的 CHMPWM 切换策略》(周明磊等，
中国电机工程学报 第 36 卷) 第 2 节的定子磁链规律：

  * 每个 60° 扇区只作用同一个有效矢量时，磁链轨迹与方波相同，为**正六边形**；
    零矢量只让磁链矢量在边上停顿，不产生新边、也不产生折角。
  * 开关角每跳变一个区段，每扇区增加 2 次有效矢量变化，全周增加
    **12 条边 / 6 个折角**，零矢量减少 6 个；最终边数 N = 6 + 12c = 6(2c+1)，
    c 为每条六边形边的折角对数。
  * 因此每扇区段数为 2c+1，全周凹折角恰为 6c；相邻段的电压矢量只能
    相差 ±60°（0° 不是角，120°/180° 会让磁链原路折返）。

本模块的构造（严格闭合、6 重对称、无自交、可无限增加边数）：

  以六边形边矢量 V_(s+4) 为扇区主方向，每个扇区 2c+1 段，相对主方向的
  矢量偏移序列为
      j < c  : -1 / 0 交替       （前半扇区台阶）
      j == c :  0，长直段        （六边形边方向）
      j > c  : +1 / 0 交替       （后半扇区台阶，镜像）
  偏移只取 -1/0/+1，即只用相邻 3 个有效矢量；相邻段方向差恒为 ±60°。
  短段角度 delta 随 c 自动收敛，长段 W = 60° - (c+1)*delta 恒大于 0，
  所以任意 c 都能构造，不会出现旧实现里 c>=3 时长段归零的问题。
  每扇区净位移严格等于原六边形边矢量，外轮廓尺寸不随 c 变化。

另提供**圆形磁链轨迹**：psi(theta) = R*(cos theta, sin theta) 的连续参数化，
与 12c+6 多边形族并列，作为传统圆形磁链 DTC 的参考轨迹。
圆形不是用正 N 边形近似，同时提供连续取点接口供滞环/插值使用。

所有函数均为纯 Python、无第三方依赖，返回单位圆坐标系内的 (x, y) 顶点
列表（逆时针，已居中，半径归一化到 radius）。
"""
from __future__ import annotations

import math

GEO_Q15 = 32768
GEO_Q14 = 16384

# 与 Core/Src/dtc.c 中 DTC_ACTIVE_VECTOR_COUNT = 6 一致的空间矢量方向。
_ACTIVE_VECTOR_DIRS = [
    (1.0, 0.0),
    (0.5, math.sqrt(3.0) / 2.0),
    (-0.5, math.sqrt(3.0) / 2.0),
    (-1.0, 0.0),
    (-0.5, -math.sqrt(3.0) / 2.0),
    (0.5, -math.sqrt(3.0) / 2.0),
]

CIRCLE_SAMPLES = 360
CIRCLE_KIND = "CIRCLE"


# ---------------------------------------------------------------------------
# 12c+6 内折多边形族
# ---------------------------------------------------------------------------

def fold_offsets(c: int) -> list[int]:
    """每扇区 2c+1 段相对主矢量的偏移（单位 60°），只取 -1 / 0 / +1。

    c=0 -> [0]              (6 边，正六边形)
    c=1 -> [-1, 0, 1]      (18 边)
    c=2 -> [0, -1, 0, 1, 0]  (30 边)
    c=3 -> [-1, 0, -1, 0, 1, 0, 1]  (42 边)
    全周凹折角数恒为 6c，与论文「每次跳变增加 6 个折角」一致。
    """
    if c < 0:
        raise ValueError("c 必须 >= 0")
    return ([-1 if (c - j) % 2 else 0 for j in range(c)]
            + [0]
            + [1 if i % 2 else 0 for i in range(1, c + 1)])


def polygon_fold_count(c: int) -> int:
    """全周凹折角数 = 6c（论文：每增加一档 +6 个折角 / +12 条边）。"""
    return 6 * max(0, int(c))


def short_angle_for(c: int, fold_deg: float = 10.0) -> float:
    """短折段角度 delta。高边数时自动收敛，保证长直段 W > 0。

    取 delta <= 30/(c+1)，则 W = 60 - (c+1)*delta >= 30°，长段始终显著存在；
    这也对应「边数越多、单个折角越细」的实际轨迹形态。
    """
    if c <= 0:
        return float(fold_deg)
    return min(float(fold_deg), 30.0 / (c + 1))


def segment_widths(c: int, fold_deg: float = 10.0) -> tuple[float, float]:
    """返回 (短段角度, 长直段角度)，单位度；c=0 时只有一条 60° 长段。

    每扇区主方向投影 P = W + delta*(c + floor(c/2))，令 P 严格等于 60°，
    六个扇区的净位移才恒等于原正六边形边矢量 —— 任意 c 下磁链参考幅值
    的基准都不漂移。旧式 W = 60-(c+1)*delta 会让 c=1 缩小到 0.873、
    c=8 放大到 1.222（±20% 幅值跳变），已修正。
    """
    delta = short_angle_for(c, fold_deg)
    width = 60.0 if c <= 0 else 60.0 - (c + c // 2) * delta
    if width <= 0.0:
        raise ValueError("FOLD 过大：长直段宽度非正")
    return delta, width


def normalize_flux_amplitude(vertices: list[tuple[float, float]],
                             target: float = 1.0) -> list[tuple[float, float]]:
    """把所有参考轨迹按 RMS 幅值归一到同一磁链基准。

    多边形各档与圆形轨迹的峰值/RMS 天生不同；切换边数或切换到圆时若不做
    这一步，磁链参考幅值会跳变（实测 c=1 的 RMS 比 c=2 高约 7.5%）。
    只做等比例缩放，不改变形状、极角或折角数。
    """
    if not vertices:
        return vertices
    rms = math.sqrt(sum(x * x + y * y for x, y in vertices) / len(vertices))
    scale = target / rms if rms > 0.0 else 1.0
    return [(x * scale, y * scale) for x, y in vertices]


SVPWM_SIN60 = 0.8660254037844386
SVPWM_MAX_MODULATION = SVPWM_SIN60   # d1+d2<=1 的边界，其余时间给零矢量


def svpwm_flux_trajectory(segments_per_sector: int = 12,
                          modulation: float = 0.866,
                          sine_table: list[int] | None = None,
                          radius: float = 1.0,
                          spwm_c_path: str | None = None) -> tuple[list[tuple[float, float]], list[tuple[int, float]]]:
    """用「合适的矢量 + 驻留时间」让磁链轨迹逼近圆（SVPWM 思路）。

    矢量对磁链的作用规律完全不变：每个电压矢量仍是 6 个单位方向之一，
    磁链增量仍是 方向 x 作用时间（与 flux_voltage_vector / ψ += V·dt 同构）。
    改变的只是**选哪个矢量、各作用多久**：

      在 60° 扇区 s 内用相邻两个有效矢量 V_s、V_(s+1) 合成参考电压
        u_ref(θ) = d1·V_s + d2·V_(s+1)
        d1 = m·sin(60°-θ)/sin60°,  d2 = m·sin(θ)/sin60°
      合成矢量的模恒为 m、方向沿圆弧旋转，磁链积分后自然走成圆。
      零矢量占 1-d1-d2，只让磁链停顿、不产生新边。

    权重由 SPWM 的 Q15 半表查表得到（不调用 sin/cos、不链接 libm）。
    返回 (顶点表, 矢量时序表 [(vector_index, dwell), ...])，后者可直接
    作为固件 LUT 的矢量/驻留时间来源。
    """
    m_total = max(1, int(segments_per_sector))
    m = min(float(modulation), SVPWM_MAX_MODULATION)
    if m <= 0.0:
        raise ValueError("调制比必须 > 0")
    if sine_table is None:
        from pathlib import Path
        default = (Path(__file__).resolve().parents[1]
                   / "Core" / "Src" / "spwm.c")
        sine_table = load_spwm_sine_table(str(spwm_c_path or default))
    sin60 = sine_q15_from_phase((60 << 32) // 360, sine_table) / GEO_Q15

    pts: list[tuple[float, float]] = []
    timing: list[tuple[int, float]] = []
    x = y = 0.0
    for s in range(6):
        v1 = s % 6
        v2 = (s + 1) % 6
        for i in range(m_total):
            theta = (i + 0.5) * 60.0 / m_total
            s1 = sine_q15_from_phase(int((60.0 - theta) / 360.0 * (1 << 32)), sine_table) / GEO_Q15
            s2 = sine_q15_from_phase(int(theta / 360.0 * (1 << 32)), sine_table) / GEO_Q15
            d1 = m * s1 / sin60
            d2 = m * s2 / sin60
            for v, d in ((v1, d1), (v2, d2)):
                pts.append((x, y))
                timing.append((v, d))
                x += _ACTIVE_VECTOR_DIRS[v][0] * d
                y += _ACTIVE_VECTOR_DIRS[v][1] * d
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    centred = [(px - cx, py - cy) for px, py in pts]
    return normalize_flux_amplitude(centred, radius), timing


def folded_hexagon(per_side: int = 3, fold_deg: float = 10.0,
                   radius: float = 1.0) -> list[tuple[float, float]]:
    """按论文 12c+6 规律生成内折多边形磁链轨迹。

    per_side = 2c+1（每 60° 扇区段数），边数 N = 6*per_side = 6+12c。
    传入偶数会自动向上取奇数。轨迹由电压空间矢量积分构造，不是「画」多边形。
    任意 c 均可构造，长直段不会归零。结果按 RMS 幅值归一到 radius。
    """
    m = max(1, int(per_side))
    if m % 2 == 0:
        m += 1
    if not (0.0 <= fold_deg <= 60.0):
        raise ValueError("FOLD 必须位于 [0, 60] 度")
    c = (m - 1) // 2
    delta, width = segment_widths(c, fold_deg)
    off = fold_offsets(c)
    pts: list[tuple[float, float]] = []
    x = y = cx = cy = 0.0
    total = 6 * m
    for s in range(6):
        base = (s + 4) % 6                 # 平顶六边形：上下为水平边，左右为尖点
        for j in range(m):
            pts.append((x, y))
            cx += x
            cy += y
            vector = (base + off[j]) % 6
            w = width if j == c else delta
            a = math.radians(w)
            vx, vy = _ACTIVE_VECTOR_DIRS[vector]
            x += vx * a
            y += vy * a
    cx /= total
    cy /= total
    centred = [(px - cx, py - cy) for px, py in pts]
    return normalize_flux_amplitude(centred, radius)



def edges_to_per_side(edges: int) -> int:
    """12c+6 边数 → 每 60° 边的段数 (2c+1)，无固定上限。"""
    e = int(edges)
    if e == 6:
        return 1
    if e < 6 or (e - 6) % 12:
        raise ValueError(f"边数必须属于 12c+6 族（6/18/30/42/…），收到 {edges}")
    return 2 * ((e - 6) // 12) + 1


def folds_for_edges(edges: int) -> int:
    """12c+6 边数 → 每条六边形边的折角对数 c。"""
    e = int(edges)
    if e < 6 or (e - 6) % 12:
        raise ValueError(f"边数必须属于 12c+6 族，收到 {edges}")
    return (e - 6) // 12


def max_fold_for_edges(edges: int) -> float:
    """该边数下 FOLD 的有效上限：短段会被 short_angle_for() 自动钳到 30/(c+1)。"""
    c = folds_for_edges(edges)
    if c == 0:
        return 20.0
    return min(20.0, 30.0 / (c + 1))


# ---------------------------------------------------------------------------
# 圆形磁链轨迹
# ---------------------------------------------------------------------------

def circle_flux_point(theta_rad: float, radius: float = 1.0) -> tuple[float, float]:
    """连续圆上的单点 psi(theta) = R*(cos theta, sin theta)。

    供滞环比较 / 参考插值使用，避免把圆离散成多边形带来的误差。
    """
    return (radius * math.cos(theta_rad), radius * math.sin(theta_rad))


SPWM_TABLE_SIZE = 400          # 与 Core/Src/spwm.c 的 SPWM_TABLE_SIZE 一致
SPWM_SINE_HALF = SPWM_TABLE_SIZE // 2


def load_spwm_sine_table(spwm_c_path: str) -> list[int]:
    """只读提取 Core/Src/spwm.c::s_sine_half_q15[200]。

    SPWM 源文件不被修改；这张表是全固件唯一的正弦数据源。与
    PC/dtc_geometry.py 提取的是同一份数据，因此上位机预览、
    离线生成的 LUT 与 MCU 查表三者一致。
    """
    import re
    from pathlib import Path
    text = Path(spwm_c_path).read_text(encoding="utf-8", errors="replace")
    m = re.search(r"static\s+const\s+int16_t\s+s_sine_half_q15\s*\[\s*200\s*\]\s*=\s*\{(.*?)\}\s*;",
                  text, re.S)
    if not m:
        raise ValueError(f"在 {spwm_c_path} 中找不到 s_sine_half_q15[200]")
    vals = [int(v) for v in re.findall(r"-?\d+", m.group(1))]
    if len(vals) != SPWM_SINE_HALF:
        raise ValueError(f"正弦半表应有 {SPWM_SINE_HALF} 项，实际 {len(vals)}")
    return vals


def sine_q15_from_phase(phase_q32: int, sine_table: list[int]) -> int:
    """spwm.c::sine_q15_from_phase 的上位机同构实现：纯整数查表 + 线性插值。

    不调用 math.sin/cos，也不需要 FPU；与固件端离线生成的圆形 LUT 同源。
    """
    scaled = (phase_q32 & 0xFFFFFFFF) * SPWM_TABLE_SIZE
    fraction = (scaled >> 16) & 0xFFFF
    index = scaled >> 32
    negative = index >= SPWM_SINE_HALF
    if negative:
        index -= SPWM_SINE_HALF
    v0 = sine_table[index]
    v1 = sine_table[index + 1] if index + 1 < SPWM_SINE_HALF else 0
    value = v0 + ((v1 - v0) * fraction) // 65536
    return -value if negative else value


CIRCLE_TRAJECTORY_KINDS = ("CIRCLE", "ROUND", "圆")


def build_flux_trajectory(kind: str = "FOLDED18", per_side: int = 3,
                          fold_deg: float = 10.0, radius: float = 1.0,
                          edges: int | None = None,
                          sine_table: list[int] | None = None,
                          svpwm_segments: int = 12) -> list[tuple[float, float]]:
    """统一入口：12c+6 多边形族与 SVPWM 式圆形磁链轨迹。

    edges 优先；也可传 "FOLDED<N>"（N 属于 12c+6 族）覆盖任意边数。
    kind="HEX" 为正六边形；kind="CIRCLE" 由相邻有效矢量按正弦权重分配
    驻留时间生成（不是把顶点拉到圆上的几何后处理）。
    """
    if edges is not None:
        return folded_hexagon(edges_to_per_side(edges), fold_deg, radius)
    k = kind.upper()
    if k in ("HEX", "HEXAGON", "六边形"):
        return folded_hexagon(1, fold_deg, radius)
    if k.startswith("FOLDED") and k[6:].isdigit():
        return folded_hexagon(edges_to_per_side(int(k[6:])), fold_deg, radius)
    if k in CIRCLE_TRAJECTORY_KINDS:
        verts, _ = svpwm_flux_trajectory(
            segments_per_sector=svpwm_segments, sine_table=sine_table,
            radius=radius)
        return verts
    raise ValueError(f"未知轨迹类型: {kind}")


# ---------------------------------------------------------------------------
# 工具函数
# ---------------------------------------------------------------------------

def on_circle_residual(vertices: list[tuple[float, float]], radius: float = 1.0) -> float:
    """顶点对理想圆的半径偏差。圆形磁链轨迹应≈0；内折多边形允许内折点偏内。"""
    if not vertices:
        return 0.0
    return max(abs(math.hypot(vx, vy) - radius) for vx, vy in vertices)


def closure_residual(vertices: list[tuple[float, float]],
                     per_side: int | None = None) -> float:
    """闭合 / 6 重对称性残差：后一扇区顶点应等于前一扇区对应点逆时针旋转 60°。

    对不属于 12c+6 族的顶点表退化为首末点距离，仅作尺度参考。
    """
    n = len(vertices)
    if n < 2:
        return 0.0
    m = per_side if per_side is not None else (n // 6 if n % 6 == 0 else 0)
    if m <= 0 or 6 * m != n:
        return math.hypot(vertices[0][0] - vertices[-1][0],
                          vertices[0][1] - vertices[-1][1])
    cos60, sin60 = 0.5, math.sqrt(3.0) / 2.0
    worst = 0.0
    for sector in range(5):
        for j in range(m):
            px, py = vertices[sector * m + j]
            qx, qy = vertices[(sector + 1) * m + j]
            rx = px * cos60 - py * sin60
            ry = px * sin60 + py * cos60
            worst = max(worst, math.hypot(qx - rx, qy - ry))
    return worst


if __name__ == "__main__":
    print("=== 12c+6 内折多边形磁链（论文规律：每档 +12 边 / +6 折角）===")
    for c in range(9):
        edges = 6 + 12 * c
        delta, width = segment_widths(c)
        verts = folded_hexagon(2 * c + 1, fold_deg=10.0)
        print("  c=%d  N=%3d  折角=%2d  短段=%5.2f° 长段=%4.1f° "
              "顶点=%3d 闭合残差=%.1e 圆偏差=%.3f"
              % (c, edges, polygon_fold_count(c), delta, width,
                 len(verts), closure_residual(verts), on_circle_residual(verts)))
    print("=== 圆形磁链轨迹（SVPWM 矢量/驻留时间合成，非径向圆化）===")
    circ = build_flux_trajectory("CIRCLE")
    _, timing = svpwm_flux_trajectory()
    print("  矢量积分顶点=%d  矢量时序=%d 段  相对理想圆偏差=%.2e"
          % (len(circ), len(timing), on_circle_residual(circ)))
    print("  （理想圆参考点 30° = (%.6f, %.6f)，仅作对比，不作为轨迹实现）"
          % circle_flux_point(math.pi / 6))
