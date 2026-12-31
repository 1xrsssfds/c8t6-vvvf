# -*- coding: utf-8 -*-
"""
DSC 磁链边界轨迹预览 —— 上位机侧模块。

与固件 Core/Src/dtc.c 的 DSC 核心入口分区（dsc_core_start / dsc_reference_entry）
同构：
  * 18 态（edges=18）：参考矢量经 (1+K)、√3(1−K) 变换后按 main/part 分区，
    边界半径 R(θ) = 1 / boundary(θ)，形成 6 重对称的十八边形（削角六边形）；
  * 6 态（edges=6）：正六边形，内切圆半径 1、外接圆半径 2/√3。

所有函数纯 Python、无第三方依赖；返回定子磁链平面内的 (x, y) 顶点列表，
逆时针排列、首尾不重复，尺度为边界本身（内切圆半径约 1）。
"""
from __future__ import annotations

import math

# 与 Core/Src/dtc.c 的 DSC_K_Q28 = 0.83 * 2^28 同源。
DSC_K = 0.83
_SQRT3 = math.sqrt(3.0)
_SQRT3_BY_2 = _SQRT3 / 2.0
# 入口分区单位向量表，与 dtc.c::s_entry_cs_q28 / s_entry_sn_q28 一致。
_ENTRY_CS = (1.0, 0.5, -0.5, -1.0, -0.5, 0.5)
_ENTRY_SN = (0.0, _SQRT3_BY_2, _SQRT3_BY_2, 0.0, -_SQRT3_BY_2, -_SQRT3_BY_2)

# 默认沿圆周采样点数（仅在找不到状态切换点时作为退化折线使用）。
TRAJECTORY_SAMPLES = 720


def dsc_entry(alpha, beta, reverse=False, is6=False):
    """与固件 dsc_core_start() 入口分区同构，返回 (state, boundary)。

    alpha/beta 为单位参考矢量在定子磁链平面的分量（模 1，Q28 浮点化）。
    reverse=True 时先旋转 −120° 再分区并重映射状态编号，与固件一致。
    """
    a, b = float(alpha), float(beta)
    if reverse:
        a, b = -0.5 * a - _SQRT3_BY_2 * b, -_SQRT3_BY_2 * a + 0.5 * b
    if is6:
        u, v = a, b
    else:
        u = (1.0 + DSC_K) * a + _SQRT3 * (1.0 - DSC_K) * b
        v = (1.0 + DSC_K) * b - _SQRT3 * (1.0 - DSC_K) * a
    if v > 0.0:
        if u > 0.0 and v < _SQRT3 * u:
            main = 0
        elif u < 0.0 and v <= -_SQRT3 * u:
            main = 2
        else:
            main = 1
    elif v < 0.0:
        if u < 0.0 and -v < -_SQRT3 * u:
            main = 3
        elif u > 0.0 and -v <= _SQRT3 * u:
            main = 5
        else:
            main = 4
    else:
        main = 0 if u >= 0.0 else 3
    x = _ENTRY_CS[main] * a + _ENTRY_SN[main] * b
    y = _ENTRY_CS[main] * b - _ENTRY_SN[main] * a
    part = 0
    if not is6:
        if y >= _SQRT3 * x:
            part = 2
        elif (2.0 - DSC_K) * y >= _SQRT3 * DSC_K * x:
            part = 1
    boundary = _SQRT3_BY_2 * x + 0.5 * y
    if not is6:
        if part == 1:
            boundary = y / DSC_K
        elif part == 2:
            boundary /= DSC_K
    state = (main + 1) if part == 0 else (7 + 2 * main + part - 1)
    if reverse:
        if state <= 6:
            state = 1 if state == 1 else 8 - state
        else:
            state = 25 - state
    return state, boundary


def dsc_boundary_radius(theta, edges=18):
    """方向 theta（弧度）处磁链边界半径：R(θ) = 1 / boundary(θ)。"""
    _, boundary = dsc_entry(math.cos(theta), math.sin(theta), False, int(edges) == 6)
    if boundary <= 1e-9:
        return 0.0
    return 1.0 / boundary


def _state_at_deg(deg, is6):
    rad = math.radians(deg)
    return dsc_entry(math.cos(rad), math.sin(rad), False, is6)[0]


def _transition_vertex(lo_deg, hi_deg, prev_state, is6):
    """二分求状态切换角，并返回切换点坐标 (x, y)。"""
    for _ in range(48):
        mid = 0.5 * (lo_deg + hi_deg)
        if _state_at_deg(mid, is6) == prev_state:
            lo_deg = mid
        else:
            hi_deg = mid
    deg = 0.5 * (lo_deg + hi_deg)
    rad = math.radians(deg)
    _, boundary = dsc_entry(math.cos(rad), math.sin(rad), False, is6)
    if boundary <= 1e-9:
        return None
    r = 1.0 / boundary
    return (r * math.cos(rad), r * math.sin(rad))


def build_dsc_trajectory(edges=18, samples=TRAJECTORY_SAMPLES):
    """生成 DSC 磁链边界顶点列表 [(x, y), ...]，逆时针、不重复首点。

    edges=18 返回 18 个顶点（内折十八边形）；edges=6 返回 6 个顶点（正六边形）。
    若状态切换点不足（异常输入），退回细采样折线以保持预览可用。
    """
    is6 = int(edges) == 6
    count = max(72, int(samples))
    verts = []
    # 从 0° 前一微小角度起步，使 0° 处的状态切换（首尾闭合顶点）也能被捕获。
    prev_deg = -1e-4
    prev_state = _state_at_deg(prev_deg, is6)
    for i in range(count + 1):
        deg = 360.0 * i / count
        state = _state_at_deg(deg, is6)
        if state != prev_state:
            vertex = _transition_vertex(prev_deg, deg, prev_state, is6)
            if vertex is not None:
                if not verts or math.hypot(vertex[0] - verts[-1][0],
                                           vertex[1] - verts[-1][1]) > 1e-6:
                    verts.append(vertex)
        prev_state = state
        prev_deg = deg
    if len(verts) > 2 and math.hypot(verts[0][0] - verts[-1][0],
                                     verts[0][1] - verts[-1][1]) < 1e-6:
        verts.pop()
    if len(verts) >= 3:
        return verts
    # 退化分支：均匀采样边界本身。
    fallback = []
    for i in range(count):
        rad = 2.0 * math.pi * i / count
        r = dsc_boundary_radius(rad, edges)
        fallback.append((r * math.cos(rad), r * math.sin(rad)))
    return fallback


def trajectory_radius_range(edges=18, samples=360):
    """返回边界半径 (最小, 最大)，用于界面提示当前轨迹尺度。"""
    radii = [dsc_boundary_radius(2.0 * math.pi * i / samples, edges)
             for i in range(samples)]
    return min(radii), max(radii)


if __name__ == "__main__":
    for edges in (18, 6):
        verts = build_dsc_trajectory(edges)
        lo, hi = trajectory_radius_range(edges)
        print("edges=%2d 顶点=%2d 半径范围=[%.4f, %.4f] 首点=(%.4f, %.4f)"
              % (edges, len(verts), lo, hi, verts[0][0], verts[0][1]))
