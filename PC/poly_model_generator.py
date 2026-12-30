# -*- coding: utf-8 -*-
from __future__ import annotations
# 开关角多项式与 LUT 分段拟合器

import csv
import os
import glob
import re
import struct
import zlib
from collections import OrderedDict

VERBOSE = False
_LOG_SINK = None


def set_log_sink(sink, verbose=False):
    # 保存上位机日志回调
    global _LOG_SINK, VERBOSE
    _LOG_SINK = sink
    VERBOSE = bool(verbose)


def _log(*args, **kwargs):
    if _LOG_SINK is not None:
        _LOG_SINK(" ".join(str(a) for a in args))
    elif VERBOSE:
        print(*args, **kwargs)


_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 开关角 CSV 目录
CSV_DIR = os.path.join(_ROOT, "switchangle")
M_STEP = 0.001
GAP_FACTOR = 2.5
# 角度 Q14 定点，1 << Q_SHIFT 对应 90 度，量化步长 90/16384 度
# (uint32_t)(x - x0) << q_shift 不得溢出 uint32，故 Q_SHIFT <= 15
Q_SHIFT = 14
SCALE = 1 << Q_SHIFT

# 归一化查表坐标上界；段边界 b[] 为 uint16_t 右开区间，LUT 段右界比末采样点大 1，
# 重合边界再 +1 修正，故最大边界不超过 C+2 <= 65535，取 C = 65531
Q16_COORD_MAX = 65531

TOL_DEG = 0.05
ERR_MAX = 0.05     # 与 TOL_DEG 一致的最大允许误差（度）
JUMP_DEG = 0.5     # 跳变检测阈值（度），解支切换可低至 0.5 度
JUMP_FACTOR = 8.0
MIN_PTS = 6
MERGE_EPS = 0.002
POLY_DEG = 5       # 多项式最高阶

# 每段试遍 0..POLY_DEG 阶多项式与原始点直存，按 C 端整数语义计算误差：
# 过滤误差超过 ERR_MAX 的策略，在达标者中取体积最小者；多项式全部超差时取 LUT。
# 段边界由跳变、电平与递归误差断点决定
STRATEGY_MIN_DEGREE = 0   # 最低拟合阶，0 为段内常数
MAX_SPLIT_DEPTH = 8       # LUT 段细分换多项式的最大递归深度
LUT_M_BYTES = 4           # LUT 中 Q16 m 坐标字节数
LUT_A_BYTES = 2           # LUT 中 Q14 角度字节数
SEG_BOUNDARY_BYTES = 2    # 每段边界 b[] 一项字节数
LUT_SEG_OVERHEAD = 4      # 每段 lut_off[] 与 lut_n[] 各一项字节数

# 调制比全局 Q16 映射范围；(min, max) 裁剪范围外的点。
# 锁定为固件计算型策略的调制比域，与 app_switchangle.c 的 m_q_cap 83492 (≈1.274) 配套
GLOBAL_M_RANGE = (0.0, 1.273)

# 生成物中调制比统一为 Q16 无符号整数，1 LSB = 1/65536
POLY_M_Q = 16
POLY_M_ONE = 1 << POLY_M_Q

# 生成指定 bank 的白名单，顺序即 enum id；None 表示全部 CSV
OUTPUT_BANKS = None

# 每个 CSV 按自身有效调制比范围建立局部拟合域 [0,1]，步长由真实采样间隔推断；
# 输出前换算回全局 Q16 坐标
ADAPTIVE_FIT = True
# 为 None 时从 m 序列中位数间隔推断采样步长
ADAPTIVE_STEP = None
# 文件 m 跨度小于该值时使用全局坐标
ADAPTIVE_MIN_SPAN = 1e-6

# 系数存储类型自动选择，int16_t 优先，超出范围时回退 int32_t
COEFF_TYPE_OVERRIDE = None
COEFF_TYPE_LIMITS = {"int16_t": 32767, "int32_t": 2147483647}
COEFF_TYPE_BITS = {"int16_t": 16, "int32_t": 32}



def load(csv_file):
    import numpy as np  # 仅离线拟合时导入
    m_list, a_lists, s_lists = [], [], []
    with open(csv_file, 'r', encoding='utf-8-sig') as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            raise ValueError(f"CSV 文件 {csv_file} 为空")
        clean_header = [h.strip().lower() for h in header]
        try:
            idx_m = clean_header.index('m')
        except ValueError:
            raise ValueError(f"找不到列 'm'。表头: {header}")
        idx_a = [i for i, h in enumerate(clean_header) if h.startswith('a')]
        idx_s = [i for i, h in enumerate(clean_header) if h.startswith('s')]
        _log(f"[{os.path.basename(csv_file)}] 解析表头成功: m(列{idx_m}), a列{idx_a}, s列{idx_s}")
        for row in reader:
            if not row or not any(cell.strip() for cell in row):
                continue
            try:
                m_list.append(float(row[idx_m]))
                a_lists.append([float(row[i]) for i in idx_a])
                if idx_s:
                    s_lists.append([int(float(row[i])) for i in idx_s])
            except (ValueError, IndexError):
                continue
    m = np.array(m_list, dtype=float)
    A = np.array(a_lists, dtype=float)
    S = np.array(s_lists, dtype=int) if idx_s else None
    if len(m) == 0:
        raise ValueError(f"CSV 文件 {csv_file} 中没有有效数据行")
    o = np.argsort(m)
    return m[o], A[o], (S[o] if S is not None else None)


def find_blocks(x, m_span, step=None):
    import numpy as np  # 仅离线拟合时导入
    if len(x) < 2:
        return [(0, len(x) - 1)]
    d = np.diff(x)
# x 为归一化拟合域坐标；step 为该文件采样步长，m_span 为归一化跨度，
# 使阈值恒为 GAP_FACTOR 个采样步宽
    if step is None:
        step = M_STEP
    thr = (step * GAP_FACTOR) / m_span
    idx = np.where(d > thr)[0]
    blocks, start = [], 0
    for i in idx:
        blocks.append((start, i))
        start = i + 1
    blocks.append((start, len(x) - 1))
    return blocks


def jump_brk(x, c):
    import numpy as np  # 仅离线拟合时导入
    d = np.abs(np.diff(c))
    if len(d) == 0:
        return []
    thr = max(JUMP_DEG, JUMP_FACTOR * np.median(d))
    k = np.where(d > thr)[0]
    return ((x[k] + x[k + 1]) / 2).tolist()


def rec_brk(x, y, out):
    import numpy as np  # 仅离线拟合时导入
    stack = [(0, len(x))]
    while stack:
        lo, hi = stack.pop()
        n = hi - lo
        if n < 2 * MIN_PTS:
            continue
        xs, ys = x[lo:hi], y[lo:hi]
        deg = min(POLY_DEG, n - 1)
# 中心化后拟合，降低 Vandermonde 矩阵条件数
        xc = xs - xs.mean()
        p = np.polyfit(xc, ys, deg)
        e = np.abs(np.polyval(p, xc) - ys)
        if e.max() <= TOL_DEG:
            continue
        k = int(np.argmax(e))
        k = min(max(k, MIN_PTS), n - MIN_PTS)
        out.add(float(xs[k]))
        stack.append((lo, lo + k + 1))
        stack.append((lo + k, hi))


def detect_state_breaks(x, S):
    import numpy as np  # 仅离线拟合时导入
    breaks = set()
    if S is None or len(S) < 2:
        return breaks
    for k in range(len(x) - 1):
        if np.any(S[k] != S[k + 1]):
            breaks.add((x[k] + x[k + 1]) / 2.0)
    return breaks


def merge(b, eps=None):
    """eps 是拟合域坐标下的最小可分辨段宽；自适应模式下按文件自身跨度给出。"""
    if eps is None:
        eps = MERGE_EPS
    b = sorted(set(b))
    r = []
    for v in b:
        if r and v - r[-1] < eps:
            continue
        r.append(v)
    return r


def fit_seg(x, y, x0, x1, deg=None):
    """在一个段上拟合 5 阶多项式系数(按 u 升幂, u=(x-x0)/(x1-x0))。

    与 C 端 eval_raw()/eval_angle_q32() 位级对齐：
      * 目标角度先钳位到 [0,90]，与 C 端 min(val, Q32_90) 一致。
      * 单点段 / x0==x1 退化段：直接输出常数系数。
      * u 在 [0,1] 归一化后拟合，不做中心化缩放。
    """
    import numpy as np  # 仅离线拟合时导入
    n = len(x)
    if n == 0:
        return [0.0] * 6
    yn_all = np.clip(np.asarray(y, dtype=float), 0.0, 90.0) / 90.0
    if n == 1 or x1 <= x0:
        c = [0.0] * 6
        c[0] = float(yn_all[0])
        return c
    u = (x - x0) / (x1 - x0)
    d = min(POLY_DEG if deg is None else deg, n - 1)
    d = max(STRATEGY_MIN_DEGREE, d)
    if d == 0:
# 0 阶段取算术平均并量化为常数系数
        c = [0.0] * 6
        c[0] = float(np.mean(yn_all))
        return c
    p = np.polyfit(u, yn_all, d)
    c = [0.0] * 6
    for i, v in enumerate(reversed(p)):
        if i < 6:
            c[i] = v
    return c


def c_eval_q12(cq, x0, x1, x, rounding=True):
    """按 STM32 eval_raw()/eval_angle_q32() 的位级整数语义求值，返回角度(度)。

    四舍五入语义与 C 端一致：
      * 段内归一化 u = (num + den/2) / den
      * Horner 每一步 ((y*u + 2^(q_shift-1)) >> q_shift)
      * 角度 Q_SHIFT -> Q32 同样加半 LSB 再右移
    Python 的 >> 为算术右移，与 ARM GCC 行为一致。
    rounding=False 使用截断语义，用于回归对比。
    """
    half = 1 << (Q_SHIFT - 1)
    q32_90 = 1 << 30            # ELECTRICAL_PHASE_Q32_90
    if x <= x0:
        u = 0
    elif x >= x1:
        u = SCALE
    else:
        num = (x - x0) << Q_SHIFT
        den = x1 - x0
        u = (num + den // 2) // den if rounding else num // den
    y = cq[5]
    for i in range(4, -1, -1):
        v = y * u
        y = (((v + half) >> Q_SHIFT) if rounding else (v >> Q_SHIFT)) + cq[i]
    y = max(0, min(SCALE, y))
    num2 = y * q32_90
    val = ((num2 + half) >> Q_SHIFT) if rounding else (num2 >> Q_SHIFT)
    val = min(val, q32_90)
    return val / q32_90 * 90.0


def fit_and_err(xb, Ab, na, x0, x1, mk, qa=0.0, qb=1.0, deg=None):
    """在拟合域坐标 xb 上求系数，并按 C 端真实使用的全局 Q16 整数校验误差。

    qa, qb: 拟合域坐标 -> 全局归一化坐标的线性映射 xg = qa + qb * xf。
    自适应模式下 xf 是 per-file 局部坐标，必须换算回全局 Q16 后再模拟
    eval_raw()/eval_angle_q32()，否则校验结果会与 STM32 实际输出脱节。
    deg: 指定阶数；None 表示用 POLY_DEG。策略择优会逐阶调用本函数。
    """
    import numpy as np  # 仅离线拟合时导入
    coeffs = []
    worst = 0
    xq = np.rint((qa + qb * xb[mk]) * Q16_COORD_MAX).astype(int)
    q0 = int(round((qa + qb * x0) * Q16_COORD_MAX))
    q1 = int(round((qa + qb * x1) * Q16_COORD_MAX))
    if q1 <= q0:
        q1 = q0 + 1
    for j in range(na):
        cf = fit_seg(xb[mk], Ab[mk, j], x0, x1, deg)
        cq = [int(round(v * SCALE)) for v in cf]
# 目标角度钳位在 [0,90]，CSV 中超过 90 度的解不计入拟合误差
        err = max(abs(c_eval_q12(cq, q0, q1, q) - min(a, 90.0))
                  for q, a in zip(xq, Ab[mk, j]))
        worst = max(worst, err)
        coeffs.append(cq)
    return coeffs, worst


def lut_err_and_coord(xv, yv, na, mk, qa, qb):
    """LUT 直存策略的位级误差与坐标。

    LUT 存原始采样点（m 用 Q16、角度用 Q14 钳位到 90°），固件在相邻点间
    做线性插值和四舍五入。采样点本身命中表项，误差仅来自 Q14 量化(<=0.0055°)。
    返回 (worst_err_deg, mx_list, ma_list)。
    """
    import numpy as np  # 仅离线拟合时导入
    xq = np.rint((qa + qb * xv[mk]) * Q16_COORD_MAX).astype(int)
    yq = np.rint(np.clip(yv[mk], 0.0, 90.0) / 90.0 * SCALE).astype(int)
    worst = float(np.max(np.abs(yq / SCALE * 90.0 -
                                np.clip(yv[mk], 0.0, 90.0)))) if len(yq) else 0.0
    return worst, xq.tolist(), yq.tolist()


def poly_storage_bytes(na):
    """一个多项式段的 Flash 占用（系数 + 边界项）。与阶数无关，恒为 6 系数。"""
    return na * 6 * COEFF_TYPE_BITS.get(_active_coeff_type(), 16) // 8 + SEG_BOUNDARY_BYTES


def lut_storage_bytes(n, na):
    """一个 LUT 段的 Flash 占用（m + 角度 + 边界 + off/n 各一项）。"""
    return n * (LUT_M_BYTES + na * LUT_A_BYTES) + SEG_BOUNDARY_BYTES + LUT_SEG_OVERHEAD


_ACTIVE_COEFF_TYPE = [None]  # 由 main() 在自适应位宽确定后回填


def _active_coeff_type():
    return _ACTIVE_COEFF_TYPE[0] or "int16_t"


def choose_strategy(xv, yv, na, x0, x1, mk, qa, qb, depth=0):
    """对一段数据自适应择优：多项式(0..POLY_DEG 阶) 或 LUT 直存。

    判定完全由本段数据的位级误差与 Flash 体积驱动，不依赖文件名或固定规则。
    返回 dict:
      kind      'poly' | 'lut'
      coeffs    多项式的 na×6 定点系数（lut 时为 None）
      deg       多项式阶数（lut 时为 None）
      mx, ma    LUT 坐标/角度（poly 时为 None）
      err       位级最大误差(度)
      bytes     本段 Flash 占用
      n         点数

    体积优化：若 LUT 胜出但该段足够长，尝试对半细分为两个子段，若子段能
    用多项式达标且总体积更小，则递归返回子段策略列表（见调用方）。
    """
    import numpy as np  # 仅离线拟合时导入
    n = int(mk.sum())
    if n == 0:
        return None

# 逐阶多项式候选
    poly_best = None   # (bytes, err, coeffs, deg)
    xq = np.rint((qa + qb * xv[mk]) * Q16_COORD_MAX).astype(int)
    q0 = int(round((qa + qb * x0) * Q16_COORD_MAX))
    q1 = int(round((qa + qb * x1) * Q16_COORD_MAX))
    if q1 <= q0:
        q1 = q0 + 1
    y_clip = np.clip(yv[mk], 0.0, 90.0)
    for deg in range(STRATEGY_MIN_DEGREE, POLY_DEG + 1):
        if deg > n - 1 and n > 1:
            continue
        coeffs = []
        worst = 0.0
        for j in range(na):
            cf = fit_seg(xv[mk], yv[mk, j], x0, x1, deg)
            cq = [int(round(v * SCALE)) for v in cf]
            err = max(abs(c_eval_q12(cq, q0, q1, q) - min(a, 90.0))
                      for q, a in zip(xq, yv[mk, j]))
            worst = max(worst, err)
            coeffs.append(cq)
        if worst <= ERR_MAX:
            b = poly_storage_bytes(na)
# 达标者取体积最小，体积相同取误差更小
            if poly_best is None or (b, worst) < (poly_best[0], poly_best[1]):
                poly_best = (b, worst, coeffs, deg)

# LUT 直存候选
    lut_err, lut_mx, lut_ma = lut_err_and_coord(xv, yv, na, mk, qa, qb)
    lut_b = lut_storage_bytes(n, na)

# 达标者中按体积择优
    ok = []
    if poly_best is not None:
        ok.append((poly_best[0], poly_best[1], 0, poly_best))
    if lut_err <= ERR_MAX:
        ok.append((lut_b, lut_err, 1, (lut_mx, lut_ma)))
    if ok:
        ok.sort(key=lambda t: (t[0], t[1], t[2]))
        _, _, tag, payload = ok[0]
        if tag == 0:
            b, err, coeffs, deg = payload
            return {'kind': 'poly', 'coeffs': coeffs, 'deg': deg,
                    'mx': None, 'ma': None, 'err': err, 'bytes': b, 'n': n}
        return {'kind': 'lut', 'coeffs': None, 'deg': None,
                'mx': lut_mx, 'ma': lut_ma, 'err': lut_err,
                'bytes': lut_b, 'n': n}

# 多项式全部超差时取 LUT，原始点量化误差不超过 0.0055 度
    return {'kind': 'lut', 'coeffs': None, 'deg': None,
            'mx': lut_mx, 'ma': lut_ma, 'err': lut_err,
            'bytes': lut_b, 'n': n}


def process_file(csv_file, data, global_m_min, global_m_max):
    import numpy as np  # 仅离线拟合时导入
    m, A, S = data
# 剔除全局映射范围外的点，避免 clip 堆叠在边界导致拟合退化
    keep = (m >= global_m_min - 1e-9) & (m <= global_m_max + 1e-9)
    n_drop = int((~keep).sum())
    if n_drop:
        _log(f"  丢弃 {n_drop} 个超出全局范围 [{global_m_min:.6g}, {global_m_max:.6g}] 的数据点")
        m, A = m[keep], A[keep]
        S = S[keep] if S is not None else None
    if len(m) == 0:
        _log(f"  ⚠️ 该文件在全局范围内无有效数据点，跳过")
        return [], float('nan'), float('nan'), None
    g_span = global_m_max - global_m_min
    if g_span <= 0:
        raise ValueError("所有 CSV 的调制比范围无效：最大值必须大于最小值")

# 震荡点由 jump_brk 切成短段，再由 choose_strategy 按误差与体积判定

    f_m0, f_m1 = float(m[0]), float(m[-1])
    f_span = f_m1 - f_m0

# 采用该文件真实 m 采样间隔作为步长
    if ADAPTIVE_STEP is not None:
        dm = float(ADAPTIVE_STEP)
    else:
        d = np.diff(m)
        d = d[d > 0]
        dm = float(np.median(d)) if len(d) else float(M_STEP)
        if not np.isfinite(dm) or dm <= 0:
            dm = float(M_STEP)

# 按文件自身有效 m 区间拟合，输出前映射回全局 Q16 坐标
    use_adaptive = bool(ADAPTIVE_FIT and f_span > ADAPTIVE_MIN_SPAN)
    if use_adaptive:
        x = np.clip((m - f_m0) / f_span, 0, 1)
        fit_span = f_span
        qa = (f_m0 - global_m_min) / g_span
        qb = f_span / g_span
    else:
        x = np.clip((m - global_m_min) / g_span, 0, 1)
        fit_span = g_span
        qa, qb = 0.0, 1.0
    # 合并节点阈值
    merge_eps = MERGE_EPS

    na = A.shape[1]
    _log(f"  数据加载完成: 共 {len(m)} 个有效数据点, {na} 个角度列, "
          f"CSV调制比范围[{f_m0:.6g}, {f_m1:.6g}], "
          f"全局Q16映射范围[{global_m_min:.6g}, {global_m_max:.6g}]")
    if use_adaptive:
        _log(f"  自适应拟合: 拟合域=[{f_m0:.6g}, {f_m1:.6g}] (跨度{f_span:.6g}), "
              f"采样步长dm={dm:.6g}, 回映射Q16[{qa*Q16_COORD_MAX:.0f}, {(qa+qb)*Q16_COORD_MAX:.0f}]")

    blocks = find_blocks(x, fit_span, dm)
    if len(blocks) > 1:
        _log(f"  检测到 {len(blocks)} 个连续数据块 (含 {len(blocks)-1} 个无解中断区)")

    blocks_info = []
    for (s, e) in blocks:
        if e <= s:
            continue
        xb, Ab = x[s:e+1], A[s:e+1]
        Sb = S[s:e+1] if S is not None else None
        x0b, x1b = xb[0], xb[-1]
# 跳变点与状态断点必须保留，避免多项式跨越跳变
        hard = set()
        for j in range(na):
            hard.update(jump_brk(xb, Ab[:, j]))
        if Sb is not None:
            hard.update(detect_state_breaks(xb, Sb))
# 递归误差断点可参与合并
        rec = set()
        for j in range(na):
            rec_brk(xb, Ab[:, j], rec)
# 硬边界独立保留，递归断点过近时丢弃
        hard_b = sorted(b for b in hard if x0b < b < x1b)
        rec_b = merge([b for b in rec if x0b < b < x1b], merge_eps)
        all_b = list(hard_b)
        for b in rec_b:
            if all(not (abs(b - h) < merge_eps) for h in hard_b):
                all_b.append(b)
        fb = merge([x0b] + all_b + [x1b], 1e-12)  # 排序去重
        segs = []
        for i in range(len(fb) - 1):
            mk = (xb >= fb[i]) & (xb <= fb[i + 1])
            if mk.sum() == 0:
                if segs:
                    segs[-1][1] = fb[i + 1]
                continue
            segs.append([fb[i], fb[i + 1], mk])
# 点数少于 MIN_PTS 的段保留为 LUT 候选
        blocks_info.append((xb, Ab, Sb, fb, segs))

    def to_seg(x0, x1, st):
        """把 choose_strategy 的结果转成段字典（保留位级误差与体积用于日志）。"""
        return {'x0': float(x0), 'x1': float(x1), 'kind': st['kind'],
                'coeffs': st['coeffs'], 'deg': st['deg'], 'worst': st['err'],
                'bytes': st['bytes'], 'n': st['n'],
                'mx': st['mx'], 'ma': st['ma']}

    def optimize(xv, yv, x0, x1, mk, depth=0):
        """递归体积优化：先对整段择优；若 LUT 胜出且够长，尝试细分看能否更省。"""
        st = choose_strategy(xv, yv, na, x0, x1, mk, qa, qb, depth)
        if st is None:
            return []
        if st['kind'] == 'poly' or depth >= MAX_SPLIT_DEPTH or st['n'] < 2 * MIN_PTS:
            return [to_seg(x0, x1, st)]
# 尝试对半细分，检查子段能否用多项式达标且总体积更小
        xm = float(np.median(xv[mk]))
        mk1, mk2 = mk & (xv <= xm), mk & (xv >= xm)
        if int(mk1.sum()) < MIN_PTS or int(mk2.sum()) < MIN_PTS:
            return [to_seg(x0, x1, st)]
        left = optimize(xv, yv, x0, xm, mk1, depth + 1)
        right = optimize(xv, yv, xm, x1, mk2, depth + 1)
        sub_bytes = sum(s['bytes'] for s in left + right)
# 仅在细分明显更省时采用
        if sub_bytes + SEG_BOUNDARY_BYTES < st['bytes']:
            return left + right
        return [to_seg(x0, x1, st)]

    def merge_adjacent_lut(segs):
        """相邻 LUT 段合并为一个：两者都存原始点，合并不增误差却省 off/n 与边界。"""
        out = []
        for seg in segs:
            if (out and seg['kind'] == 'lut' and out[-1]['kind'] == 'lut'
                    and out[-1]['x1'] == seg['x0']):
                prev = out[-1]
                prev['x1'] = seg['x1']
                prev['mx'] = prev['mx'] + seg['mx']
                prev['ma'] = prev['ma'] + seg['ma']
                prev['n'] += seg['n']
                prev['bytes'] = lut_storage_bytes(prev['n'], na)
            else:
                out.append(dict(seg))
        return out

    file_regions = []
    for (xb, Ab, Sb, fb, merged) in blocks_info:
        final = []
        for (x0, x1, mk) in merged:
            final.extend(optimize(xb, Ab, x0, x1, mk))
        final = merge_adjacent_lut(final)
        final.sort(key=lambda t: t['x0'])
        n_poly = sum(1 for s in final if s['kind'] == 'poly')
        n_lut = len(final) - n_poly
        _log(f"  策略择优: {len(final)} 段 = 多项式 {n_poly} + LUT直存 {n_lut}, "
              f"估算系数+表 {sum(s['bytes'] for s in final)} 字节")
        block_regions = []
        for seg in final:
# 电平序列取段中点采样
            pat = tuple(int(v) for v in Sb[len(Sb) // 2]) if Sb is not None else None
            if block_regions and block_regions[-1][3] == pat:
                block_regions[-1][1] = seg['x1']
                block_regions[-1][2].append(seg)
            else:
                block_regions.append([seg['x0'], seg['x1'], [seg], pat])
        for reg in block_regions:
            file_regions.append((reg[0], reg[1], reg[2], reg[3], na))

    if use_adaptive:
        def gx(t):
            return qa + qb * t
        mapped = []
        for (r0, r1, segs_i, pat, na) in file_regions:
            for seg in segs_i:
# 段边界由拟合域坐标换算为全局 Q16；seg['mx'] 已换算，不可重复映射
                seg['x0'] = gx(seg['x0'])
                seg['x1'] = gx(seg['x1'])
            mapped.append((gx(r0), gx(r1), segs_i, pat, na))
        file_regions = mapped

# 所有段由通用策略择优产生
    return file_regions, f_m0, f_m1, None


def m_to_q(value):
    """调制比 -> Q16 无符号定点整数（四舍五入）；生成物全部为定点值。"""
    return int(round(float(value) * POLY_M_ONE))


def c_float(value):
    """仅保留给调试/文档使用；poly_model.c/h 的编译内容已全部定点化。"""
    s = f"{value:.9g}"
    if "." not in s and "e" not in s.lower():
        s += ".0"
    return s + "f"


# 运行时 Flash 开关角表表头 92 字节，数组按 4 字节对齐，整表按页对齐
SWA_TBL_MAGIC = 0x53415754          # "SWAT"
SWA_TBL_VERSION = 1
SWA_NAME_LEN = 16
SWA_TBL_HEADER_FMT = "<I8H14I16s"  # magic、8×u16、14×u32、16s 名称 = 92 B
SWA_TBL_HEADER_SIZE = struct.calcsize(SWA_TBL_HEADER_FMT)


def bank_sort_key(name):
    # 数字段按数值比较，同型号内 Default 先于 Alt，Alt 按数字比较。
    tokens = []
    for part in re.split(r"(\d+)", str(name)):
        if part.isdigit():
            tokens.append((1, int(part), ""))
        else:
            low = part.lower()
            rank = 0 if low.startswith("default") else (1 if low.startswith("alt") else 2)
            tokens.append((0, rank, low))
    return tuple(tokens)


def list_csv_banks(csv_dir=None):
# 扫描开关角 CSV 目录
    directory = csv_dir or CSV_DIR
    if not os.path.isdir(directory):
        return []
    banks = [{"name": os.path.splitext(os.path.basename(p))[0], "path": p}
             for p in glob.glob(os.path.join(directory, "*.csv"))
             if not os.path.basename(p).startswith(("waveform_", "poly_"))]
    return sorted(banks, key=lambda b: bank_sort_key(b["name"]))


def build_table_blob(csv_path, name=None):
# 生成紧凑的二进制开关角表（表头与载荷连续存放，不做页对齐填充）
    global _ACTIVE_COEFF_TYPE
    csv_path = os.path.abspath(csv_path)
    base_name = name or os.path.splitext(os.path.basename(csv_path))[0]
    if len(base_name) > SWA_NAME_LEN - 1:
        raise ValueError(f"策略名 {base_name} 超过 {SWA_NAME_LEN - 1} 字符")
    data = load(csv_path)
    m = data[0]
    global_m_min, global_m_max = float(m[0]), float(m[-1])
    if global_m_max <= global_m_min:
        raise ValueError(f"{base_name}: 调制比范围无效")
    saved_coeff_type = _ACTIVE_COEFF_TYPE[0]
    _ACTIVE_COEFF_TYPE[0] = None  # 分段择优的体积估算与脚本拟合期一致（int16 口径）
    try:
        regions, f_m0, f_m1, _ = process_file(csv_path, data, global_m_min, global_m_max)
    finally:
        _ACTIVE_COEFF_TYPE[0] = saved_coeff_type
    if len(regions) != 1:
        raise ValueError(f"{base_name}: 期望 1 个连续区域，实际 {len(regions)} 个")
    r0, r1, segs_i, pat, na = regions[0]
    seg_num = len(segs_i)
    if seg_num == 0 or seg_num > 254:
        raise ValueError(f"{base_name}: 分段数 {seg_num} 非法")

# 修正段边界并打包 LUT 采样点
    br = [segs_i[0]['x0']] + [s['x1'] for s in segs_i]
    bu = [max(0, int(round(b * Q16_COORD_MAX))) for b in br]
    for si, seg in enumerate(segs_i):
        if seg['kind'] == 'lut' and si + 1 < len(bu):
            last_mx = seg['mx'][-1]
            if bu[si + 1] <= last_mx:
                bu[si + 1] = last_mx + 1
    for k in range(1, len(bu)):
        if bu[k] <= bu[k - 1]:
            bu[k] = bu[k - 1] + 1

    lv = list(pat) if pat else [0] * (na + 1)
    lv = (lv + [0] * (na + 1))[:na + 1]
    coeff_flat = []
    for j in range(na):
        for seg in segs_i:
            co = seg['coeffs'][j] if seg['kind'] == 'poly' else [0] * 6
            coeff_flat.extend(int(v) for v in co)

    seg_lut, lut_off, lut_n, lut_m, lut_a = [], [], [], [], []
    lut_idx = 0
    for seg in segs_i:
        if seg['kind'] == 'poly':
            seg_lut.append(0xFF)
            continue
        seg_lut.append(lut_idx)
        lut_off.append(len(lut_m))
        lut_n.append(len(seg['mx']))
        lut_m.extend(int(v) for v in seg['mx'])
        lut_a.extend(int(v) for row in seg['ma'] for v in row)
        lut_idx += 1
    n_lut = len(lut_off)
    total_lut_pts = len(lut_m)

    chunks = []
    offsets = {}

    def append_array(key, fmt, values):
        while len(b"".join(chunks)) % 4:
            chunks.append(b"\0")
        offsets[key] = len(b"".join(chunks))
        chunks.append(struct.pack("<" + fmt * len(values), *values) if values else b"")

    append_array("b", "H", bu)
    append_array("c", "i", coeff_flat)
    append_array("lv", "b", lv)
    append_array("seg_lut", "B", seg_lut)
    append_array("lut_off", "H", lut_off)
    append_array("lut_n", "H", lut_n)
    append_array("lut_m", "H", lut_m)
    append_array("lut_a", "h", lut_a)

    payload = b"".join(chunks)
    m_min_q, m_max_q = m_to_q(global_m_min), m_to_q(global_m_max)
    name_bytes = base_name.encode("ascii", errors="ignore")[:SWA_NAME_LEN - 1]
    worst = max(float(s['worst']) for s in segs_i)

    def pack_header(crc32_value):
        return struct.pack(
            SWA_TBL_HEADER_FMT,
            SWA_TBL_MAGIC, SWA_TBL_VERSION, na, seg_num, Q_SHIFT, 1,
            len(name_bytes), 32, 0, m_min_q, m_max_q,
            crc32_value, len(payload),
            offsets["b"], offsets["c"], offsets["lv"], offsets["seg_lut"],
            offsets["lut_off"], offsets["lut_n"], offsets["lut_m"], offsets["lut_a"],
            n_lut, total_lut_pts, name_bytes,
        )

    header = pack_header(0)
    raw = header + payload
    crc32 = zlib.crc32(raw) & 0xFFFFFFFF
    raw = pack_header(crc32) + payload
    return {
        "blob": raw, "name": base_name, "a_num": na, "seg_num": seg_num,
        "m_min_q": m_min_q, "m_max_q": m_max_q, "crc32": crc32,
        "size": len(raw), "data_size": len(raw), "worst_err_deg": worst,
        "poly_segs": sum(1 for s in segs_i if s['kind'] == 'poly'),
        "lut_segs": n_lut,
    }


def list_model_tables():
    """当前 poly_model.c/.h 中实际编译进固件的开关角表模型（不枚举 CSV）。"""
    return load_model_tables()


def model_flash_footprint(model) -> int:
    """内置查表模型编译进 Flash 的数据字节数（各数组原始尺寸合计）。"""
    a_num = int(model["a_num"])
    seg_num = int(model["seg_num"])
    n_lut = int(model.get("n_lut", 0))
    total_lut_pts = int(model.get("total_lut_pts", 0))
    size = 0
    size += (seg_num + 1) * 2          # b：uint16
    size += a_num * seg_num * 6 * 4    # c：int32
    size += (a_num + 1) * 1            # lv：int8
    size += seg_num * 1                # seg_lut：uint8
    size += n_lut * 2                  # lut_off：uint16
    size += n_lut * 2                  # lut_n：uint16
    size += total_lut_pts * 2          # lut_m：uint16
    size += total_lut_pts * a_num * 2  # lut_a：int16
    return size


def builtin_table_footprints() -> list[tuple[str, int]]:
    """固件内置查表策略的 (表名, Flash 数据字节数) 列表，供占用面板拆分 APP。"""
    return [(str(m["name"]).strip(), model_flash_footprint(m))
            for m in load_model_tables()]


def build_model_table_blob(model):
    """把 poly_model.c 中已编译的模型数组原样打包为紧凑 Flash 开关角表，不重新拟合。"""
    name = str(model["name"]).strip()
    if not name or len(name) > SWA_NAME_LEN - 1:
        raise ValueError(f"策略名 {name!r} 超过 {SWA_NAME_LEN - 1} 字符")
    a_num = int(model["a_num"])
    seg_num = int(model["seg_num"])
    q_shift = int(model["q_shift"])
    b = [int(v) & 0xFFFF for v in model["b"]]
    c = [int(v) for v in model["c"]]
    lv = [int(v) & 0xFF for v in model["lv"]]
    seg_lut = [int(v) & 0xFF for v in model["seg_lut"]]
    lut_off = [int(v) & 0xFFFF for v in model["lut_off"]]
    lut_n = [int(v) & 0xFFFF for v in model["lut_n"]]
    lut_m = [int(v) & 0xFFFF for v in model["lut_m"]]
    lut_a = [int(v) for v in model["lut_a"]]
    n_lut = len(lut_off)
    total_lut_pts = len(lut_m)

    chunks = []
    offsets = {}

    def append_array(key, fmt, values):
        while len(b"".join(chunks)) % 4:
            chunks.append(b"\0")
        offsets[key] = len(b"".join(chunks))
        chunks.append(struct.pack("<" + fmt * len(values), *values) if values else b"")

    append_array("b", "H", b)
    append_array("c", "i", c)
    append_array("lv", "b", lv)
    append_array("seg_lut", "B", seg_lut)
    append_array("lut_off", "H", lut_off)
    append_array("lut_n", "H", lut_n)
    append_array("lut_m", "H", lut_m)
    append_array("lut_a", "h", lut_a)
    payload = b"".join(chunks)
    m_min_q = int(model.get("m_min_q", 0))
    m_max_q = int(model.get("m_max_q", 65531))
    name_bytes = name.encode("ascii", errors="ignore")[:SWA_NAME_LEN - 1]

    def pack_header(crc32_value):
        return struct.pack(
            SWA_TBL_HEADER_FMT,
            SWA_TBL_MAGIC, SWA_TBL_VERSION, a_num, seg_num, q_shift, 1,
            len(name_bytes), 32, 0, m_min_q, m_max_q,
            crc32_value, len(payload),
            offsets["b"], offsets["c"], offsets["lv"], offsets["seg_lut"],
            offsets["lut_off"], offsets["lut_n"], offsets["lut_m"], offsets["lut_a"],
            n_lut, total_lut_pts, name_bytes,
        )

    raw = pack_header(0) + payload
    crc32 = zlib.crc32(raw) & 0xFFFFFFFF
    raw = pack_header(crc32) + payload
    return {
        "blob": raw, "name": name, "a_num": a_num, "seg_num": seg_num,
        "m_min_q": m_min_q, "m_max_q": m_max_q, "crc32": crc32,
        "size": len(raw), "data_size": len(raw), "source": "poly_model.c",
    }


def list_flash_model_tables():
    return list_model_tables()


def main(verbose=True, output_dir=None):
    VERBOSE = verbose
    globals()["VERBOSE"] = verbose
# 排除目录中的分析产物
    csv_files = [f for f in glob.glob(os.path.join(CSV_DIR, "*.csv"))
                 if not os.path.basename(f).startswith(("waveform_", "poly_"))]
    csv_files.sort(key=lambda p: bank_sort_key(os.path.splitext(os.path.basename(p))[0]))
    if OUTPUT_BANKS is not None:
        want = set(OUTPUT_BANKS)
        csv_files = [f for f in csv_files
                     if os.path.splitext(os.path.basename(f))[0] in want]
        _log(f"BANK 白名单: 仅生成 {len(csv_files)} 个策略 "
              f"{[os.path.splitext(os.path.basename(f))[0] for f in csv_files]}")
    if not csv_files:
        _log(f"在目录 '{CSV_DIR}' 中未找到可生成的 CSV 文件。")
        return
    _log(f"找到 {len(csv_files)} 个 CSV 文件: {[os.path.basename(f) for f in csv_files]}\n")

# 读取各 CSV，由输入数据决定共享 Q16 坐标范围
    loaded_files = OrderedDict()
    for csv_file in csv_files:
        try:
            loaded_files[csv_file] = load(csv_file)
        except Exception as e:
            _log(f"  ❌ 加载 {csv_file} 时出错: {e}")

    if not loaded_files:
        _log("没有可用的 CSV 数据，退出。")
        return

    if GLOBAL_M_RANGE is not None:
        global_m_min, global_m_max = float(GLOBAL_M_RANGE[0]), float(GLOBAL_M_RANGE[1])
        _log(f"全局 Q16 映射范围已锁定为配置值 GLOBAL_M_RANGE: "
              f"[{global_m_min:.9g}, {global_m_max:.9g}]")
    else:
        global_m_min = min(float(data[0][0]) for data in loaded_files.values())
        global_m_max = max(float(data[0][-1]) for data in loaded_files.values())
        _log(f"CSV 数据确定的全局 Q16 映射范围: "
              f"[{global_m_min:.9g}, {global_m_max:.9g}]")
    if global_m_max <= global_m_min:
        _log(f"所有 CSV 的调制比范围无效: [{global_m_min}, {global_m_max}]。退出。")
        return
    _log()

    all_regions = []
    for csv_file, data in loaded_files.items():
        _log(f"{'='*20} 开始处理: {os.path.basename(csv_file)} {'='*20}")
        try:
            regions, file_m_min, file_m_max, _osc = process_file(
                csv_file, data, global_m_min, global_m_max)
            base = os.path.splitext(os.path.basename(csv_file))[0]
            safe = re.sub(r'[^a-zA-Z0-9_]', '_', base)
            if safe and safe[0].isdigit():
                safe = 'M_' + safe
            elif not safe:
                safe = 'default_model'
            for idx, (r0, r1, segs_i, pat, na) in enumerate(regions):
                prefix = safe if len(regions) == 1 else f"{safe}_R{idx}"
                all_regions.append((prefix, r0, r1, list(segs_i), pat, na,
                                    os.path.basename(csv_file), file_m_min, file_m_max))
            _log(f"  ✅ 提取了 {len(regions)} 个区域\n")
        except Exception as e:
            _log(f"  ❌ 处理 {csv_file} 时出错: {e}\n")
            continue

    if not all_regions:
        _log("没有成功提取任何区域，退出。")
        return

# 系数绝对值上界由实际拟合系数确定，供头文件记录
    coeff_max = 0
    for (_pfx, _r0, _r1, _segs, _pat, _na, _fn, _fm0, _fm1) in all_regions:
        for _seg in _segs:
            if _seg['kind'] != 'poly':
                continue
            for _col in _seg['coeffs']:
                for _v in _col:
                    if abs(int(_v)) > coeff_max:
                        coeff_max = abs(int(_v))

    # 系数位宽固定 int32：build_table_blob 按 coeff_bits=32 打包，
    # 固件 swa_entry_valid 只接受 32 位系数表
    poly_coeff_type = "int32_t"
    coeff_limit = COEFF_TYPE_LIMITS[poly_coeff_type]
    coeff_bits = COEFF_TYPE_BITS[poly_coeff_type]
    _ACTIVE_COEFF_TYPE[0] = poly_coeff_type
    if coeff_max > coeff_limit:
        raise OverflowError(f"系数绝对值 {coeff_max} 超出 int32 范围，无法生成")
    if coeff_max == 0:
        headroom = float('inf')
    else:
        headroom = coeff_limit / coeff_max

    _log(f"  系数绝对值上界: {coeff_max}  ->  存储类型 {poly_coeff_type} "
          f"(上限 {coeff_limit}, 余量 {headroom:.2f}x)")

    _log("正在生成 C 代码文件...")
    root = find_project_root()
    if output_dir:
        out_c = os.path.join(output_dir, "poly_model.c")
        out_h = os.path.join(output_dir, "poly_model.h")
    elif root:
        out_c = os.path.join(root, "Core", "Src", "poly_model.c")
        out_h = os.path.join(root, "Core", "Inc", "poly_model.h")
    else:
        out_c = os.path.join(os.getcwd(), "poly_model.c")
        out_h = os.path.join(os.getcwd(), "poly_model.h")
    with open(out_c, "w", encoding='utf-8') as f:
        f.write('#include "poly_model.h"\n\n')
        f.write(f"const poly_m_t poly_model_m_min_q = {m_to_q(global_m_min)}U;\n")
        f.write(f"const poly_m_t poly_model_m_max_q = {m_to_q(global_m_max)}U;\n")

    with open(out_h, "w", encoding='utf-8') as hdr:
        hdr.write(f'''#ifndef POLY_MODEL_H
#define POLY_MODEL_H
#include <stdint.h>

/* 调制比 Q{POLY_M_Q} 无符号定点，1 LSB = 1/{POLY_M_ONE} */
#define POLY_M_Q       {POLY_M_Q}U
#define POLY_M_ONE     (1UL << POLY_M_Q)
typedef uint32_t poly_m_t;

/* 多项式系数 int32 定点 */
typedef {poly_coeff_type} poly_coeff_t;
#define POLY_COEFF_BITS    {coeff_bits}
#define POLY_COEFF_MAX_ABS {coeff_max}

/* 角度 Q{Q_SHIFT} 定点，(1 << q_shift) 对应 90 度 */
typedef struct {{
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    const uint16_t *b;
    const poly_coeff_t *c;
    const int8_t *lv;
    /* 0xFF 表示多项式段，其余为 LUT 段序号 */
    const uint8_t *seg_lut;
    const uint16_t *lut_off;
    const uint16_t *lut_n;
    const uint16_t *lut_m;
    const int16_t *lut_a;
}} PolyModel_t;

/* Q16 坐标区间，端点由 poly_model_m_min_q / poly_model_m_max_q 映射 */
typedef struct {{
    uint16_t start;
    uint16_t end;
    const PolyModel_t *model;
}} ModelRegion_t;

/* 系数位宽与字节数一致 */
typedef char poly_coeff_size_check[
    (sizeof(poly_coeff_t) == (POLY_COEFF_BITS / 8)) ? 1 : -1];

extern const poly_m_t poly_model_m_min_q;
extern const poly_m_t poly_model_m_max_q;
''')
        hdr.write('''
#define SWA_CAT_MAGIC           0x53415743UL
#define SWA_TBL_MAGIC           0x53415754UL
#define SWA_CAT_VERSION         1U
#define SWA_TBL_VERSION         1U
#define SWA_NAME_LEN            16U
#define SWA_CAT_MAX             31U
#define SWA_TBL_HEADER_SIZE     92U

typedef struct {
    uint32_t addr;
    uint32_t size;
    uint32_t crc32;
    uint16_t a_num;
    uint16_t seg_num;
    char name[SWA_NAME_LEN];
} SwaCatEntry_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t seq;
    uint16_t count;
    uint16_t crc16;
    uint32_t program_size;
} SwaCatHeader_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    uint16_t region_num;
    uint16_t name_len;
    uint16_t coeff_bits;
    uint16_t reserved;
    uint32_t m_min_q;
    uint32_t m_max_q;
    uint32_t crc32;
    uint32_t data_size;
    /* off_*：payload 相对偏移（相对表头之后的数据区起点）。 */
    uint32_t off_b;
    uint32_t off_c;
    uint32_t off_lv;
    uint32_t off_seg_lut;
    uint32_t off_lut_off;
    uint32_t off_lut_n;
    uint32_t off_lut_m;
    uint32_t off_lut_a;
    uint32_t n_lut;
    uint32_t total_lut_pts;
    char name[SWA_NAME_LEN];
} SwaTableHeader_t;

#endif
''')

    _log(f"✅ 生成完成: 校验 {len(all_regions)} 个区域，输出纯计算内核文件。")
    _log(f"   输出文件: {out_c}")
    _log(f"             {out_h}")


if __name__ == "__main__":
    main()


_ENUM_RE = re.compile(r"enum\s*\{(.*?)\}", re.S)
_ENUM_ITEM_RE = re.compile(r"(\w+)\s*(?:=\s*(\d+))?")
_APP_COMPUTED_ENUM_RE = re.compile(
    r"enum\s*\{([^{}]*SWITCHANGLE_TOTAL[^{}]*)\}", re.S)
_REGION_RE = re.compile(r"\{\s*\d+\s*,\s*\d+\s*,\s*&model_(\w+)\s*\}")

# 模型初始化器
# 格式：{ a_num, seg_num, q_shift, b, c, ... }
# 第 4 个标记必须是 b[] 数组名，不能是数字，以免与前置 Q16 m 边界的布局混淆。
_MODEL_NEW_RE = re.compile(
    r"const\s+PolyModel_t\s+model_(\w+)\s*=\s*\{\s*"
    r"(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*[A-Za-z_]",
    re.S,
)

# 全局调制比范围
_RANGE_Q16_RE = re.compile(r"const\s+poly_m_t\s+poly_model_m_(min|max)_q\s*=\s*(\d+)")

# 开关角 bank
# static const ModelRegion_t switchangle_bank_<sym>[...] = { {qs, qe, &model_X}, ... };
_BANK_DEF_RE = re.compile(
    r"static\s+const\s+ModelRegion_t\s+switchangle_bank_(\w+)\s*\[[^\]]*\]\s*=\s*\{(.*?)\n\};",
    re.S,
)
# { switchangle_bank_<sym>, <num>, <m_min_q>U, <m_max_q>U[, switchangle_name_<sym>] }
_BANK_ENTRY_RE = re.compile(
    r"\{\s*switchangle_bank_(\w+)\s*,\s*(\d+)\s*,\s*(\d+)[uU]?\s*,\s*(\d+)[uU]?"
    r"\s*(?:,\s*(\w+)\s*)?\}",
    re.S,
)
# const char switchangle_name_<sym>[] = "<显示名称>";
_NAME_STR_RE = re.compile(
    r'const\s+char\s+switchangle_name_(\w+)\s*\[\s*\]\s*=\s*"([^"]*)"'
)

_BANK_TABLE_RE = re.compile(
    r"const\s+SwitchAngleBank_t\s+switchangle_banks\s*\[[^\]]*\]\s*=\s*\{(.*?)\};",
    re.S,
)

_Q16_ONE = 65536.0


def find_project_root(start: str | None = None) -> str | None:
    """Walk upwards from *start* (default: this file's directory) looking for
    ``Core/Src/poly_model.c``.  The PC normally lives in ``<project>/PC``."""
    path = os.path.abspath(start or os.path.dirname(os.path.abspath(__file__)))
    for _ in range(6):
        candidate = os.path.join(path, "Core", "Src", "poly_model.c")
        if os.path.isfile(candidate):
            return path
        parent = os.path.dirname(path)
        if parent == path:
            break
        path = parent
    return None


def _parse_models(code: str) -> dict[str, dict]:
    """Return ``{model_symbol: {a_num, seg_num, q_shift, m_min, m_max}}``.

    The generator emits a Q16 LUT-capable layout whose initialiser starts with
    three plain integers (a_num, seg_num, q_shift).
    """
    models: dict[str, dict] = {}

    for match in _MODEL_NEW_RE.finditer(code):
        models[match.group(1)] = {
            "a_num": int(match.group(2)),
            "seg_num": int(match.group(3)),
            "q_shift": int(match.group(4)),
            "m_min": None,
            "m_max": None,
        }

    return models


def _parse_global_range(code: str) -> tuple[float, float]:
    """Global modulation-ratio range, emitted as Q16 integers."""
    q16 = {kind: int(value) for kind, value in _RANGE_Q16_RE.findall(code)}
    return (q16.get("min", 0) / _Q16_ONE, q16.get("max", 0) / _Q16_ONE)


def _parse_bank_layout(code: str):
    """Return (bank symbol -> first model symbol, bank symbol -> m range, order)."""
    bank_model: dict[str, str] = {}
    for match in _BANK_DEF_RE.finditer(code):
        first = _REGION_RE.search(match.group(2))
        if first:
            bank_model[match.group(1)] = first.group(1)

    ranges: dict[str, dict] = {}
    order: list[str] = []
    table = _BANK_TABLE_RE.search(code)
    if table:
        for match in _BANK_ENTRY_RE.finditer(table.group(1)):
            symbol = match.group(1)
            ranges[symbol] = {
                "m_min": int(match.group(3)) / _Q16_ONE,
                "m_max": int(match.group(4)) / _Q16_ONE,
            }
            order.append(symbol)

    if not order:
        order = list(bank_model.keys())

    return bank_model, ranges, order


def load_switchangle_banks(root: str | None = None):
    """Return ``[{id, name, a_num, seg_num, q_shift, m_min, m_max}, ...]``.

    ``a_num`` is the number of switching angles in the first quadrant (0..90
    degrees); the rest of the electrical cycle is built by mirroring it, so it
    is the single number that defines the modulation shape.
    """
    root = root or find_project_root()
    if not root:
        return []
    source = os.path.join(root, "Core", "Src", "poly_model.c")
    header = os.path.join(root, "Core", "Inc", "poly_model.h")
    try:
        with open(source, encoding="utf-8", errors="ignore") as handle:
            code = handle.read()
        with open(header, encoding="utf-8", errors="ignore") as handle:
            decls = handle.read()
    except OSError:
        return []

    models = _parse_models(code)
    if not models:
        return []

    global_min, global_max = _parse_global_range(code)
    explicit_names = {
        symbol: text for symbol, text in _NAME_STR_RE.findall(code)
    }
    bank_model, ranges, order = _parse_bank_layout(code)

    enum_names: list[tuple[str, int]] = []
    enum_block = _ENUM_RE.search(decls)
    if enum_block:
        enum_names = _parse_enum_items(enum_block.group(1))

    banks: list[dict] = []
    used: set[str] = set()

    def add(bank_id: int, symbol: str) -> None:
        if symbol in used:
            return
        model_symbol = bank_model.get(symbol) or (symbol if symbol in models else None)
        model = models.get(model_symbol) if model_symbol else None
        if model is None:
            return
        m_range = ranges.get(symbol, {})
        m_min = m_range.get("m_min", model.get("m_min"))
        m_max = m_range.get("m_max", model.get("m_max"))
        if m_min is None:
            m_min = global_min
        if m_max is None:
            m_max = global_max
        banks.append({
            "id": bank_id,
            "name": explicit_names.get(symbol) or symbol,
            "a_num": int(model["a_num"]),
            "seg_num": int(model["seg_num"]),
            "q_shift": int(model["q_shift"]),
            "m_min": float(m_min),
            "m_max": float(m_max),
        })
        used.add(symbol)

    if enum_names:
        # Bank ID 来自生成的枚举且须保持稳定，固件通过链路报告这些 ID。
        for symbol, bank_id in sorted(enum_names, key=lambda item: item[1]):
            add(bank_id, symbol)
    else:
        for bank_id, symbol in enumerate(order):
            add(bank_id, symbol)

    if not banks:
        # 兜底：扁平的 model_regions 表（单 bank 格式文件）。
        for bank_id, symbol in enumerate(_REGION_RE.findall(code)):
            add(bank_id, symbol)

    return banks


def _strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _parse_enum_items(block: str) -> list[tuple[str, int]]:
    items: list[tuple[str, int]] = []
    value = 0
    for name, explicit in _ENUM_ITEM_RE.findall(_strip_comments(block)):
        if explicit:
            value = int(explicit)
        items.append((name, value))
        value += 1
    return items


def load_switchangle_layout(root: str | None = None) -> dict:
    """解析 app_switchangle.h 计算策略枚举与 poly_model.h 查表策略数量。

    查表数据不嵌入固件源码，lookup_count 为 0；数量均来自当前固件源码，不写死。
    """
    root = root or find_project_root()
    if not root:
        return {"lookup_count": 0, "computed_names": []}
    hdr = os.path.join(root, "Core", "Inc", "poly_model.h")
    app_hdr = os.path.join(root, "Core", "Inc", "app_switchangle.h")
    lookup_count = 0
    try:
        with open(hdr, encoding="utf-8", errors="ignore") as handle:
            decls = _strip_comments(handle.read())
        block = _ENUM_RE.search(decls)
        if block:
            items = _parse_enum_items(block.group(1))
            for name, value in items:
                if name == "SWITCHANGLE_STRAT_NUM":
                    lookup_count = value
                    break
            else:
                lookup_count = sum(1 for name, _v in items if name != "SWITCHANGLE_STRAT_NUM")
    except OSError:
        pass
    computed: list[str] = []
    try:
        with open(app_hdr, encoding="utf-8", errors="ignore") as handle:
            app_text = _strip_comments(handle.read())
        block = _APP_COMPUTED_ENUM_RE.search(app_text)
        if block:
            for name, _value in _parse_enum_items(block.group(1)):
                if name.startswith("SWITCHANGLE_") and name not in (
                        "SWITCHANGLE_COMPUTED_BASE", "SWITCHANGLE_TOTAL",
                        "SWITCHANGLE_STRAT_NUM"):
                    computed.append(name[len("SWITCHANGLE_"):])
    except OSError:
        pass
    return {"lookup_count": lookup_count, "computed_names": computed}


_ARRAY_DEF_RE = re.compile(
    r"const\s+[\w\s]+?\b{sym}\s*(?:\[[^\]]*\]\s*)+=\s*\{{(.*?)\}}\s*;", re.S)


def _array_ints(code: str, symbol: str) -> list[int]:
    match = re.search(
        r"const\s+[A-Za-z_][\w\s]*?\b" + re.escape(symbol) +
        r"\s*(?:\[[^\]]*\]\s*)+=\s*\{(.*?)\}\s*;", code, re.S)
    if not match:
        raise ValueError(f"poly_model.c 中缺少数组 {symbol}")
    body = _strip_comments(match.group(1))
    return [int(token, 0)
            for token in re.findall(r"[-+]?(?:0[xX][0-9a-fA-F]+|\d+)", body)]


def load_model_tables(root: str | None = None) -> list[dict]:
    """从 poly_model.c/h 提取每个查表策略的完整表数据与元数据。

    数组值直接来自生成的 C 初始值，和固件编译进 Flash 的模型完全一致；
    不重新拟合、不读取 CSV、不生成侧车文件。
    """
    root = root or find_project_root()
    if not root:
        return []
    src = os.path.join(root, "Core", "Src", "poly_model.c")
    try:
        with open(src, encoding="utf-8", errors="ignore") as handle:
            code = _strip_comments(handle.read())
    except OSError:
        return []

    models = _parse_models(code)
    if not models:
        return []
    global_min_q = None
    global_max_q = None
    for kind, value in re.findall(
            r"const\s+poly_m_t\s+poly_model_m_(min|max)_q\s*=\s*(\d+)", code):
        if kind == "min":
            global_min_q = int(value)
        else:
            global_max_q = int(value)
    bank_model, ranges_raw, order = _parse_bank_layout_raw(code)
    explicit_names = {sym: text for sym, text in _NAME_STR_RE.findall(code)}
    models_by_symbol = {}
    for sym in models:
        models_by_symbol[sym] = sym

    # bank 符号 -> 模型符号
    lookup_banks: list[tuple[str, str]] = []
    for bank_symbol in order:
        model_symbol = bank_model.get(bank_symbol) or (
            bank_symbol if bank_symbol in models else None)
        if model_symbol and model_symbol in models:
            lookup_banks.append((bank_symbol, model_symbol))
    if not lookup_banks:
        for model_symbol in models:
            lookup_banks.append((model_symbol, model_symbol))

    tables: list[dict] = []
    for bank_symbol, model_symbol in lookup_banks:
        meta = models[model_symbol]
        a_num = int(meta["a_num"])
        seg_num = int(meta["seg_num"])
        q_shift = int(meta["q_shift"])
        prefix = model_symbol
        table = {
            "name": explicit_names.get(bank_symbol) or explicit_names.get(model_symbol) or model_symbol,
            "symbol": model_symbol,
            "a_num": a_num,
            "seg_num": seg_num,
            "q_shift": q_shift,
            "b": _array_ints(code, prefix + "_b"),
            "c": _array_ints(code, prefix + "_c"),
            "lv": _array_ints(code, prefix + "_lv"),
            "seg_lut": _array_ints(code, prefix + "_seg_lut"),
            "lut_off": _array_ints(code, prefix + "_lut_off"),
            "lut_n": _array_ints(code, prefix + "_lut_n"),
            "lut_m": _array_ints(code, prefix + "_lut_m"),
            "lut_a": _array_ints(code, prefix + "_lut_a"),
        }
        if len(table["b"]) != seg_num + 1 or len(table["c"]) != a_num * seg_num * 6 or \
                len(table["lv"]) != a_num + 1:
            raise ValueError(f"{table['name']}: poly_model.c 数组维度与模型声明不一致")
        rng = ranges_raw.get(bank_symbol, {})
        table["m_min_q"] = int(rng.get("m_min_q", global_min_q if global_min_q is not None else 0))
        table["m_max_q"] = int(rng.get("m_max_q", global_max_q if global_max_q is not None else 65531))
        table["n_lut"] = len(table["lut_off"])
        table["total_lut_pts"] = len(table["lut_m"])
        if len(table["lut_n"]) != table["n_lut"] or len(table["lut_off"]) != table["n_lut"]:
            raise ValueError(f"{table['name']}: LUT 索引长度不一致")
        if len(table["seg_lut"]) != seg_num:
            raise ValueError(f"{table['name']}: seg_lut 长度与分段数不一致")
        tables.append(table)
    return tables


def _parse_bank_layout_raw(code: str):
    """返回 bank 符号->模型符号、bank 符号->原始 Q16 范围、bank 顺序。"""
    bank_model: dict[str, str] = {}
    for match in _BANK_DEF_RE.finditer(code):
        first = _REGION_RE.search(match.group(2))
        if first:
            bank_model[match.group(1)] = first.group(1)
    ranges: dict[str, dict] = {}
    order: list[str] = []
    table = _BANK_TABLE_RE.search(code)
    if table:
        for match in _BANK_ENTRY_RE.finditer(table.group(1)):
            symbol = match.group(1)
            ranges[symbol] = {
                "m_min_q": int(match.group(3)),
                "m_max_q": int(match.group(4)),
            }
            order.append(symbol)
    if not order:
        order = list(bank_model.keys())
    return bank_model, ranges, order


def describe_bank(bank: dict) -> str:
    """One-line description of the model dimensions read from poly_model.c.

    Reports only the fields actually present in the generated table. It does
    not derive any per-cycle pulse count or equivalent switching frequency:
    waveform acquisition records every real gate edge as it happens.
    """
    try:
        a_num = int(bank.get("a_num", 0))
    except (TypeError, ValueError):
        a_num = 0
    try:
        seg_num = int(bank.get("seg_num", 0))
    except (TypeError, ValueError):
        seg_num = 0
    return (
        f"{bank.get('name', '?')}: a_num={a_num}, seg_num={seg_num}"
        f"（来自 poly_model.c，仅作模型维度说明）"
    )
