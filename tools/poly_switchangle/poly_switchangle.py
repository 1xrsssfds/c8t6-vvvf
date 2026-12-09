# -*- coding: utf-8 -*-
import numpy as np
import csv
import os
import glob
import re
from collections import OrderedDict

# 【配置】
CSV_DIR = "."
M_STEP = 0.001
GAP_FACTOR = 2.5
# 角度/系数定点位宽。1 << Q_SHIFT 对应 90°。
# 提高到 Q14 可把系数量化与 Horner 取整步长从 90/4096=0.02197° 降到
# 90/16384=0.00549°；系数放大 4 倍后仍在 int16_t 内(上界约 16384)，
# Flash 占用不变。C 端 q_shift 由 PolyModel_t 动态给出，无需改结构体。
# 约束: (uint32_t)(x - x0) << q_shift 不能溢出 uint32，故 Q_SHIFT <= 15。
Q_SHIFT = 14
SCALE = 1 << Q_SHIFT

# 归一化查表坐标域上界。段边界 b[] 是 uint16_t，语义为右开区间
# [b[s], b[s+1])；LUT 段右界须比其最后采样点大 1，后续段若边界重合
# 还要再做一次 +1 单调修正。设上界为 C，则最大边界 <= C+2，
# 要求 C+2 <= 65535，故 C = 65531。这样无论 LUT 段落在序列何处，
# 所有边界都天然是 uint16_t 可表示值，不需要任何事后钳位或回绕兜底。
Q16_COORD_MAX = 65531

TOL_DEG = 0.05
ERR_MAX = 0.05     # 收紧到与 TOL_DEG 一致，杜绝误差 0.05~0.1° 的段被提前接受
JUMP_DEG = 0.5     # 跳变检测绝对阈值（度）：解支切换可能只有 0.5~2°，需低于旧值 2.0
JUMP_FACTOR = 8.0
MIN_PTS = 6
MERGE_EPS = 0.002
POLY_DEG = 5       # 多项式最高阶（候选集合 0..POLY_DEG，由数据择优，不再固定）

# 【自适应策略选择】
# 每一段都独立试遍 0..POLY_DEG 阶多项式与「原始点直存(LUT)」两类策略，
# 先用 C 端位级语义算出每种策略的最大角度误差，再按体积择优：
#   1. 过滤掉误差 > ERR_MAX 的策略；
#   2. 在达标策略中选存储体积最小者（体积相同时选误差更小者）；
#   3. 若所有多项式都超差，则必选 LUT（原始点直存误差恒 <= 0.0055°）。
# 段边界同样由数据决定（跳变/电平/递归误差断点），不按文件名或固定位置特判。
# 不再有「m≈0 震荡前缀强制 LUT」这类写死规则：震荡点由 jump_brk 切成短段，
# 短段在体积比较下自然胜出为 LUT，长段则自然保留为多项式。
STRATEGY_MIN_DEGREE = 0   # 允许的最低阶（0 = 段内常数）
MAX_SPLIT_DEPTH = 8       # LUT 段尝试细分换多项式的最大递归深度（体积优化用）
LUT_M_BYTES = 4           # LUT 中每个 Q16 m 坐标的字节数(poly_m_t)
LUT_A_BYTES = 2           # LUT 中每个 Q14 角度的字节数(int16_t)
SEG_BOUNDARY_BYTES = 2    # 每段边界 b[] 一项(uint16_t)
LUT_SEG_OVERHEAD = 4      # 每个 LUT 段的 lut_off[]+lut_n[] 各一项(uint16_t)

# 旧的震荡前缀检测常量保留但不再使用（见 STRATEGY 说明）。
OSC_JUMP_DEG = 1.0
OSC_MIN_POINTS = 2

# 【全局 Q16 映射范围（调制比 m）】
# None            : 不限制调制比，完全由参与生成的 CSV 的 m 极值自动推导。
#                  个别文件延伸到 1.47 的解支也会被完整保留；配合下面的
#                  ADAPTIVE_FIT 局部拟合域，它不再拖累其它 bank 的拟合精度。
# (min, max) 元组 : 仅在确实需要裁剪时强制锁定（范围外的点会被丢弃）。
GLOBAL_M_RANGE = None

# 【调制比定点格式】poly_model.c/h 中所有调制比一律用该 Q 格式的无符号整数表达，
# 生成物中不再出现任何 float 常量/字段。Q16: 1 LSB = 1/65536 ≈ 1.526e-5。
POLY_M_Q = 16
POLY_M_ONE = 1 << POLY_M_Q

# 【bank 白名单】None = 全部 CSV；填名字列表则只生成指定策略（顺序即 enum 中的
# bank id 顺序），用于产出能装进 STM32 Flash 的精简模型。注意白名单会同时把
# 全局 Q16 映射范围收缩为所选 CSV 的 m 极值，因此不同白名单生成的 .c/.h 必须配套使用。
OUTPUT_BANKS = None

# 【自适应拟合范围 / 自适应步长】
# True : 每个 CSV 按"自身有效调制比范围" [m_min, m_max] 建立局部拟合域 [0,1]，
#        并从该文件真实的 m 采样间隔自动推断步长，用于数据块断裂检测与分段合并。
#        只有高调制比段的文件（如 L2Chm15Alt1: [1.039, 1.273]）就只在该段内拟合，
#        不会把拟合坐标浪费在它根本没有数据的低调制比区。
#        输出时局部坐标会线性换算回全局 Q16，poly_model.c/h 格式与寻址语义不变。
# False: 退回旧行为——所有 CSV 共用全局归一化坐标和固定 M_STEP。
ADAPTIVE_FIT = True
# None = 自动从每个文件的 m 序列中位数间隔推断；也可填固定步长（单位：m）覆盖。
ADAPTIVE_STEP = None
# 文件 m 跨度小于该值时不启用局部归一化（退化为全局坐标，避免除零）。
ADAPTIVE_MIN_SPAN = 1e-6

# 【系数存储位宽】
# None  = 按实际系数范围自动选择（int16_t 优先，放不下时回退 int32_t）
# "int16_t" / "int32_t" = 强制指定；若实际系数超出该类型范围则直接报错退出
# 系数值本身与位宽无关，切换位宽不改变任何数值结果，只改变 Flash 占用。
COEFF_TYPE_OVERRIDE = None
COEFF_TYPE_LIMITS = {"int16_t": 32767, "int32_t": 2147483647}
COEFF_TYPE_BITS = {"int16_t": 16, "int32_t": 32}

# 【策略名字符串（供上位机读取）】
# True : 每个 bank 生成可读名字字符串（如 "L2Chm3Alt1"），写进 SwitchAngleBank_t.name，
#        并导出 switchangle_bank_names[] 供上位机按 enum id 直接索引显示。
#        代价: Flash 增加 字符串字节 + 4*bank数 的指针表（本工程约 60 字节）。
# False: 不生成任何名字，Flash 最小；上位机只能拿到 enum 数值，无法读取具体名字。
# 注意: name 字段追加在 SwitchAngleBank_t 末尾，不改变原有字段的偏移/取值。
EMBED_BANK_NAMES = True


def load(csv_file):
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
        print(f"[{os.path.basename(csv_file)}] 解析表头成功: m(列{idx_m}), a列{idx_a}, s列{idx_s}")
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
    if len(x) < 2:
        return [(0, len(x) - 1)]
    d = np.diff(x)
    # x is normalized to either the global or the per-file local m range.
    # step is the real sampling step of this file (in m units); m_span is the
    # span that x was normalized with, so the threshold is always GAP_FACTOR
    # sampling steps wide regardless of how narrow the file's range is.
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
    d = np.abs(np.diff(c))
    if len(d) == 0:
        return []
    thr = max(JUMP_DEG, JUMP_FACTOR * np.median(d))
    k = np.where(d > thr)[0]
    return ((x[k] + x[k + 1]) / 2).tolist()


def rec_brk(x, y, out):
    stack = [(0, len(x))]
    while stack:
        lo, hi = stack.pop()
        n = hi - lo
        if n < 2 * MIN_PTS:
            continue
        xs, ys = x[lo:hi], y[lo:hi]
        deg = min(POLY_DEG, n - 1)
        # 中心化后再拟合：多项式空间不变、残差完全等价，但 Vandermonde 矩阵
        # 条件数大幅下降，消除窄区间上的 RankWarning 与病态系数。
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

    三点与 C 端 eval_raw()/eval_angle_q32() 的位级语义严格对齐：
      * 目标角度先钳位到 [0,90]：C 端最终会 min(val, Q32_90)，
        若拿 >90 的原始 CSV 值当拟合目标，会把钳位产生的差值虚报成误差。
      * 单点段 / x0==x1 退化段：直接输出常数系数。np.polyfit 在单点上
        强制 1 阶会得到无意义的病态系数，是过去 n<=2 段大误差的主因。
      * u 在 [0,1] 归一化后 polyfit 条件数良好；不在此处做中心化缩放，
        否则展开回 u 幂时系数会放大到抵消，反而恶化 Q14 定点误差。
    """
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
        # 0 阶（段内常数）：取算术平均，量化后为单一常数系数。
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

    C 端已全面改为四舍五入：
      * 段内归一化 u = (num + den/2) / den
      * Horner 每一步 ((y*u + 2^(q_shift-1)) >> q_shift)
      * 角度 Q_SHIFT -> Q32 同样加半 LSB 再右移
    Python 的 >> 对负数同样是向下取整(算术右移)，与 ARM GCC 行为一致，
    因此这里的校验结果与下位机实际输出严格对应。
    rounding=False 可复现旧的截断语义，用于回归对比。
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
        # 与 C 端一致：目标角度钳位到 [0,90]。CSV 中少量 >90° 的解
        # (最高 94.29°) 会被固件钳位，不能计入拟合误差。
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
    n = int(mk.sum())
    if n == 0:
        return None

    # --- 候选 1：逐阶多项式 ---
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
            # 达标者优先体积；体积相同取误差更小
            if poly_best is None or (b, worst) < (poly_best[0], poly_best[1]):
                poly_best = (b, worst, coeffs, deg)

    # --- 候选 2：LUT 直存 ---
    lut_err, lut_mx, lut_ma = lut_err_and_coord(xv, yv, na, mk, qa, qb)
    lut_b = lut_storage_bytes(n, na)

    # --- 达标者中按体积择优 ---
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

    # 所有多项式都超差：LUT 必达标（原始点量化误差 <=0.0055°）
    return {'kind': 'lut', 'coeffs': None, 'deg': None,
            'mx': lut_mx, 'ma': lut_ma, 'err': lut_err,
            'bytes': lut_b, 'n': n}


def detect_oscillation_prefix(m, A):
    """检测从 m=0 开始的连续震荡区（逐点跳变，多项式不可拟合）。

    返回 (osc_n, osc_m, osc_angles)：
      osc_n      震荡区包含的采样点数（从索引 0 开始连续震荡的点数）
      osc_m      震荡区的 m 值数组（等步长）
      osc_angles 震荡区的角度值数组 shape=(osc_n, na)
    若震荡区长度 < OSC_MIN_POINTS，返回 (0, None, None)。
    震荡判定：任一角度列在相邻采样点间跳变 > OSC_JUMP_DEG。
    """
    if len(m) < 3:
        return 0, None, None
    na = A.shape[1]
    osc = np.zeros(len(m), dtype=bool)
    for j in range(na):
        d = np.abs(np.diff(A[:, j]))
        for k in np.where(d > OSC_JUMP_DEG)[0]:
            osc[k] = True
            osc[k + 1] = True
    # 从索引 0 开始连续震荡的终点
    end = 0
    while end < len(m) and osc[end]:
        end += 1
    # 震荡区至少要包含 OSC_MIN_POINTS 个点，且不能吃掉全部数据
    if end < OSC_MIN_POINTS or end >= len(m) - MIN_PTS:
        return 0, None, None
    return end, m[:end], A[:end]


def process_file(csv_file, data, global_m_min, global_m_max):
    m, A, S = data
    # 丢弃落在全局映射范围之外的数据点（例如 L2She5Default 中 m>1.273 的超范围段）。
    # 若仅做 np.clip，这些点会全部堆叠在 x=1 边界，导致分段拟合退化，因此显式剔除。
    keep = (m >= global_m_min - 1e-9) & (m <= global_m_max + 1e-9)
    n_drop = int((~keep).sum())
    if n_drop:
        print(f"  丢弃 {n_drop} 个超出全局范围 [{global_m_min:.6g}, {global_m_max:.6g}] 的数据点")
        m, A = m[keep], A[keep]
        S = S[keep] if S is not None else None
    if len(m) == 0:
        print(f"  ⚠️ 该文件在全局范围内无有效数据点，跳过")
        return [], float('nan'), float('nan'), None
    g_span = global_m_max - global_m_min
    if g_span <= 0:
        raise ValueError("所有 CSV 的调制比范围无效：最大值必须大于最小值")

    # 不再按「m≈0 震荡前缀」等固定规则切出特例。
    # 逐点震荡由 jump_brk() 在数据跳变处自然切成短段，随后由 choose_strategy()
    # 按误差+体积自动判定用低阶多项式还是 LUT 直存。整条链路仅由数据驱动。

    f_m0, f_m1 = float(m[0]), float(m[-1])
    f_span = f_m1 - f_m0

    # --- 自适应步长：用该文件真实的 m 采样间隔，取代写死的全局 M_STEP ---
    if ADAPTIVE_STEP is not None:
        dm = float(ADAPTIVE_STEP)
    else:
        d = np.diff(m)
        d = d[d > 0]
        dm = float(np.median(d)) if len(d) else float(M_STEP)
        if not np.isfinite(dm) or dm <= 0:
            dm = float(M_STEP)

    # --- 自适应拟合范围：按文件自身有效 m 区间建立局部归一化拟合域 [0,1] ---
    # 只有高调制比段的文件就只在该段内拟合；输出前再线性映射回全局 Q16，
    # 因此 poly_model.c/h 的坐标语义、结构体和输出格式完全不变。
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
    # 合并阈值定义在拟合域坐标上：最小可分辨段宽 = MERGE_EPS × 本文件跨度。
    # 跨度越窄的文件分段越细，等价于"步长随调制比范围自动缩放"。
    merge_eps = MERGE_EPS

    na = A.shape[1]
    print(f"  数据加载完成: 共 {len(m)} 个有效数据点, {na} 个角度列, "
          f"CSV调制比范围[{f_m0:.6g}, {f_m1:.6g}], "
          f"全局Q16映射范围[{global_m_min:.6g}, {global_m_max:.6g}]")
    if use_adaptive:
        print(f"  自适应拟合: 拟合域=[{f_m0:.6g}, {f_m1:.6g}] (跨度{f_span:.6g}), "
              f"采样步长dm={dm:.6g}, 回映射Q16[{qa*Q16_COORD_MAX:.0f}, {(qa+qb)*Q16_COORD_MAX:.0f}]")

    blocks = find_blocks(x, fit_span, dm)
    if len(blocks) > 1:
        print(f"  检测到 {len(blocks)} 个连续数据块 (含 {len(blocks)-1} 个无解中断区)")

    blocks_info = []
    for (s, e) in blocks:
        if e <= s:
            continue
        xb, Ab = x[s:e+1], A[s:e+1]
        Sb = S[s:e+1] if S is not None else None
        x0b, x1b = xb[0], xb[-1]
        # 硬边界（跳变点/状态断点）：必须保留，不参与 merge 的 eps 合并。
        # 否则跳变点两侧的段会跨越跳变，5 阶多项式在跳变处系数爆炸。
        hard = set()
        for j in range(na):
            hard.update(jump_brk(xb, Ab[:, j]))
        if Sb is not None:
            hard.update(detect_state_breaks(xb, Sb))
        # 递归误差断点：可合并。
        rec = set()
        for j in range(na):
            rec_brk(xb, Ab[:, j], rec)
        # 硬边界独立保留；递归断点若与硬边界过近则丢弃（硬边界更权威）。
        hard_b = sorted(b for b in hard if x0b < b < x1b)
        rec_b = merge([b for b in rec if x0b < b < x1b], merge_eps)
        all_b = list(hard_b)
        for b in rec_b:
            if all(not (abs(b - h) < merge_eps) for h in hard_b):
                all_b.append(b)
        fb = merge([x0b] + all_b + [x1b], 1e-12)  # 只排序去重，不再按 eps 吞点
        segs = []
        for i in range(len(fb) - 1):
            mk = (xb >= fb[i]) & (xb <= fb[i + 1])
            if mk.sum() == 0:
                if segs:
                    segs[-1][1] = fb[i + 1]
                continue
            segs.append([fb[i], fb[i + 1], mk])
        # 体积自适应：点数 < MIN_PTS 的段（跳变密集，多项式拟合不划算）
        # 不强制合并到相邻段，而是留待后面判为 LUT 段（直接存原始数据）。
        # 其余段正常走多项式拟合。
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
        # LUT 胜出：尝试对半细分，看子段能否用多项式达标且总体积更小。
        xm = float(np.median(xv[mk]))
        mk1, mk2 = mk & (xv <= xm), mk & (xv >= xm)
        if int(mk1.sum()) < MIN_PTS or int(mk2.sum()) < MIN_PTS:
            return [to_seg(x0, x1, st)]
        left = optimize(xv, yv, x0, xm, mk1, depth + 1)
        right = optimize(xv, yv, xm, x1, mk2, depth + 1)
        sub_bytes = sum(s['bytes'] for s in left + right)
        # 细分多出一段的边界开销，只有明显更省才采用（避免碎片化）。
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
        print(f"  策略择优: {len(final)} 段 = 多项式 {n_poly} + LUT直存 {n_lut}, "
              f"估算系数+表 {sum(s['bytes'] for s in final)} 字节")
        block_regions = []
        for seg in final:
            # 电平序列用段中点采样（固件仅用其判断电平序列，与策略无关）。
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
                # 段边界在拟合域坐标上，映射回全局 Q16 归一化坐标。
                # 注意 seg['mx'] 在 make_lut() 内已用 qa+qb 换算成全局 Q16，
                # 这里不可重复映射。
                seg['x0'] = gx(seg['x0'])
                seg['x1'] = gx(seg['x1'])
            mapped.append((gx(r0), gx(r1), segs_i, pat, na))
        file_regions = mapped

    # 不再有独立震荡前缀：所有段（含原震荡区）均由通用策略择优产生。
    return file_regions, f_m0, f_m1, None


def m_to_q(value):
    """调制比 -> Q16 无符号定点整数（四舍五入）。生成物中不再出现浮点常量。"""
    return int(round(float(value) * POLY_M_ONE))


def c_float(value):
    """仅保留给调试/文档使用；poly_model.c/h 的编译内容已全部定点化。"""
    s = f"{value:.9g}"
    if "." not in s and "e" not in s.lower():
        s += ".0"
    return s + "f"


def main():
    # 目录里可能混有分析产物（waveform_profile.csv 等），按前缀排除，避免被当成输入。
    csv_files = [f for f in sorted(glob.glob(os.path.join(CSV_DIR, "*.csv")))
                 if not os.path.basename(f).startswith(("waveform_", "poly_"))]
    if OUTPUT_BANKS is not None:
        want = set(OUTPUT_BANKS)
        csv_files = [f for f in csv_files
                     if os.path.splitext(os.path.basename(f))[0] in want]
        print(f"BANK 白名单: 仅生成 {len(csv_files)} 个策略 "
              f"{[os.path.splitext(os.path.basename(f))[0] for f in csv_files]}")
    if not csv_files:
        print(f"在目录 '{CSV_DIR}' 中未找到可生成的 CSV 文件。")
        return
    print(f"找到 {len(csv_files)} 个 CSV 文件: {[os.path.basename(f) for f in csv_files]}\n")

    # Load each CSV once so the shared Q16 coordinate range comes from the
    # actual input data rather than fixed modulation-ratio limits.
    loaded_files = OrderedDict()
    for csv_file in csv_files:
        try:
            loaded_files[csv_file] = load(csv_file)
        except Exception as e:
            print(f"  ❌ 加载 {csv_file} 时出错: {e}")

    if not loaded_files:
        print("没有可用的 CSV 数据，退出。")
        return

    if GLOBAL_M_RANGE is not None:
        global_m_min, global_m_max = float(GLOBAL_M_RANGE[0]), float(GLOBAL_M_RANGE[1])
        print(f"全局 Q16 映射范围已锁定为配置值 GLOBAL_M_RANGE: "
              f"[{global_m_min:.9g}, {global_m_max:.9g}]")
    else:
        global_m_min = min(float(data[0][0]) for data in loaded_files.values())
        global_m_max = max(float(data[0][-1]) for data in loaded_files.values())
        print(f"CSV 数据确定的全局 Q16 映射范围: "
              f"[{global_m_min:.9g}, {global_m_max:.9g}]")
    if global_m_max <= global_m_min:
        print(f"所有 CSV 的调制比范围无效: [{global_m_min}, {global_m_max}]。退出。")
        return
    print()

    all_regions = []
    bank_ranges = OrderedDict()
    for csv_file, data in loaded_files.items():
        print(f"{'='*20} 开始处理: {os.path.basename(csv_file)} {'='*20}")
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
            if regions:
                bank_ranges[safe] = (file_m_min, file_m_max)
            print(f"  ✅ 提取了 {len(regions)} 个区域\n")
        except Exception as e:
            print(f"  ❌ 处理 {csv_file} 时出错: {e}\n")
            continue

    if not all_regions:
        print("没有成功提取任何区域，退出。")
        return

    # ===== 自动汇总: 每个CSV一个bank(名字→区域表) =====
    banks = OrderedDict()
    for prefix, r0, r1, segs_i, pat, na, fname, file_m_min, file_m_max in all_regions:
        base = os.path.splitext(os.path.basename(fname))[0]
        safe = re.sub(r'[^a-zA-Z0-9_]', '_', base)
        if safe and safe[0].isdigit():
            safe = 'M_' + safe
        qs = int(np.floor(r0 * Q16_COORD_MAX + 1e-9))
        qe = int(np.ceil(r1 * Q16_COORD_MAX - 1e-9))
        banks.setdefault(safe, []).append((qs, qe, prefix))

    # ===== 系数位宽自适应 =====
    # 每个 (角度列, 分段) 独立拟合，系数绝对值不随开关角数量增长：
    #   c[0] = 角度(x0)/90 * 2^Q_SHIFT，开关角恒在 [0,90]，故 |c[0]| <= 2^Q_SHIFT；
    #   高阶项由段内平滑度决定，分段越窄高阶项越小。
    # 因此这里对全部已生成系数做一次上界校验，再决定存储位宽。
    coeff_max = 0
    for (_pfx, _r0, _r1, _segs, _pat, _na, _fn, _fm0, _fm1) in all_regions:
        for _seg in _segs:
            if _seg['kind'] != 'poly':
                continue
            for _col in _seg['coeffs']:
                for _v in _col:
                    if abs(int(_v)) > coeff_max:
                        coeff_max = abs(int(_v))

    if COEFF_TYPE_OVERRIDE:
        poly_coeff_type = COEFF_TYPE_OVERRIDE
        if poly_coeff_type not in COEFF_TYPE_LIMITS:
            raise ValueError(f"COEFF_TYPE_OVERRIDE 取值非法: {poly_coeff_type}")
    elif coeff_max <= COEFF_TYPE_LIMITS["int16_t"]:
        poly_coeff_type = "int16_t"
    elif coeff_max <= COEFF_TYPE_LIMITS["int32_t"]:
        poly_coeff_type = "int32_t"
    else:
        raise OverflowError(f"系数绝对值 {coeff_max} 超出 int32 范围，无法生成")

    coeff_limit = COEFF_TYPE_LIMITS[poly_coeff_type]
    coeff_bits = COEFF_TYPE_BITS[poly_coeff_type]
    _ACTIVE_COEFF_TYPE[0] = poly_coeff_type   # 体积估算与最终位宽一致
    if coeff_max > coeff_limit:
        raise OverflowError(
            f"系数绝对值 {coeff_max} 超出 {poly_coeff_type} 上限 {coeff_limit}。"
            f"请将 COEFF_TYPE_OVERRIDE 设为 None 或 \"int32_t\"。")
    if coeff_max == 0:
        headroom = float('inf')
    else:
        headroom = coeff_limit / coeff_max

    print(f"  系数绝对值上界: {coeff_max}  ->  存储类型 {poly_coeff_type} "
          f"(上限 {coeff_limit}, 余量 {headroom:.2f}x)")

    print("正在生成 C 代码文件...")
    with open("poly_model.c", "w", encoding='utf-8') as f:
        f.write('#include "poly_model.h"\n\n')
        # 全局调制比范围：Q16 定点整数，无浮点。
        f.write(f"const poly_m_t poly_model_m_min_q = {m_to_q(global_m_min)}U;\n")
        f.write(f"const poly_m_t poly_model_m_max_q = {m_to_q(global_m_max)}U;\n\n")
        m_span = global_m_max - global_m_min
        for prefix, r0, r1, segs_i, pat, na, fname, file_m_min, file_m_max in all_regions:
            lv = list(pat) if pat else [0] * (na + 1)
            if len(lv) < na + 1:
                lv += [0] * (na + 1 - len(lv))
            lv = lv[:na + 1]
            qs, qe = int(np.floor(r0*Q16_COORD_MAX+1e-9)), int(np.ceil(r1*Q16_COORD_MAX-1e-9))
            f.write(f"/* ===== Model: {prefix} (来源: {fname}) =====\n")
            region_m0 = global_m_min + r0 * m_span
            region_m1 = global_m_min + r1 * m_span
            n_lut = sum(1 for s in segs_i if s['kind'] == 'lut')
            f.write(f" * CSV调制比范围: [{file_m_min:.9g}, {file_m_max:.9g}]\n")
            f.write(f" * 模型区域范围: [{region_m0:.9g}, {region_m1:.9g}]  q16:[{qs}, {qe}]\n")
            f.write(f" * Q16映射范围  : [{global_m_min:.9g}, {global_m_max:.9g}]\n")
            f.write(f" * 电平序列: {{{', '.join(map(str, lv))}}}\n")
            f.write(f" * 分段数  : {len(segs_i)} (多项式 {len(segs_i)-n_lut}, LUT直存 {n_lut})\n")
            f.write(f" */\n")
            br = [segs_i[0]['x0']] + [s['x1'] for s in segs_i]
            # br 是归一化 [0,1]，乘 Q16_COORD_MAX 后必落在 [0, 65531]。
            bu = [max(0, int(round(b * Q16_COORD_MAX))) for b in br]
            # LUT 段必须包含其最后一个采样点：固件 eval_raw 用 x>=b[s+1]
            # 切换段，故右界要比最后点 xq 至少大 1。LUT 段位于序列末尾，
            # 其 xq <= Q16_COORD_MAX = 65531，所以 xq+1 <= 65535，
            # 恰好是 uint16_t 可表示的最大值——边界天然合法，无需钳位。
            for si, seg in enumerate(segs_i):
                if seg['kind'] == 'lut' and si + 1 < len(bu):
                    last_mx = seg['mx'][-1]
                    if bu[si + 1] <= last_mx:
                        bu[si + 1] = last_mx + 1
            for k in range(1, len(bu)):
                if bu[k] <= bu[k - 1]:
                    bu[k] = bu[k - 1] + 1
            f.write(f"const uint16_t {prefix}_b[{len(bu)}] = {{{', '.join(map(str, bu))}}};\n")
            f.write(f"const int8_t {prefix}_lv[{na+1}] = {{{', '.join(map(str, lv))}}};\n")

            # --- 多项式系数：LUT 段用 0 占位（不会参与求值） ---
            f.write(f"const poly_coeff_t {prefix}_c[{na}][{len(segs_i)}][6] = {{\n")
            for j in range(na):
                f.write("  {\n")
                for s in segs_i:
                    if s['kind'] == 'poly':
                        co = s['coeffs'][j]
                    else:
                        co = [0, 0, 0, 0, 0, 0]
                    f.write("    {%d, %d, %d, %d, %d, %d},\n" % tuple(int(v) for v in co))
                f.write("  },\n")
            f.write("};\n")

            # --- LUT 池：把所有 LUT 段的原始采样点打包 ---
            # 段类型表用 uint8：0xFF=多项式，其余=LUT 段序号(0-based)。
            # 单模型 LUT 段数上限 254（0xFF 保留给多项式），实际远小于此。
            if n_lut >= 255:
                raise OverflowError(f"{prefix}: LUT 段数 {n_lut} 超出 uint8 段类型表上限 254")
            lut_m_pool = []
            lut_a_pool = []
            seg_lut = []          # 每段: 0xFF=poly, 否则=LUT段序号(0-based)
            lut_off, lut_cnt = [], []
            lut_idx = 0
            for s in segs_i:
                if s['kind'] == 'poly':
                    seg_lut.append(0xFF)
                    continue
                seg_lut.append(lut_idx)
                lut_off.append(len(lut_m_pool))
                cnt = len(s['mx'])
                lut_cnt.append(cnt)
                lut_m_pool.extend(s['mx'])
                lut_a_pool.extend(s['ma'])
                lut_idx += 1
            f.write(f"const uint8_t {prefix}_seg_lut[{len(segs_i)}] = "
                    f"{{{', '.join('0xFF' if v == 0xFF else str(v) for v in seg_lut)}}};\n")
            if n_lut > 0:
                f.write(f"const uint16_t {prefix}_lut_off[{n_lut}] = {{{', '.join(map(str, lut_off))}}};\n")
                f.write(f"const uint16_t {prefix}_lut_n[{n_lut}] = {{{', '.join(map(str, lut_cnt))}}};\n")
                # Q16 坐标恒在 0..Q16_COORD_MAX，用 uint16_t 而非 poly_m_t(uint32)，省一半 Flash。
                f.write(f"const uint16_t {prefix}_lut_m[{len(lut_m_pool)}] = "
                        f"{{{', '.join(str(v)+'U' for v in lut_m_pool)}}};\n")
                f.write(f"const int16_t {prefix}_lut_a[{len(lut_a_pool)}][{na}] = {{\n")
                for row in lut_a_pool:
                    f.write("  {" + ", ".join(map(str, row)) + "},\n")
                f.write("};\n")
                lm, lo, ln, la, lk = (f"{prefix}_lut_m", f"{prefix}_lut_off",
                                      f"{prefix}_lut_n", f"{prefix}_lut_a", f"{prefix}_seg_lut")
            else:
                lm = lo = ln = '0'
                la_ptr = '0'
                lk = f"{prefix}_seg_lut"
            if n_lut > 0:
                la_ptr = f"&{la}[0][0]"
            f.write(f"const PolyModel_t model_{prefix} = {{"
                    f"{na}, {len(segs_i)}, {Q_SHIFT}, {prefix}_b, "
                    f"&{prefix}_c[0][0][0], {prefix}_lv, "
                    f"{lk}, {lo}, {ln}, {lm}, {la_ptr}}};\n\n")

        f.write("const ModelRegion_t model_regions[] = {\n")
        for prefix, r0, r1, segs_i, pat, na, fname, file_m_min, file_m_max in all_regions:
            qs, qe = int(np.floor(r0*Q16_COORD_MAX+1e-9)), int(np.ceil(r1*Q16_COORD_MAX-1e-9))
            f.write(f"  {{ {qs}, {qe}, &model_{prefix} }},  /* {fname} */\n")
        f.write(f"}};\nconst uint16_t model_region_num = {len(all_regions)};\n")

        # ===== 自动生成: switchangle 策略bank =====
        f.write("\n/* ===== switchangle 策略bank: 每个CSV自动生成 ===== */\n")
        for safe, items in banks.items():
            f.write(f"static const ModelRegion_t switchangle_bank_{safe}[{len(items)}] = {{\n")
            for qs, qe, prefix in items:
                f.write(f"  {{ {qs}, {qe}, &model_{prefix} }},\n")
            f.write("};\n")
        if EMBED_BANK_NAMES:
            # 策略名字符串：enum 里是编译期符号，固件运行期/上位机拿不到，
            # 必须以真实字符串常量落到 .rodata，并按 enum id 顺序索引。
            f.write("\n/* 策略名字符串: enum id -> 可读名字，供上位机按 id 显示/选择 */\n")
            for safe in banks.keys():
                f.write(f'const char switchangle_name_{safe}[] = "{safe}";\n')
        f.write("\nconst SwitchAngleBank_t switchangle_banks[SWITCHANGLE_STRAT_NUM] = {\n")
        for safe, items in banks.items():
            bank_m_min, bank_m_max = bank_ranges[safe]
            tail = f", switchangle_name_{safe}" if EMBED_BANK_NAMES else ""
            f.write(f"  {{ switchangle_bank_{safe}, {len(items)}, "
                    f"{m_to_q(bank_m_min)}U, {m_to_q(bank_m_max)}U{tail} }},\n")
        f.write("};\n")
        if EMBED_BANK_NAMES:
            f.write("\n/* 按 enum id 索引的名字表: switchangle_bank_names[id] */\n")
            f.write("const char *const switchangle_bank_names[SWITCHANGLE_STRAT_NUM] = {\n")
            for safe in banks.keys():
                f.write(f"  switchangle_name_{safe},\n")
            f.write("};\n")

    with open("poly_model.h", "w", encoding='utf-8') as hdr:
        hdr.write(f'''#ifndef POLY_MODEL_H
#define POLY_MODEL_H
#include <stdint.h>

/* ===== 全文件统一定点表达，无任何浮点字段/常量 =====
 * 调制比: Q{POLY_M_Q} 无符号整数, 1 LSB = 1/{POLY_M_ONE}; m_q = round(m * POLY_M_ONE)。
 * 查表坐标: q16 = (m_q - poly_model_m_min_q) * 65533
 *                 / (poly_model_m_max_q - poly_model_m_min_q)。
 * 角度: Q{Q_SHIFT} 定点, (1 << q_shift) 对应 90 度。
 */
#define POLY_M_Q       {POLY_M_Q}U
#define POLY_M_ONE     (1UL << POLY_M_Q)
typedef uint32_t poly_m_t;

/* 系数存储位宽由生成时的实际系数上界自适应选定；.c 中数组一律写成 poly_coeff_t。 */
typedef {poly_coeff_type} poly_coeff_t;
#define POLY_COEFF_BITS    {coeff_bits}
#define POLY_COEFF_MAX_ABS {coeff_max}

''')
        hdr.write('''typedef struct {
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    const uint16_t *b;
    const poly_coeff_t *c;
    const int8_t *lv;
    /* 段类型表(uint8): seg_lut[s]==0xFF 表示该段用多项式 c[]；
     * 否则该段用 LUT 直存，值为其在 lut_off/lut_n 中的段序号(0..254)。
     * 生成端对每段按误差+体积自动择优，不依赖文件名或固定规则。 */
    const uint8_t *seg_lut;
    const uint16_t *lut_off;       /* 每个 LUT 段在池中的起始点下标 */
    const uint16_t *lut_n;         /* 每个 LUT 段的点数 */
    const uint16_t *lut_m;         /* LUT 池：所有点的 Q16 调制比(0..65533) */
    const int16_t *lut_a;          /* LUT 池：所有点的 Q14 角度 [point][a_num] */
} PolyModel_t;

typedef struct {
    /* Q16 coordinates mapped using poly_model_m_min_q / poly_model_m_max_q. */
    uint16_t start;
    uint16_t end;
    const PolyModel_t *model;
} ModelRegion_t;

/* 编译期位宽一致性断言：应用代码若按别的位宽访问系数会触发编译错误。 */
typedef char poly_coeff_size_check[
    (sizeof(poly_coeff_t) == (POLY_COEFF_BITS / 8)) ? 1 : -1];

extern const ModelRegion_t model_regions[];
extern const uint16_t model_region_num;

/* Global modulation-ratio range used to map m_q -> q16 (both pure integers). */
extern const poly_m_t poly_model_m_min_q;
extern const poly_m_t poly_model_m_max_q;

/* ===== switchangle 策略常量: 每个CSV自动生成 ===== */
enum {
''')
        for idx, safe in enumerate(banks.keys()):
            hdr.write(f"    {safe} = {idx},\n")
        hdr.write('''    SWITCHANGLE_STRAT_NUM
};

/* 本头文件仅描述查表模型数据；应用侧策略常量由应用头文件定义，
 * 不由生成器写入，以保证模型文件可独立复制替换。 */

typedef struct {
    const ModelRegion_t *regions;
    uint16_t num;
    /* Valid modulation-ratio range from this bank's source CSV, in poly_m_t. */
    poly_m_t m_min_q;
    poly_m_t m_max_q;
''')
        if EMBED_BANK_NAMES:
            hdr.write('''    /* 策略名字符串(如 "L2Chm3Alt1")，供上位机读取；追加在末尾以保持原有字段偏移。 */
    const char *name;
''')
        hdr.write('''} SwitchAngleBank_t;

extern const SwitchAngleBank_t switchangle_banks[SWITCHANGLE_STRAT_NUM];
''')
        if EMBED_BANK_NAMES:
            hdr.write('''/* enum id -> 名字: switchangle_bank_names[id]，与 switchangle_banks[id].name 一致 */
extern const char *const switchangle_bank_names[SWITCHANGLE_STRAT_NUM];
''')
        hdr.write('''
#endif
''')

    print(f"✅ 生成完成! 共 {len(all_regions)} 个区域, {len(banks)} 个策略bank。")
    for safe, items in banks.items():
        print(f"   #define {safe} {list(banks.keys()).index(safe)}  ({len(items)} 个区域)")
    print("   输出文件: poly_model.c, poly_model.h")


if __name__ == "__main__":
    main()