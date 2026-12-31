# DTC 直接转矩控制逻辑（DSC 核心）

固件 DTC 的波形生成完整实现：`Core/Src/dtc.c` 内联的 DSC（Direct Self-Control 滞环）核心算法，以及同文件的命令解析、参数映射、TIM3/TIM1 控制、相位交接与采样调度。核心逐函数对应《DSC还原.html》的 `dscEntry` / `dsc18NextSector` / `dsc18ActiveVec` / `dsc6NextSector` / `dsc6ActiveVec` / `minZeroVector` 与 `hyst_wide` / `hyst_tight` 分支，以纯整数定点实现。旧 DTC 兼容层与独立文件 `dtc_dsc_core.c/h` 已移除，核心仅保留在 `dtc.c`（可用 `DSC_HOST_CORE_ONLY` 裁掉 HAL 依赖做主机对拍）。

---

## 一、波形的原理与产生

### 1.1 DSC 的基本思想

直接转矩控制不生成连续参考波，也不使用载波。三相逆变器的 8 个开关状态给出 6 个有源电压矢量与 2 个零矢量（000、111）。每个控制拍选一个电压矢量施加到电机，让定子磁链沿对应方向推进或被零矢量“停住”，以滞环方式跟踪给定磁链轨迹。

固件控制拍为 20 kHz（TIM3 中断），与 HTML 的滞环更新周期 `ctrlDt = 1/20000 s` 一致。DSC 核心有两种磁链几何与两种带宽模型：

| 项目 | 取值 | 来源 |
|---|---|---|
| 磁链几何 | 18 态削角六边形（默认）/ 6 态六边形 | `DTCConfig_t.edges`：`DTC_EDGES_18` → 18 态，`DTC_EDGES_6` → 6 态 |
| 滞环模型 | `hyst_wide` 固定带宽 / `hyst_tight` 随频率与调制比 | `DTCConfig_t.model`：`DTC_MODEL_WIDE` → wide，`DTC_MODEL_TIGHT` → tight |
| 目标开关频率 | 默认 500 Hz（250～750） | `DTCConfig_t.band_hz` |
| 满调制基频 | 默认 68 Hz（48～85 Hz） | `DTCConfig_t.base_freq_x10`（×0.1 Hz，默认 680） |
| 抖动强度 | 默认 1.0（0～1.6） | `DTCConfig_t.jitter_x1000`（×1000，默认 1000） |
| 闭环保守带 | TN28 配方内置 400～800 Hz | 固件内部常量 `DSC_RECIPE_BAND_MIN_HZ` / `MAX_HZ` |
| 满调制调制比 | 18 态 1.232994 / 6 态 1.273240 | `DSC_MMAX18_Q16=80805` / `DSC_MMAX6_Q16=83443` |

![图 1 两电平逆变器六个有源电压矢量](https://raw.githubusercontent.com/1xrsssfds/c8t6-vvvf/main/theory/images/dtc_01_active_vectors.png)

逻辑开关矢量编码为 `a<<2 | b<<1 | c`（`vec`），经 `dsc_core_vec_to_state()` 映射为 TIM1 上桥状态位（bit0=U、bit1=V、bit2=W）：

```
state = ((vec >> 2) & 1) | ((vec >> 1) & 2) | ((vec & 1) << 2)
```

与 SPWM/开关角引擎、`GPIOA->IDR>>8` 采样及 `DTC_CaptureForHandover()` 交接使用的三比特状态位序一致。

### 1.2 配置参数映射

`DTCConfig_t` 仅含 HTML 暴露的 5 项 DSC 参数，每个策略频段以固定 5 列 `DTCFG` 下发并随 68 B 参数打包记录固化；HTML 之外的 1/f 钳位、拐点 K、环宽上下限、DTC 调制比块与 `DTCADV` 全局参数均不再保留：

| 字段 | DTCFG 列 | 默认（TN28） | DSC 含义 |
|---|---|---|---|
| `model` | 1 | 0（宽滞环） | `DTC_MODEL_WIDE` → `hyst_wide`；`DTC_MODEL_TIGHT` → `hyst_tight` |
| `edges` | 2 | 18 | `DTC_EDGES_18` → 18 态；`DTC_EDGES_6` → 6 态 |
| `band_hz` | 3 | 500 | 目标开关频率（250–750 Hz） |
| `base_freq_x10` | 4 | 680（68.0 Hz） | V/f 满调制基频（480–850，即 48–85 Hz） |
| `jitter_x1000` | 5 | 1000（1.0） | 抖动强度（0–1600，即 0–1.6） |

线协议行格式：`,DTCFG,model,edges,band_hz,base_freq_x10,jitter_x1000`。

固件内部固化的运行门限（不向上位机暴露）：静音频率 0.5 Hz、静音调制比 0.020、软启动 5 ms、V/f 偏置 0.035（`DTC_VF_BOOST_Q16=2294`）、宽滞环 40 ms 闭环守旧带 400～800 Hz（`DSC_RECIPE_BAND_MIN/MAX_HZ`）。参数打包记录不含任何填充字节，DTC 的 5 个字段紧凑排列，记录总长 68 B。

### 1.3 调制比 m 与调制深度 D

网页的 `computeVfMod(freq)` 为

```
m = boost + (topM − boost) × freq / max(20, baseFreq)，并限幅到 [0, topM]
boost 默认 0.035，topM 随几何取 1.232994（18 态）或 1.273240（6 态），baseFreq 默认 68 Hz
```

固件 `dtc_commanded_modulation_q16()` 直接复现该线性段：

```
base_freq_x10 = max(200, config.base_freq_x10)            （20.0 Hz 下限，与网页 max(20, baseFreq) 一致）
boost_q16 = DTC_VF_BOOST_Q16 = 2294                        （0.035，钳位不超过 top）
top = edges == 6 ? 83443 : 80805                           （Q16，1.273240 / 1.232994）
m = boost + (top − boost) × freq_x10 / base_freq_x10，钳位到 top
```

18 态在 68 Hz 处达到 1.232994，6 态在 68 Hz 处达到 1.273240（主机 DFT 验证最大误差 18 态 1.39e−5、6 态 1.06e−5）。

核心收到 `m_q16` 后由 `dsc_core_prepare()` 计算：

```
D = clamp(m / Mmax, 0.04, 1.0)            (Q16，d_q16)
full_mod = (D >= 0.996)                     (DSC_FULL_MOD_Q16=65274)
d0_init = clamp(1 − m / Mmax, 0, 0.98)      (Q28，初始零矢量占空滤波值)
step_scale = 6·√3·f·dt / D                  (f = freq_x10/10，dt = 1/20000)
step_a/b_q28[vec] = round(step_scale × VEC_UA/UB[vec])   (命令期预计算 8 个矢量)
```

其中 `vGain = 6√3·f/D` 与网页一致，磁链积分直接用预计算好的 `step_a/b_q28[8]`。

### 1.4 入口映射：dsc_core_start()

每个运行段开始时（首次启动、反向/几何切换、静音或交接保持结束后），按当前基波相位计算磁链初值与扇区，对应网页 `initDscAtCurrentPhase()` 与 `dscEntry()`：

```
thetaR = reverse ? phase_q32 : (phase_q32 + 180°)     （网页：elecDeg−180°）
ca = cos(thetaR), sb = sin(thetaR)

反向时先对 (ca, sb) 做相序镜像：
    nx = −0.5·α − (√3/2)·β
    nb = −(√3/2)·α + 0.5·β

18 态：u = (1+K)·α + √3(1−K)·β，v = (1+K)·β − √3(1−K)·α，K = 0.83
6 态 ：u = α，v = β
```

按 `u,v` 的象限与 60° 边界把空间分成 main = 0..5 六个主扇区；再以 `ENTRY_CS/SN` 旋转到扇区内坐标 `(x,y)`：

```
x = CS·α + SN·β,  y = CS·β − SN·α
ENTRY_CS = [1, 0.5, −0.5, −1, −0.5, 0.5]
ENTRY_SN = [0, √3/2, √3/2, 0, −√3/2, −√3/2]
```

18 态在扇区内再分三段：

```
y ≥ √3·x                -> part = 2（削角段）
(2−K)·y ≥ √3·K·x        -> part = 1（折段）
否则                     -> part = 0（直段）
boundary = √3/2·x + 0.5·y
part 1 时 boundary = y / K；part 2 时 boundary = boundary / K
state = part == 0 ? main + 1 : 7 + 2·main + part − 1     （1..18）
```

6 态不分段：`state = main + 1`（1..6）。反向模式对状态号重映射：`≤6: 1→1、其余 8−s；>6: 25−s`。反向的 `dsc18_next_sector()` 使用逆序邻接表。

磁链初值按 `boundary` 归一化（`boundary > 1e−4` 时）：

```
psa = ca / boundary,  psb = sb / boundary         (Q4.28，饱和 ±2147483647)
```

其余初值：`is_zero = 0`，`zero_vec = minZeroVector(activeVec(state))`（有源矢量三比特中 1 的个数 ≥2 → 7，否则 0），`dwell = 100 µs`，`ctrl_acc = 0`，`kh = 1.0`，`d0_filt = d0_init`。

### 1.5 每拍推进：dsc_core_tick()

`DTC_TIM3_IRQHandler()` 每拍推进相位后调用一次 `dsc_core_tick()`，顺序如下。

**（1）1 ms 抖动噪声更新**

```
gauss = (r1+r2+r3+r4−2) × 1.45                （4 次 16 位均匀和，RNG 为 xorshift32，种子 0x13579bdf）
jitFast = 0.80·jitFast + 0.20·gauss
jitSlow = 0.993·jitSlow + 0.007·gauss
jitScale = 1 + jitter × (0.14·jitFast + 0.13·jitSlow)
```

**（2）磁链推进与扇区迭代**

```
if full_mod: is_zero = 0
if ~is_zero:
    fa = psb
    fb = −√3/2·psa − 0.5·psb
    fc =  √3/2·psa − 0.5·psb
    sec = nextSector(sec, reverse, fa, fb, fc)，最多迭代 2 次
    vec = activeVec(sec)
    psa = sat(psa + step_a_q28[vec])
    psb = sat(psb + step_b_q28[vec])
else:
    vec = zero_vec
```

**（3）50 µs 滞环控制更新**（`ctrl_acc ≥ 50 µs`）

```
d0_filt += (target − d0_filt) / 501        （target = is_zero ? 1 : 0，对应 0.05/25.05 ms 低通）
thetaR = reverse ? phase : phase + 180°
trq = dir × (cos(thetaR)·psb − sin(thetaR)·psa)      （dir = reverse ? −1 : 1）
H = H_base × kh × jitScale，下限 0.008，上限 4.0
```

`H_base` 由模型决定（`dsc_core_prepare` 命令期计算）：

```
hyst_wide :  H_base = π·max(30, baseFreq)·psi / (4·fPeakZero)
             fPeakZero = max(200, 3·max(60, band − baseSwOrder·30))
hyst_tight:  H_base = π·f·psi·(1 − D) / (3·fZeroTgt)
             fZeroTgt = 3·max(35, band − baseSwOrder·f)
```

其中 `psi = 1/BOUNDARY_PER_FUND`（18 态 66826/65536、6 态 69007/65536），`baseSwOrder = 3`（18 态）或 `1`（6 态）。滞环判决：

```
~is_zero：若 trq ≥ H 且 dwell ≥ 100 µs -> is_zero = 1，zero_vec = minZeroVector(当前有源矢量)，dwell = 0
 is_zero：若 trq ≤ −H 且 dwell ≥ 100 µs -> is_zero = 0，dwell = 0
full_mod 时跳过整个滞环判决（不插入零矢量）
```

**（4）40 ms 开关频率统计与 kh 闭环**

```
changed = vec ^ prev_vec
edges = popcount(changed)                 （三比特逐位异或）
edge_count += edges，edge_time += dt
若 edge_time ≥ 40 ms：
    fsw = edge_count / (6·edge_time)
    边沿率阈值以 6×频率 的 Q16 表示：
      hyst_wide : 上限 max(band×1.2, bandMax)，下限 min(band×0.8, bandMin)
      hyst_tight: 上限 band×1.08，下限 band×0.92
    高于上限 -> kh ×= 1.06（wide）/ 1.07（tight）
    低于下限且 d0_filt > 0.08 -> kh ×= 0.94（wide）/ 0.93（tight）
    kh 限幅到 [0.35, 3.0]，清空统计窗口
```

**（5）定点标度**

| 量 | 格式 | 说明 |
|---|---|---|
| 磁链 `psa/psb` | Q4.28（int32，饱和 ±2147483647） | 单拍步长 Q28 |
| 时间 | Q32 秒 | dt = 214748（1/20000 s，与 50 µs 控制周期一致），100 µs = 429497，1 ms = 4294967，40 ms = 171798692 |
| 正弦/余弦 | Q30 中间量，输出 Q15 | [-π/4, π/4] 9/10 阶泰勒 + 象限恢复，实测 Q15 最大误差 1 LSB |
| 带宽、kh、抖动 | Q28 / Q16 | H 计算全程 64 位中间量 |
| 相位 | Q32 一圈 2^32 | 与 SPWM/开关角共用同一电角度基准 |

核心状态 `DscCoreState` 共 60 字节（磁链 8、抖动 12、计时/统计 32、扇区与矢量 8）；`DTC_State_t` 含核心配置与状态，随 `DTCConfig_t` 精简相应缩小。

### 1.6 相位、相序与引擎交接

`DTC_State_t.phase_q32` 与 SPWM 的 U 相参考相位同义：正向递增；反向时递减（`phase_step_q32` 按 `freq_x10 × 2^32 / 200000` 四舍五入计算）。

网页在 reverse 时 `elecDeg` 递减且 `thetaR = elecDeg`，因此核心在反向模式直接使用传入相位。F103 的 SPWM 反向则是“相位仍递增、通过交换 V/W 表示逆序”，两者相差 180°：

- 正向：`dtc.c` 把 `phase_q32` 直接送入核心，核心输出 U 相基波 ≈ `sin(phase_q32)`，线电压 `uab ≈ √3·sin(phase_q32+30°)`（相对基波相位 −60°），与 SPWM 正向一致。
- 反向：`main.c` 在交接前将捕获相位关于零镜像（`phase = 0 − phase_src`），`dtc.c` 的 `dtc_core_phase()` 再对核心输入补 180°，即 `core_phase = phase_q32 + 180°`。核心输出 U 相基波 = `sin(180°−phase_src) = sin(phase_src)`，V/W 相序与 SPWM 反向（U 相保持 `sin(phase_src)`、交换 V、W 相位）一致，`uab ≈ √3·sin(phase_src−30°)`（相对基波相位 −120°）。

因此正向与反向交接都在同一物理电角度上连续，且三相参考顺序（`vec` 的 a/b/c 对应 U/V/W 上桥）与 SPWM/开关角一致。交接流程：

- `DTC_CaptureForHandover()` 原子捕获 `phase_q32`、当前上桥状态与 `DWT->CYCCNT` 并停止 TIM3；
- `DTC_StartFromHandover()` 按 `TimingClock_PhaseAdvanceQ32()` 把相位投影到接管时刻，`hold_core_cycles` 换算为保持拍数，期间维持源矢量不推进 DSC；
- 保持结束后 DSC 按当前相位 `dsc_core_start()` 重新初始化并逐拍运行；`ADC_MeasurementUseCarrierTrigger(false)` 切换采样触发方式。

### 1.7 静音与软启动

`DTC_TIM3_IRQHandler()` 每拍先判断：

```
muted = frequency_x10 < DTC_MUTE_FREQ_X10
     || modulation_q16 < DTC_MUTE_MOD_Q16
     || s_tick_count < SOFTSTART_MS × 20
```

静音期间输出零矢量 000（下桥全导通，可采样），核心状态被重置，解除静音后按当前相位重新初始化。

---

## 二、从计数器到 PWM 输出

DTC 用强制比较模式输出，不依赖载波：`TIM1->CCMR1/CCMR2` 的 `OCxM` 位设为强制有效/无效，`TIM1->EGR = COMG` 更新。每拍由 TIM3 中断调用 `dsc_core_tick()` 得到逻辑矢量，`set_output_state()` 把 3 位状态写入三路强制电平，经 `BDTR.DTG` 插入死区、输出控制生成互补的 OCx/OCxN，再经栅极驱动到三相桥。TIM3 时基由 `TimingClock_TIM3Hz()` 解析，`ARR = round(f_TIM3/20000) − 1`。

![图 6 DTC 的定时器、输出与电流采样硬件结构](https://raw.githubusercontent.com/1xrsssfds/c8t6-vvvf/main/theory/images/dtc_06_hardware.png)

三条输出路径共用同一套互补输出与 `BDTR.DTG` 死区配置，门极驱动层面一致；差异只在电平翻转时刻的来源：SPWM 为 TIM1 比较匹配，开关角为 TIM2 事件，DTC 为 TIM3 中断中 DSC 核心的滞环判决。DTC 的 TIM1 计数器不参与翻转时刻的决定，只承担强制电平的硬件输出。

---

## 三、ADC 电流采样

DTC 没有固定占空比，TIM1_CC4 触发点会落在基波任意相位，可能落在 111 状态（无下桥导通），导致采样无效。因此 DTC 运行时切换到软件触发：

```
DTC_StartAtPhase() / dtc_prepare_start() -> ADC_MeasurementUseCarrierTrigger(false)
```

采样每 8 个控制拍请求一次，频率为 2.5 kHz，条件是至少两个下桥导通：

```c
low_mask = ~state & 0x07;   /* 000 -> 三相, 单上桥 -> 两相, 双上桥 -> 一相 */
if (popcount(low_mask) < 2) return;
if (ADC_MeasurementRequestInjected()) s_sample_div = 0;
```

两相电流足够，第三相由 `Iu + Iv + Iw = 0` 推出。换向消隐窗口内的样本被丢弃，`set_output_state()` 与 `dtc_prepare_start()` 在每次翻转后调用 `ADC_MeasurementNotifySwitchEdge()` 通知采样模块。

---

## 要点归纳

- DTC 的全部波形生成由 `Core/Src/dtc.c` 内联的 DSC 核心完成：18/6 态磁链状态机 + 滞环零矢量调制，纯整数定点（Q4.28 磁链、Q32 时间、Q30 三角函数），逐拍对应《DSC还原.html》的算法；`DSC_HOST_CORE_ONLY` 宏可裁掉 HAL 依赖供主机对拍。
- 参数模型：每个策略频段仅以 5 列 `DTCFG` 映射 `DTCConfig_t`（model/edges/band_hz/base_freq_x10/jitter_x1000），与 HTML 暴露参数一致；HTML 之外的 1/f 钳位、拐点 K、环宽上下限、DTC 调制比块与 `DTCADV` 全局参数均已删除。
- 调制比按 V/f 复现网页 `computeVfMod`（boost 0.035、满调制基频取频段 DTCFG 的 `base_freq` 默认 68 Hz、18/6 态分别取几何上限 `MMAX18/MMAX6`）；`D` 与 `full_mod` 控制零矢量插入。
- 每 50 µs（20 kHz 每拍）根据转矩偏差与自适应带宽 `H = H_base·kh·jitScale` 在零矢量/有源矢量间切换；40 ms 窗口统计三相边沿率，闭环修调 `kh` 使开关频率收敛到 band（wide 用配方内置 400～800 Hz 守旧带，tight ±8%）。
- 输出用 TIM1 强制比较模式，TIM3 20 kHz 中断驱动，经 DTG 与输出控制生成互补门极；反向时 `phase_q32` 递减并在核心输入补 180°，保证与 SPWM 反向同相及三相参考顺序一致。
- 电流采样用软件触发，2.5 kHz，要求至少两个下桥导通，第三相由三相电流和为零推出；静音/软启动期间保持 000 零矢量。
