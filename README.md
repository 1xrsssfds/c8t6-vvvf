# C8T6 VVVF 三相异步电机变频器

基于 STM32F103C8T6 的三相 VVVF 变频器工程，由固件、8 KB 串口 bootloader、Windows PC 上位机与 Android 客户端四部分组成。固件实现异步/同步 SPWM、三次谐波注入（三角波THI_TRIANGLE或正弦波THI_SINE）、不连续 PWM（DPWM）、选择性谐波消除（SHEPWM）、电流谐波最小化（CHMPWM）、折角调制（EPWM）、中间60度调制（CPWM）、级联（CASCADE）、直接转矩控制（DTC）与方波；bootloader 常驻 Flash 首部，提供双向喂狗启动保护与串口固件升级；内嵌的默认开关角表与默认调制策略由固件上电自行放入各自 Flash 分区。上位机与客户端通过串口完成控制、参数编辑、实时监视、波形采集与固件升级。

## 功能

- 基波频率 0–20000 Hz，分辨率 0.1 Hz；载波频率上限 100 kHz，支持固定载波与自动载波；随机载波幅度上限 19999.9 Hz、随机间隔 0.05–65535 ms。DTC 模式基波频率与其他模式共用 20000 Hz 全局上限，目标开关频率 0.1–5000.0 Hz。
- 16 级牵引/制动手柄（紧急制动、B8–B1、滑行、惰行、P1–P5），每级频率变化率与等效车辆加速度独立配置并双向换算；频率策略表最多 16 段，CASCADE 级联最多 8 级；滑行挡调制比按独立下降/恢复斜坡变化；GAIN 为全局调制比倍率，滑条或数值输入即时生效。
- 八种工作模式：异步调制（ASYNC）、同步调制（SYNC）、方波（SQUARE）、SHEPWM、CHMPWM、折角调制（EP）、中间60°调制（CP）、级联（CASCADE）、磁链滞环（DTC）。异步与同步共用同一波形表，区别仅在相位步进；同步调制按每周期脉冲数整步推进。六步方波的频率口径为：异步斩波以斩波频率为准，同步斩波以脉冲数乘基波频率为准。
- 九种参考波形：SPWM、DPWM0、DPWM1、DPWM2、DPWM_MIN、DPWM_MAX、DPWM3、THI_SINE、THI_TRIANGLE。DPWM 族由零序分量门控实现 0°/90°/180°/270° 钳位，THI_SINE 采用 `sin(θ)+sin(3θ)/6` 三次谐波注入。
- 开关角调制由应用侧计算型 CP/EP 策略与 Flash 动态开关角表共同构成。固件内置 11 个计算型策略（ID 0–10，CP15/13/11/9/7/5/3、EP9/7/5/3），动态表 ID 自 11 起按目录顺序分配；内嵌四张默认开关角表（`L2Chm9Alt1`、`L2Chm7Alt1`、`L2Chm5Alt1`、`L2Chm3Alt1`，共 8132 B）由固件上电自行放入开关角表区，目录持久化于系统页。目录通过 `STRATEGY,CATALOG`、`STRATEGY,DYNAMIC` 与 `STRATEGY,START,<CATALOG|DYNAMIC>,<start>,<want>` 分页查询。
- 计算型策略与默认策略可固化为 Flash 策略镜像（单槽 1024 B，镜像含 16 字节头），`MOD,FLASH,INFO/GET/SAVE/ERASE` 完成查询、回读、固化与擦除；输出运行中拒绝写入，需先停机。
- DTC 采用 DSC 滞环算法（18 态削角六边形 / 6 态六边形磁链状态机 + 滞环零矢量调制），控制拍 20 kHz，纯整数定点核心内联在 `Core/Src/dtc.c`（不保留旧 DTC 兼容层）。每个策略频段的 DTC 参数以固定 4 列 `DTCFG` 下发并固化：滞环模型 `model`（宽/紧）、磁链状态数 `edges`（18/6）、目标开关频率 `band`（0.1–5000.0 Hz）、滞环抖动强度 `jitter`（0～1.6）；默认 TN28（宽滞环、18 态、500.0 Hz、1.0）。DTC 段的指令调制比一律取本段调制比曲线，40 ms 闭环窗口为目标 ±20%（宽滞环）/±8%（紧滞环），宽滞环 H 公式的 68.0 Hz 基准频率及静音门限、软启动为固件内部常量，不向上位机暴露。
- 参数分组事务协议：`PARAM,BEGIN` → `PARAM,SEG` / `PARAM,CASCADE` → `PARAM,GROUP,COMMIT` → `PARAM,COMMIT`，支持 `ABORT` 回退；参数打包记录为 68 B，不含填充字节。事务期间 PWM 暂停并保留当前基波频率，提交或中止后以该频率恢复输出。
- 三相电流、母线电压与 NTC 温度遥测；二进制波形流支持 PWM、开关角事件、三相电流波形与复位帧（DTC 波形复用开关角事件帧与 Q32 相位标记）；VOFA+ FireWater 格式遥测行按周期输出，周期可设 1–1000 ms（默认 10 ms）。
- TIM1 互补输出，死区由 `BDTR.DTG` 硬件插入；BKIN 低有效硬件保护，IPM 故障锁存与消抖，母线放电可程控（`BUS,DISCHARGE`）；TIM4 正交编码器测速与 PPR 配置（`ENC`）。
- 下桥采样电阻三相电流采样由 TIM1_CH4（CCR4）触发 ADC1 注入组连续转换，采样起点按本周期三相占空比在有效导通窗口内选取；支持采样模式选择、死区补偿、EMA 滤波、自动校准与在线诊断（`CSENSE`）。
- 元件参数（`CFG`）：ADC 参考与满量程、母线分压电阻、采样电阻与增益、采样模式、NTC 热敏参数与拓扑、35 个引脚的电气模式/上下拉/电平/外设功能/应用角色与标签，共 964 B，保存于 Flash 系统页的 cfg 页；`CFG,GET/BEGIN/DATA/FINISH/ABORT` 完成事务写入与校验，运行中拒绝擦写。
- 8 KB bootloader 固定位于 `0x08000000`，以 `.bootloader` 段内嵌于 App 镜像，一次 SWD 下载即同时写入 bootloader 与 App；双向喂狗启动保护保证任何固件（包括关中断、关外设、死循环、跑飞的固件）都能回到 bootloader，驻留期间响应 `HELLO`、`BOOT,UPDATE` 与 0x51 升级命令。
- 串口固件升级采用 VESC 短帧，`payload[0] = 0x51`（应答 `0x81`）：`0x01 START`、`0x02 DATA`、`0x03 FINISH`、`0x04 JUMP`、`0x05 STATUS`、`0x06 ABORT`、`0x07 PROGRESS`；开关角表访问使用 `0x08 SWA_INFO`、`0x09 SWA_READ`、`0x0A SWA_START`、`0x0B SWA_DATA`、`0x0C SWA_FINISH`、`0x0D SWA_CAT_SET`、`0x0E SWA_CAT_GET`、`0x0F SWA_ERASE_ALL`。升级按 1 KB 页逐页擦写、数据块 240 B、写后回读校验、单页失败重试 3 次，`PROGRESS` 断点支持掉电续传，App 区上限 114 KiB。
- VESC 6.06 兼容帧结构、命令 ID 与遥测字段缩放；Terminal 支持 `rpm`、`duty`、`brake` 别名。
- PC 上位机与 Android 客户端共用同一套串口协议，波特率 9600–921600（白名单 9600/19200/38400/57600/115200/230400/460800/921600），上电默认 115200；切换波特率后进入 3 s 试运行窗口，窗口内收到有效命令即确认新速率，否则回到切换前速率。两端均支持自动重连与握手确认，无论上位机与固件谁先启动，双方就绪后自动握手成功。

## 引脚

| 引脚 | 信号 | 用途 |
| --- | --- | --- |
| PA8 | TIM1_CH1 | U 相高侧 PWM |
| PA9 | TIM1_CH2 | V 相高侧 PWM |
| PA10 | TIM1_CH3 | W 相高侧 PWM |
| PA11 | TIM1_CH4 | ADC 注入组转换触发；触发点由调制引擎写入 CCR4 |
| PB13 | TIM1_CH1N | U 相低侧 PWM（互补） |
| PB14 | TIM1_CH2N | V 相低侧 PWM（互补） |
| PB15 | TIM1_CH3N | W 相低侧 PWM（互补） |
| PA0 | ADC1_IN0 | U 相电流 Iu |
| PA1 | ADC1_IN1 | V 相电流 Iv |
| PA4 | ADC1_IN4 | W 相电流 Iw |
| PA5 | ADC1_IN5 | 母线电压 Vbus |
| PA6 | ADC1_IN6 | NTC 温度 |
| PA2 | USART2_TX | 串口发送 |
| PA3 | USART2_RX | 串口接收 |
| PB6 | TIM4_CH1 | 正交编码器 A 相 |
| PB7 | TIM4_CH2 | 正交编码器 B 相 |
| PB9 | EXTI9 | 编码器索引脉冲 |
| PB12 | TIM1_BKIN | 硬件刹车输入，低有效 |
| PB5 | GPIO 输出 | 母线放电使能 |
| PB10 | KEY_UP | 手柄升档按键，低有效 |
| PB8 | KEY_DOWN | 手柄降档按键，低有效 |

上表为固件默认引脚分配，可在元件参数（`CFG`）中按实际硬件调整采样通道映射与引脚属性。PWM 为 3.3 V 逻辑电平，必须经隔离驱动电路连接功率桥。三相电流在 TIM1_CH4 触发的注入组内连续转换，采样起点依据本周期三相占空比选取，保证转换在有效导通窗口内完成。

## 调制原理文档

`theory/` 按调制方式分册说明波形产生、从计数器到 PWM 输出的硬件路径，以及 ADC 电流采样，每册配图独立编号，详见 [文档索引](theory/README.md)：

| 文档 | 内容 |
| --- | --- |
| [载波模式调制波形生成原理](theory/01_载波模式调制波形生成原理.md) | 规则采样、正弦半表、九种参考波的零序注入、随机载波与 HFI；TIM1 中心对齐计数与比较匹配输出，采样由 CCR4 触发 |
| [开关角模式调制波形生成原理](theory/02_开关角模式调制波形生成原理.md) | SHEPWM/CHMPWM 求解、定点拟合、CP/EP 计算型策略、TIM2 事件调度与无扰动交接；门极由开关角边沿表翻转，采样走软件择机 |
| [DTC 直接转矩控制](theory/03_DTC直接转矩控制.md) | DSC 算法（18/6 态磁链状态机、滞环零矢量、带宽闭环）、`DTCConfig_t` 4 列 DTCFG、相位与交接；TIM3 20 kHz 判决写强制电平，采样由软件触发 |

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `Core/` | 固件源码与头文件：状态机、调制、DTC、参数表、元件参数、保护、通信与上电供给 |
| `Core/Src/poly_model.c`、`Core/Inc/poly_model.h` | 由拟合器生成的调制比映射常量与开关角模型格式定义，固件直接编译 |
| `Bootloader/` | 8 KB 串口固件升级器：源码、链接脚本、构建脚本与 `flash_all.py`，产物在 `Bootloader/bin/` |
| `PC/` | Windows 上位机（Python + tkinter） |
| `PC/upper_computer.py` | 上位机主程序 |
| `PC/strategy_editor.py` | 策略表编辑与 APK 配置导入导出 |
| `PC/protocol_utils.py` | 协议常量、CRC、遥测换算与波形帧解析 |
| `PC/poly_model_generator.py` | 开关角 CSV 拟合、`poly_model.c/.h` 生成与表镜像构造 |
| `PC/embedded_swa_tables_gen.py` | 生成固件内嵌默认开关角表数据 `Core/Src/embedded_swa_tables.c` |
| `PC/flash_manager.py`、`PC/firmware_update.py` | 0x51 固件升级链路、开关角表写入与「固件与开关角表」面板 |
| `PC/device_config.py` | 元件参数布局、默认值、校验与 `CFG` 事务读写 |
| `AndroidApp/` | Android 客户端（Kotlin + Gradle），含可安装的 `app-debug.apk` |
| `switchangle/` | 191 个 `L2*` 系列开关角 CSV（上位机拟合数据源） |
| `poly_switchangle/` | `poly_switchangle.py` 拟合入口与 `CHM*`/`SHE*`/`W*` CSV，`from_swangle/` 含 `branches/`、`misc/` 子目录 |
| `theory/` | 三种调制方式的原理文档与配图 |
| `Drivers/` | STM32F1 HAL、CMSIS 与器件头文件 |
| `cmake/` | arm-none-eabi 工具链配置 |
| `build/Debug/` | CMake 构建输出（`c8t6_vvvf.elf/.hex/.bin` 与生成的 `c8t6_app.ld`） |
| `.vscode/tasks.json` | 构建与烧录任务 |
| `.vscode/jlink_program.jlink`、`.vscode/jlink_erase.jlink` | J-Link Commander 烧录与擦除脚本 |
| `CMakeLists.txt`、`CMakePresets.json` | CMake 目标与预设 |
| `STM32F103XX_FLASH.ld`、`STM32F103XX_BOOT.ld`、`startup_stm32f103xb.s` | App/bootloader 链接脚本与启动文件 |
| `c8t6_vvvf.ioc` | STM32CubeMX 工程文件 |
| `LICENSE` | GPL-3.0 许可证 |

### Core/Inc（固件头文件）

| 文件 | 作用 |
| --- | --- |
| `main.h` | 主程序公共宏定义与外设句柄声明 |
| `stm32f1xx_hal_conf.h` | HAL 模块使能与时钟配置 |
| `stm32f1xx_it.h` | 中断服务函数声明 |
| `timing_clock.h` | 内核与 TIM1 时钟推导、DWT 周期时间戳 |
| `electrical_phase.h` | Q32 电气角度常用偏移量（90°/120°/180°/240°） |
| `spwm.h` | 载波模式波形发生器接口（SPWM、异步/同步、方波） |
| `app_switchangle.h` | 开关角引擎接口与边沿表结构 |
| `poly_model.h` | 调制比 Q16 映射、定点系数类型与开关角表镜像格式定义 |
| `dtc.h` | DTC 引擎接口、`DTCConfig_t` 参数结构与 DSC 核心结构/常量 |
| `modifiy.h` | 调制策略与频段参数配置的类型、常量与默认行 |
| `modifiy_flash.h` | 策略镜像 Flash 存储接口（INFO/GET/SAVE/ERASE） |
| `boot_meta.h` | bootloader 与 App 共用的 meta 页格式、系统页偏移与分区计算 |
| `swa_catalog.h` | 开关角目录页格式与扫描接口 |
| `swa_provision.h` | 上电供给接口：内嵌表与 meta 记录的运行时放置 |
| `embedded_swa_tables.h` | 内嵌默认开关角表数据声明 |
| `flash_program.h` | Flash 按页擦除、半字编程与校验的底层接口 |
| `device_config.h` | 元件参数结构（964 B）、引脚模式/功能/角色枚举与默认值 |
| `adc_measurement.h` | 母线分压与相电流采样的传感器缩放配置 |
| `protection.h` | 功率级故障保护与母线放电接口 |
| `encoder.h` | TIM4 正交编码器位置与转速接口 |
| `uart_wave_stream.h` | 高速二进制电流/PWM 波形流接口 |
| `usart2_io.h` | USART2 引脚映射、波特率与收发接口 |
| `wave_capture.h` | PWM 波形捕获缓冲的容量与环形区定义 |

### Core/Src（固件源码）

| 文件 | 作用 |
| --- | --- |
| `main.c` | 主程序：外设初始化、状态机主循环、命令分发与 `USER CODE` 区内的用户函数 |
| `system_stm32f1xx.c` | 系统时钟初始化与向量表配置 |
| `stm32f1xx_hal_msp.c` | HAL 底层外设初始化（时钟、GPIO、DMA、中断优先级） |
| `stm32f1xx_it.c` | 各中断服务入口，转发到定时器与通信模块 |
| `syscalls.c`、`sysmem.c` | newlib 系统调用桩与堆实现 |
| `fixed_math.c` | Cortex-M3 紧凑 64 位除法运行时（`__aeabi_udivmod`/`__aeabi_ldivmod`），以 32 位运算实现 |
| `spwm.c` | 载波模式：正弦半表、九种零序注入、规则采样、随机载波、HFI、CCR 写入 |
| `app_switchangle.c` | 开关角模式：SHE/CHM 查表与 CP/EP 计算、边沿表调度、无扰动交接 |
| `poly_model.c` | 计算型策略的调制比映射常量 `poly_model_m_min_q`/`poly_model_m_max_q` |
| `dtc.c` | DTC：DSC 核心（18/6 态磁链状态机、扇区迭代、滞环零矢量与 40 ms 开关频率闭环，纯整数定点）、命令解析、TIM3 中断与 TIM1 强制电平、相位交接与采样 |
| `modifiy.c` | 调制策略与频段参数表的存储、默认行展开、运行时读写 |
| `modifiy_flash.c` | 策略镜像的 Flash 单槽读写、CRC 校验与容量检查 |
| `boot_meta.c` | meta 页读取/写入/核正与 Flash 分区边界推导 |
| `swa_catalog.c` | 开关角目录页解析、条目查询与动态表统计 |
| `swa_provision.c` | 上电供给：核正 meta、放置内嵌表、迁移冲突用户表、重建目录页 |
| `embedded_swa_tables.c` | 四张内嵌默认开关角表的紧凑镜像数据（8132 B） |
| `flash_program.c` | Flash 解锁、页擦除、半字写入与回读校验 |
| `device_config.c` | 元件参数页加载、校验、默认值、引脚与采样通道应用 |
| `adc_measurement.c` | 下桥采样电阻电流采样，由 CCR4 触发，含窗口计算、EMA、校准与诊断 |
| `protection.c` | IPM 故障锁存、TIM1_BKIN 硬件保护与母线放电控制 |
| `encoder.c` | 正交编码器位置累计与测速窗口内的转速估计 |
| `uart_wave_stream.c` | 电流遥测与 PWM 波形帧的二进制高速发送 |
| `usart2_io.c` | USART2 收发、运行时波特率切换与上位机命令通道 |
| `wave_capture.c` | PWM 波形捕获的环形缓冲与帧读取 |

### PC 上位机文件

| 文件 | 作用 |
| --- | --- |
| `upper_computer.py` | 上位机主程序：连接管理、主界面、运行控制与参数读写 |
| `strategy_editor.py` | 策略表编辑、频段与级联面板、APK 配置导入导出 |
| `protocol_utils.py` | 协议常量、CRC、遥测换算、波形帧解析与目录缓存 |
| `device_config.py` | 元件参数布局（964 B）、默认值、校验与 `CFG` 事务读写 |
| `flash_manager.py` | 0x51 升级链路、开关角表写入/擦除与「固件与开关角表」面板 |
| `firmware_update.py` | 串口固件升级命令行入口（实现位于 `flash_manager.py`） |
| `poly_model_generator.py` | 开关角 CSV 拟合、`poly_model.c/.h` 生成与表镜像构造 |
| `embedded_swa_tables_gen.py` | 由指定 CSV 生成 `Core/Src/embedded_swa_tables.c` |
| `current_waveform_window.py` | 三相电流与母线电压示波窗口 |
| `dtc_geometry.py` | DSC 磁链边界轨迹生成（`dsc_entry` 入口分区同构：18 态十八边形 / 6 态正六边形） |
| `interaction_widgets.py` | 操作手柄与实时 U-V 波形窗口 |
| `speed_model.py` | 电机—齿轮箱—车轮速度模型 |
| `square_wave_model.py` | 上位机侧六步方波换相与斩波模型 |
| `railway_speedometer.py` | 列车驾驶室风格速度表控件 |
| `bridge_serial.py` | 经 Android 反向桥接使用 pyserial 接口的适配器 |
| `host_bridge.py` | 向局域网内 Android 客户端开放共享串口链路的 TCP 桥接 |
| `embedded_settings.py` | 操作员设置与速度模型参数的嵌入式持久化 |
| `requirements.txt` | Python 依赖（`pyserial>=3.5`） |
| `run_upper_computer.bat` | Windows 启动脚本 |

### Android 客户端文件

| 文件 | 职责 |
| --- | --- |
| `MainActivity.kt` | 主界面、蓝牙/USB/桥接连接管理、命令收发与交互调度 |
| `C8Protocol.kt` | 帧格式、CRC、遥测换算与电压比显示 |
| `StrategyModels.kt` | 策略表模型、参数编解码与 DTC 4 列 DTCFG 参数 |
| `PolyModelCatalog.kt` | 解析 assets 中只读的 `poly_model.c/.h` 并合并 `STRATEGY,CATALOG` 目录 |
| `SignalViews.kt` | PWM/事件/电流/DTC 波形绘制 |
| `CabViews.kt` | 手柄与仪表控件 |
| `FluxGeometry.kt` | DSC 磁链边界计算与策略页边界预览控件（`dsc_entry` 同构） |
| `StrategyCurveView.kt` | 策略曲线绘制 |
| `ReverseBridgeServer.kt` | 网络反向桥接服务（手机监听 TCP，供 PC 经手机链路通信） |

## 构建固件

需要 Ninja、CMake 与 `arm-none-eabi-gcc`，编译器加入 `PATH` 后执行：

```bash
cmake --preset Debug -S . -B build/Debug
cmake --build --preset Debug
```

显式工具链写法：

```bash
cmake -S . -B build/Debug -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

输出文件为 `build/Debug/c8t6_vvvf.elf`、`build/Debug/c8t6_vvvf.hex` 与 `build/Debug/c8t6_vvvf.bin`。CMake 构建时自动调用 `Bootloader/build_bootloader.py` 生成 bootloader 镜像，并以 `.bootloader` 段（VMA `0x08000000`）嵌入 App ELF/HEX/BIN，构建产物即包含 bootloader 与 App 的完整固件。App 区占用 FLASH 88988 B（98 KiB 链接区的 88.7%，含 8132 B 内嵌默认开关角表），bootloader 占用 8056 B（8 KiB 的 98.3%），整片占用共 97044 B；RAM 链接占用 19976 B（20 KiB 的 97.5%，含链接脚本预留的 128 B 堆符号与 1536 B 栈），实测最坏前台栈 1276 B、最深中断（TIM2）240 B，`_ebss` 至栈顶实际可用约 2.0 KB。增加开关角表或功能前应核对链接结果。

CubeMX 生成的部分（`Core/Src/main.c` 的 USER CODE 区以外、`stm32f1xx_it.c`、`system_stm32f1xx.c`、`syscalls.c`、`STM32F103XX_FLASH.ld` 等）保持生成状态，含注释；bootloader 分区所需的链接补丁由 CMake 在配置阶段生成到 `build/Debug/c8t6_app.ld`，源链接脚本只读使用。项目自有实现一律放在独立项目文件中。

bootloader 单独构建：`python Bootloader/build_bootloader.py`（`bash Bootloader/build_bootloader.sh` 为同名入口），上限 8 KB；脚本输出 `Bootloader/bin/c8t6_bootloader.bin/.hex` 与供 App 链接的嵌入对象，不生成独立 ELF，工作区唯一可烧录 ELF 为内嵌 bootloader 的 App 镜像。

## Flash 布局与上电供给

STM32F103C8T6 的 Flash（128 KB，页 1 KB）自低向高划分：

| 区域 | 地址范围 | 说明 |
| --- | --- | --- |
| bootloader | `0x08000000` – `0x08002000` | 串口固件升级器，固定 8 KB，内嵌于 App 镜像 |
| 固件（App） | `0x08002000` 起，链接区 98 KiB | 固件头地址固定，实测尺寸由 meta 页记录 |
| 调制策略区 | 固件页对齐末端起，预留 1024 B（1 页） | 单槽；策略镜像 896 B 按 4 字节对齐存放，擦除直达表区 |
| 开关角表区 | 策略页末端起至数据区末端 | 动态表自表区底向上按 4 字节对齐紧凑排布，不填充页尾；按页事务擦写保证同页多表完整 |
| 系统页 | `0x0801F000` – `0x08020000` | 4 页：cfg `0x0801F000`（元件参数）、cat `0x0801F400`（开关角目录）、meta `0x0801F800`（固件记录）、session `0x0801FC00` |

分区边界由 `Core/Src/boot_meta.c` 依据 meta 页记录与目录实时推导，bootloader 与固件共用同一套计算；策略预留容量为一页，开关角表区下界随策略区上移或保持在固件末端 + 1 页。固件写入不得覆盖已登记的开关角表；开关角表经串口 0x51 命令组由上位机写入，目录持久化于 cat 页，占用情况可通过 `FLASH,LAYOUT` 与 `FLASH,TABLE,<idx>` 查询。

固件内嵌四张默认开关角表（`L2Chm9Alt1`、`L2Chm7Alt1`、`L2Chm5Alt1`、`L2Chm3Alt1`，共 8132 B，紧凑镜像由 `PC/embedded_swa_tables_gen.py` 生成到 `Core/Src/embedded_swa_tables.c`），随镜像烧录。App 上电先执行 `SwaProvision_Run()`：核正 meta 固件记录，按紧凑排布算法在表区内自行规划地址放置内嵌表（4 字节对齐、无页尾填充、按页事务擦写、写后 CRC 回读校验），与用户表冲突时先逐字迁移至紧凑区以上，再重建目录页；目录缺失或表项失效时按规划地址为内嵌表建立条目。随后 `ModifiyFlash_Init()` 加载策略镜像，无有效镜像时 `ModifiyFlash_Save()` 将默认调制策略固化到策略预留区。整个过程无需页对齐，不依赖上位机预写，通过 SWD 烧录固件后即可直接运行。

## 生成开关角拟合表

开关角数据源分布如下：

| 目录 | 内容 |
| --- | --- |
| `switchangle/` | 191 个 `L2Chm*`、`L2She*` 系列 CSV |
| `poly_switchangle/` | 顶层含 `L2Chm*`、`L2She*`、`CHM*`、`SHE*`、`W*` 系列 CSV；`from_swangle/branches/` 为 `CHM7_B*/CHM9_B*` 分支 CSV，`from_swangle/misc/` 为 `CHM3`、`CP5` |

`PC/poly_model_generator.py` 将开关角 CSV 拟合为定点模型（`poly_switchangle/poly_switchangle.py` 为同一实现的命令行入口）。拟合器对每段数据独立试算 0–5 阶多项式与原始点直存（LUT）两类策略：先按 C 端定点位级语义计算最大角度误差，过滤误差大于 0.05° 的方案，再在达标方案中选存储体积最小者。角度为 Q14 定点（`1 << q_shift` 对应 90°），调制比为 Q16 无符号定点，系数位宽固定为 32 位整数（`POLY_COEFF_BITS=32`）。

`PC/poly_model_generator.py` 承担两个职责：

- 生成 `Core/Src/poly_model.c` 与 `Core/Inc/poly_model.h`：`.c` 含调制比映射常量 `poly_model_m_min_q`/`poly_model_m_max_q`，`.h` 定义开关角表镜像格式、定点系数类型与目录/表头常量。两文件为生成物，不手工编辑；全局调制比范围锁定为 `(0.0, 1.273)`，与固件计算型策略的 `m_q_cap`（≈1.274）配套，`.c` 与 `.h` 必须成对使用；
- 为上位机提供拟合与表镜像构造接口（`list_csv_banks`、`build_table_blob`），按开关角表格式把 CSV 数据打包为可烧录镜像。

生成命令（输出固定写入工程 `Core/` 目录）：

```bash
python PC/poly_model_generator.py
```

依赖 NumPy：

```bash
python -m pip install numpy
```

内嵌默认表的紧凑镜像由生成器另行输出：

```bash
python PC/embedded_swa_tables_gen.py
```

缺省表名列表与固件默认段一致（`L2Chm9Alt1`、`L2Chm7Alt1`、`L2Chm5Alt1`、`L2Chm3Alt1`），也可传入逗号分隔的表名。`switchangle/` 与 `poly_switchangle/` 中的全部 CSV 数量超过片上 Flash 容量，默认表之外的自定义表由上位机拟合后经 0x51 命令组写入 Flash 表区；动态表与用户表的写入、擦除、同步在 PC 上位机「固件与开关角表」页完成，命令行可使用 `python PC/flash_manager.py --sync-tables ...` 或 `--tables ...`。

计算型 CP/EP 策略共 11 个（ID 0–10），动态表 ID 自 11 起。写入开关角表后查询目录：

```text
> STRATEGY,CATALOG
STRATEGY,CATALOG,<总数>,<名称>,<a_num>,<seg_num>,<addr>,...
> STRATEGY,DYNAMIC
STRATEGY,DYNAMIC,<动态表数>,<名称>,...
> STRATEGY,START,CATALOG,<start>,<want>
STRATEGY,CATALOG,<总数>,<start>,<sent>,<名称>,<a_num>,<seg_num>,<addr>,...
```

计算型策略维度与地址为 0，动态表上报实际维度与数据块地址。策略表中 `switchangle_bank` 字段按 bank ID 设置，再经 `PARAM` 事务写入设备。

校验流程：

```bash
cmake --build --preset Debug
JLink.exe -CommanderScript .vscode/jlink_program.jlink
```

## 烧录

先确认构建产物 `build/Debug/c8t6_vvvf.hex` 存在。构建产物已内嵌 bootloader，烧录该单一镜像即覆盖 `0x08000000`（bootloader）与 App 区。在工程根目录执行下列任一方式。

### STM32CubeIDE for VS Code 插件（ST-Link）

在 VS Code 的“运行和调试”下拉中选择插件自带的 `STM32Cube: Launch ST-Link GDB Server` 配置（`type: stlinkgdbtarget`）。该配置启动时执行插件构建并加载工作区唯一的 ELF（`build/Debug/c8t6_vvvf.elf`，内嵌 bootloader），一次下载即同时写入 `0x08000000` 的 bootloader 与 App 区。插件原生 `runEntry: "main"` 会在 App `main` 入口设置临时断点，下载完成后 MCU 停在该入口，此时串口尚未初始化；点击继续（F5）或结束调试会话使其运行后，固件随即完成内嵌开关角表供给、调制策略固化与串口启动。

### J-Link Commander

```bash
JLink.exe -CommanderScript .vscode/jlink_program.jlink
```

脚本内容对应 SWD、4 MHz、`STM32F103C8`、加载 hex、复位并运行。VS Code 中对应任务 `C8T6: Flash (J-Link · SEGGER)`；擦除芯片使用 `C8T6: Erase Chip (J-Link)`。

### OpenOCD

命令行或 VS Code 任务 `C8T6: Flash (J-Link · OpenOCD)`：

```bash
openocd -f interface/jlink.cfg -c "transport select swd" -f target/stm32f1x.cfg \
  -c "adapter speed 4000" -c "program build/Debug/c8t6_vvvf.hex verify reset exit"
```

任务配置使用 `c8t6_vvvf.elf`，命令行示例使用 hex，两者均由同一次构建生成。

### ST-Link CLI

```bash
st-flash --format ihex write build/Debug/c8t6_vvvf.hex
```

### 整包与串口升级

`Bootloader/flash_all.py` 按地址烧录包含 bootloader 的 App 镜像并拒绝未内嵌 bootloader 的产物，支持 ST-Link（`STM32_Programmer_CLI`，回退 gdbserver）、J-Link 与 OpenOCD，可通过 `--tool` 指定工具；VS Code 任务 `C8T6: 烧录 bootloader 与固件` 调用该脚本。设备运行 App 或驻留 bootloader 时，也可经串口 0x51 协议在线升级固件、写入开关角表（上位机「固件与开关角表」页或 `python PC/flash_manager.py`），升级命令支持断点续传。

烧录后串口默认 115200。发送 `PING` 或 `HELLO` 可确认链路（应答 `HELLO,VESC_VVVF,READY`）；发送 `STRATEGY,CATALOG` 可核对策略数量与维度，发送 `FLASH,LAYOUT` 可查看固件、策略与开关角表区的占用。

## 启动保护流程

- bootloader 每次接管时配置并刷新独立看门狗（LSI 分频，超时约 8 s，启动后软件不可关闭），跳转 App 前再次喂狗并将健康标记 `BKP->DR3` 置为 `0xA5A5`（待确认）；
- App 初始化完成后回写 `BKP->DR3 = 0x5A5A`（健康）并清零 `BKP->DR4` 失败计数，主循环持续喂狗，构成回喂确认；随后将默认开关角表与调制策略放入各自分区；
- App 因关中断、关外设、死循环或跑飞无法喂狗时，IWDG 超时复位；软件复位（SYSRESETREQ）与看门狗复位一律视为异常复位进入失败累计，只有上电/引脚硬件复位以及非看门狗复位且调试器在线的烧录调试场景不累计；
- 复位后若 App 曾报告健康，最多连续重试 3 次（约 3 个看门狗周期，8 s/次）后驻留 bootloader；若 App 从未报告健康（例如烧录了不响应握手的固件、死循环固件或软件复位循环固件），只尝试一次即驻留；驻留后循环喂狗并响应串口 `HELLO`（回 `HELLO,VESC_VVVF,BOOTLOADER`）、`BOOT,UPDATE`（回 `BOOT,BOOTLOADER`）与 0x51 升级命令；
- 串口 `BOOT,UPDATE` 可在 App 运行或主循环死循环但中断仍开时由中断直接写 `BKP->DR1 = 0x55AA`、`BKP->DR5 = 0x0001`、`BKP->DR2` 波特率并触发系统复位进入 bootloader；升级请求与串口请求标志由 bootloader 读取后清除，正常冷上电直接进入 App；
- 失败计数达到 `BOOT_FAIL_LIMIT` 或 App 向量表不可信时，bootloader 直接驻留而不跳转。

## PC 上位机

依赖见 `PC/requirements.txt`（`pyserial>=3.5`）。使用虚拟环境：

```bash
python -m venv .venv
.venv/Scripts/activate
pip install -r PC/requirements.txt
python PC/upper_computer.py
```

`PC/run_upper_computer.bat` 使用本机 conda 环境 `%USERPROFILE%\.conda\envs\vvvf\python.exe`；未安装该环境时使用上面的 venv 命令。

### 连接与握手

- 支持串口、蓝牙 SPP 虚拟串口（JDY-31、HC-05）与 TCP 桥接。工具栏提供端口下拉、刷新、波特率下拉、切换（`BAUD`）、连接/断开、自动扫描连接、失败自动重试（次数与间隔可设）、掉线自动重连与“插上新串口自动连接”。
- 握手以收到 `HELLO,VESC_VVVF,READY` 为准；扫描时对每个端口快速探测，连接成功后自动发送 `VOFA,0`、`CAPTURE,STREAM,STOP` 等命令复位残留流状态，再读参数。上位机与固件任意一方先启动，另一方就绪后都会自动完成握手；程序记住上次成功连接的端口，下次启动优先尝试。
- “连接安卓桥接”输入手机 IP 后经 `ReverseBridgeServer` 使用手机持有的蓝牙/USB 链路；`host_bridge.py` 或 Android 端“PC 桥接”让手机共享 PC 占用的串口链路，两条路径均承载同一文本协议与二进制波形流。
- 工具栏含 GAIN 滑条与输入（即时生效）、波形窗口长度、TIM1 死区读取/应用、VOFA+ 启停与遥测周期、读参数、发参数、固化调制策略、保存/导入 JSON。

### 功能页与窗口

上位机包含以下功能页：

- **加减速分段策略**：加速策略与减速策略独立或相同；频段增删、频率范围、调制模式、载波模式/频率/指数、参考波形、调制比模式与起终值、随机载波、HFI、CASCADE 级联子策略、动态开关角模型选择（模型清单来自工程 `poly_model.c/.h` 与固件目录）；每个策略段显示实时预览。
- **策略曲线**：按当前策略表绘制频率—调制比—模式曲线。
- **固件与开关角表**：0x51 协议在线升级固件（含 `PROGRESS` 断电续传、页进度与校验）、开关角表写入/擦除/同步（默认四表一键同步）、Flash 占用条（bootloader、APP、策略与参数、开关角表、系统页、剩余空间）与每张表地址/字节数、策略目录与动态表清单。
- **元件参数**：ADC 参考与满量程、母线分压电阻、采样电阻/增益/采样模式、NTC 参数与拓扑、35 个引脚属性与应用角色（采样通道可重映射到任意 ADC 引脚），经 `CFG,BEGIN/DATA/FINISH` 事务写入 cfg 页并即时应用。
- **手柄级位 / 加速度**：16 个手柄位置，每级频率变化率与等效加速度双向换算；滑行挡调制比下降/恢复斜坡速率。

独立窗口与工具栏覆盖实时波形显示（PWM 门极、开关角事件、DTC 轨迹、磁链轨迹、三相电流/母线电压）、速度模型与速度表、电机状态与故障记录、电流校准与诊断、编码器信息、死区与保护参数。支持 9600–921600 波特率下拉选择与自动重连；链路速率由操作员切换，程序不以波形刷新为由自行提速。

## Android 客户端

`AndroidApp/` 为 Android Studio 工程（Kotlin，命名空间与包名 `com.c8t6.vvvf`，版本 1.0.0，minSdk 23，compileSdk/targetSdk 35）。目录下的 `app-debug.apk` 为已构建的调试签名安装包，可直接复制到手机安装。

需要 JDK 17 与 Android SDK。设置 `ANDROID_HOME` 或在 `AndroidApp/` 下创建 `local.properties` 写入 `sdk.dir=<你的 SDK 路径>`，然后：

```bash
cd AndroidApp
gradle --no-daemon :app:assembleDebug
```

`build_apk.bat` 封装同一命令，Windows 下也可使用 `gradlew.bat assembleDebug`；输出位于 `AndroidApp/app/build/outputs/apk/debug/app-debug.apk`。运行单元测试：

```bash
gradle --no-daemon :app:testDebugUnitTest --offline --console=plain
```

客户端通过蓝牙 SPP（JDY-31、HC-05）、USB OTG 串口（CH340/CH341，经 `usb-serial-for-android`）或 `ReverseBridgeServer.kt` 提供的网络桥接与固件通信，功能覆盖：

- 运行控制：16 级牵引/制动手柄、基波频率设定、停止输出、方向设置/查询、GAIN 滑条与输入实时下发；实时状态显示频率、电压百分比、模式/参考波形/载波、三相电流、母线电压、温度、方向与估算速度。
- 车辆参数：极数、转差率、主动/从动齿轮齿数、车轮直径；每级频率变化率与等效加速度双向换算；滑行挡调制比斜坡。
- 调制策略：加速 A / 减速 D 独立或相同；频段增删与频率范围；ASYNC、SYNC、CHM、DTC、SQUARE、CASCADE 模式参数；DTC 频段编辑 4 列 DTCFG（滞环模型、磁链状态数 18/6、目标开关频率 0.1–5000.0 Hz、抖动强度）并恒带本段调制比曲线；固定/变化载波、参考波形、固定/自动调制比曲线、限幅与补偿、随机载波、HFI；动态开关角模型清单由 assets 中只读的 `poly_model.c/.h` 解析并与固件目录合并；读取固件参数、本机配置保存/恢复、完整 `PARAM` 事务写入与曲线预览。
- 实时 U-V 波形：接收 CRC16 校验的二进制 PWM/事件帧并重建 U-V 线电压，相位标记锁定显示窗口，0–100 ms 窗口，触发窗口保屏、断口与丢帧标注，CSV 导出（含 `duty_w_x255` 列）。
- 三相电流与母线：Iu、Iv、Iw、Vdc 四通道滚动曲线，遥测周期与时间窗可设，自动/手动量程，CSV 导出。
- DTC 与磁链：磁链轨迹显示与 CSV 导出；DSC 磁链边界预览（18 态削角十八边形 / 6 态正六边形，与固件 `dsc_entry()` 入口分区同构，策略页与 DTC 频段内同步显示）；DTC 频段 4 列 DTCFG 完整编辑、校验与往返编解码（兼容旧协议行）。
- 硬件与遥测：TIM1 死区读写、VOFA+ FireWater 格式 UDP 转发（IP/端口/周期可设）、波特率选择/切换（切换后按固件试运行窗口校验，失败自动回退）、HELLO 握手、自动重连、重试设置、通信日志与策略目录查询。

## 通信协议

固件在 USART2 上使用两类通道。文本通道承载控制命令与参数事务，行尾回车换行；二进制通道承载遥测与波形流。VESC 兼容部分采用 `0x02/0x03/0x04` 长度前缀帧与 CRC-16/XMODEM，命令 ID 包括固件版本查询（0）、遥测读取（4）、选择性遥测（50）、占空设定（5）、转速设定（8）、Terminal（20）与自定义应用数据（36）。文本应答与错误统一使用 `OK,`、`ERR,`、`FAULT,` 等前缀。

文本命令的一级关键字：

| 关键字 | 用途 |
| --- | --- |
| `PING`、`HELLO`、`INIT`、`BAUD` | 链路探测、握手（`HELLO,VESC_VVVF,READY`）、初始化快照（`I,<freq_x10>,<dir>,<down>,<up>,<coast>,<gain_x100>`）与波特率切换（`BAUD,GET` 查询） |
| `PARAM` | `BEGIN`/`SEG`/`CASCADE`/`GROUP,COMMIT`/`COMMIT`/`ABORT` 参数事务 |
| `STRATEGY` | `CATALOG` 全量目录、`DYNAMIC` 动态表目录、`START,<CATALOG\|DYNAMIC>,<start>,<want>` 分页目录 |
| `FREQ` | `GET`/`SET`/`RATE` 频率读设与变化率 |
| `RATIO`、`GAIN` | 调制比速率、滑行挡与全局增益参数 |
| `MOD`、`CARRIER`、`DEADTIME` | 模式、载波与死区参数；`MOD,FLASH,INFO/GET/SAVE/ERASE` 策略镜像管理 |
| `CURRENT`、`CSENSE` | 电流遥测、`STREAM` 波形流启停与查询；校准、死区补偿、EMA、自动校准与诊断 |
| `FAULT` | 故障读取、`INFO` 详情、`DEBOUNCE` 消抖与 `CLEAR` 清除；事件行 `FAULT,BKIN`、`FAULT,DETAIL`、`FAULT,RELEASED` |
| `ENC`、`BUS`、`DIR`、`STOP` | 编码器信息/PPR/复位、母线放电、方向设置与安全停机 |
| `STATE`、`CAPTURE`、`VOFA` | 状态查询、波形捕获（`STREAM,START[,window]`/`STREAM,STOP`）与 VOFA 输出（`VOFA,<0\|1>[,<ms>]`、`VOFA,GET`） |
| `CFG` | 元件参数：`GET INFO/ADC/CUR/NTC/PINS/PIN,<idx>` 与 `BEGIN`/`DATA`/`FINISH`/`ABORT` 事务 |
| `FLASH` | `LAYOUT` 汇总固件、策略、表区占用与每张表项；`TABLE,<idx>` 单表信息 |
| `BOOT` | `BOOT,UPDATE` 进入 bootloader 升级模式 |
| Terminal 别名 | `rpm <值>`、`duty <值>`、`brake` |

波形流以 `0xA5 0x5A` 为帧头，类型码 1 为 PWM、2 为开关角事件、4 为电流、0x7F 为流复位（DTC 波形复用开关角事件帧配合 Q32 相位标记，不设独立类型码）；VOFA 遥测每周期输出一行数值遥测（基波频率、调制比、模式、参考波形、载波参数、Iu/Iv/Iw、母线电压、转速等字段）。串口升级命令组使用 `0x51`（应答 `0x81`），子命令与流程见「功能」与「启动保护流程」。完整命令字段与载荷格式见 `Core/Src/main.c` 的 `UART_HandleCommand()`、`Core/Src/usart2_io.c` 与 `PC/protocol_utils.py`。

## 第三方组件许可

| 组件 | 路径 | 许可 |
| --- | --- | --- |
| CMSIS Core | `Drivers/CMSIS/` | Apache-2.0 |
| CMSIS Device STM32F1xx | `Drivers/CMSIS/Device/ST/` | Apache-2.0 |
| STM32F1 HAL Driver | `Drivers/STM32F1xx_HAL_Driver/` | BSD-3-Clause |
| usb-serial-for-android | Android 依赖（`com.github.mik3y:usb-serial-for-android:3.11.0`） | Apache-2.0 |

各目录附有对应许可文件 `LICENSE.txt`。

## 许可证

见仓库根目录 `LICENSE` 文件（GPL-3.0）。
