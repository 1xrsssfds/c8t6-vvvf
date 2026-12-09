# C8T6 VVVF 三相异步电机变频器

基于 STM32F103C8T6 的三相 VVVF 变频器工程，由固件、Windows PC 上位机与 Android 客户端三部分组成。固件实现异步/同步 SPWM、不连续 PWM（DPWM）、开关角调制（SHEPWM/CHMPWM/EPWM/中间60度CPWM）、直接转矩控制（DTC）与方波；上位机与客户端通过串口完成控制、参数编辑、实时监视和波形采集。

## 功能

- 基波频率 0–20000 Hz，分辨率 0.1 Hz；载波频率上限 100 kHz，支持固定载波与自动载波；随机载波幅度上限 19999.9 Hz、随机间隔 0.05–65535 ms。DTC 模式工作频段上限 400 Hz。
- 16 级牵引/制动手柄，每级频率变化率独立配置；频率策略表最多 16 段，CASCADE 级联最多 8 级。
- 六种工作模式：异步调制（ASYNC）、同步调制（SYNC）、方波（SQUARE）、开关角调制（SHEPWM、CHMPWM）、折角调制（EP）、中间60°调制（CP）、级联（CASCADE）、磁链滞环（DTC）。异步与同步共用同一波形表，区别仅在相位步进；同步调制按每周期脉冲数整步推进。
- 九种参考波形：SPWM、DPWM0、DPWM1、DPWM2、DPWM_MIN、DPWM_MAX、DPWM3、THI_SINE、THI_TRIANGLE。DPWM 族由零序分量门控实现 0°/90°/180°/270° 钳位，THI_SINE 采用 `sin(θ)+sin(3θ)/6` 三次谐波注入。
- 开关角调制由定点拟合查表 bank 与应用侧计算型 CP/EP 策略共同构成。固件固化 4 个查表 bank（ID 0–3）与 11 个计算型策略（ID 4–14，CP15/13/11/9/7/5/3、EP9/7/5/3）；目录通过 `STRATEGY,CATALOG` 查询。
- DTC 采用 6 个非零电压矢量与磁链滞环，控制拍 44.1 kHz；多边形磁链轨迹为 `N = 12c + 6` 族，c = 0…5 对应 6/18/30/42/54/66 边，支持按频率自适应选择。
- 参数分组事务协议：`PARAM,BEGIN` → `PARAM,SEG` / `PARAM,CASCADE` → `PARAM,GROUP,COMMIT` → `PARAM,COMMIT`，支持 `ABORT` 回退；参数打包记录为 108 B。
- 三相电流、母线电压与 NTC 温度遥测；二进制波形流支持 PWM、开关角事件、DTC 压缩轨迹、电流波形与复位帧。
- TIM1 互补输出，死区由 `BDTR.DTG` 硬件插入；BKIN 低有效硬件保护，母线放电可程控。
- VESC 6.06 兼容帧结构、命令 ID 与遥测字段缩放；Terminal 支持 `rpm`、`duty`、`brake` 别名。
- PC 上位机与 Android 客户端共用同一套串口协议，波特率 9600–921600，上电默认 115200。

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

PWM 为 3.3 V 逻辑电平，必须经隔离驱动电路连接功率桥。三相电流在 TIM1_CH4 触发的注入组内连续转换，采样起点依据本周期三相占空比选取，保证转换在有效导通窗口内完成。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `Core/` | 固件源码与头文件：状态机、调制、DTC、参数表、保护与通信 |
| `Core/Src/poly_model.c`、`Core/Inc/poly_model.h` | 由 `poly_switchangle.py` 生成的定点开关角拟合表，固件直接编译 |
| `Drivers/` | STM32F1 HAL、CMSIS 与器件头文件 |
| `cmake/` | arm-none-eabi 工具链配置 |
| `PC/` | Windows 上位机（Python + tkinter） |
| `PC/upper_computer.py` | 上位机主程序 |
| `PC/strategy_editor.py` | 策略表编辑与 APK 配置导入导出 |
| `PC/protocol_utils.py` | 协议常量、CRC、遥测换算与波形帧解析 |
| `AndroidApp/` | Android 客户端（Kotlin + Gradle 9.6） |
| `tools/poly_switchangle/poly_switchangle.py` | 开关角 CSV → `poly_model.c/.h` 生成器 |
| `tools/poly_switchangle/switchangle/` | 191 个 `L2*` 系列开关角 CSV |
| `tools/poly_switchangle/from_swangle/` | 22 个 CHM/SHE/W/CP 系列 CSV，含 `branches/`、`misc/` 子目录 |
| `.vscode/tasks.json` | 构建与烧录任务 |
| `.vscode/jlink_program.jlink` | J-Link Commander 烧录脚本 |
| `CMakeLists.txt`、`CMakePresets.json` | CMake 目标与预设 |
| `STM32F103XX_FLASH.ld`、`startup_stm32f103xb.s` | 链接脚本与启动文件 |
| `LICENSE` | GPL-3.0 许可证 |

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

输出文件为 `build/Debug/c8t6_vvvf.elf`、`build/Debug/c8t6_vvvf.hex` 与 `build/Debug/c8t6_vvvf.bin`。固化镜像占用 FLASH 约 76 KB、RAM 约 20 KB，RAM 余量很小，增加开关角 bank 前应核对链接结果。

## 生成开关角拟合表

`tools/poly_switchangle/poly_switchangle.py` 将开关角 CSV 拟合为定点模型，输出 `poly_model.c` 与 `poly_model.h` 到当前工作目录。脚本只扫描 `CSV_DIR` 指定目录下当前层的 `*.csv`（默认 `CSV_DIR = "."`），不递归子目录。

数据源分布如下：

| 目录 | 数量 | 内容 |
| --- | --- | --- |
| `tools/poly_switchangle/switchangle/` | 191 | `L2Chm*`、`L2She*` 系列 CSV |
| `tools/poly_switchangle/from_swangle/` | 22 | `CHM*`、`SHE*`、`W*`、`CP*` 系列 CSV，含 `branches/`、`misc/` 子目录 |

脚本对每段数据独立试算 0–5 阶多项式与原始点直存（LUT）两类策略：先按 C 端定点位级语义计算最大角度误差，过滤误差大于 0.05° 的方案，再在达标方案中选存储体积最小者。角度为 Q14 定点（`1 << q_shift` 对应 90°），调制比为 Q16 无符号定点；系数类型按实际范围在 `int16_t` 与 `int32_t` 之间自适应选择。

固件固化 4 个 bank：`L2Chm3Alt1`、`L2Chm5Alt1`、`L2Chm7Alt1`、`L2Chm9Alt1`。STM32F103C8T6 的 64 KB Flash 无法容纳全部 213 个 CSV 对应的模型，因此需通过白名单挑选。

依赖 NumPy：

```bash
python -m pip install numpy
```

以下命令生成与固件当前一致的 4 bank 模型（在仓库根目录、Git Bash 中执行）：

```bash
mkdir -p build_model
cp tools/poly_switchangle/poly_switchangle.py build_model/
cp tools/poly_switchangle/switchangle/L2Chm3Alt1.csv \
   tools/poly_switchangle/switchangle/L2Chm5Alt1.csv \
   tools/poly_switchangle/switchangle/L2Chm7Alt1.csv \
   tools/poly_switchangle/switchangle/L2Chm9Alt1.csv build_model/
cd build_model
python poly_switchangle.py
```

输出：

```text
输出文件: poly_model.c, poly_model.h
```

将生成物放入固件源码目录并重新编译：

```bash
cp poly_model.c ../Core/Src/poly_model.c
cp poly_model.h ../Core/Inc/poly_model.h
cd ..
cmake --build --preset Debug
```

选择其他 bank 有两种方式：将目标 CSV 放入 `build_model/`（目录内只保留需要的文件），或编辑 `poly_switchangle.py` 顶部的 `OUTPUT_BANKS` 白名单，列表顺序即生成的 bank ID 顺序。`GLOBAL_M_RANGE` 默认为 `None`，调制比范围由参与生成的 CSV 自动推导；白名单改变时全局 Q16 映射范围随之改变，`.c` 与 `.h` 必须成对使用。

`poly_model.h` 中的 `SWITCHANGLE_STRAT_NUM` 决定计算型 CP/EP 策略的起始 ID。bank 数量改变后，查询目录：

```text
> STRATEGY,CATALOG
STRATEGY,CATALOG,15,0,7,9,1,7,9,2,7,9,3,7,9,4,0,0,...,14,0,0
```

返回格式为 `STRATEGY,CATALOG,<总数>,<bank ID>,<a_num>,<seg_num>,...`；查表 bank 上报模型维度，计算型策略上报 0。总数等于查表 bank 数加 11。策略表中 `switchangle_bank` 字段按新的 bank ID 设置，再经 `PARAM` 事务写入设备。

校验流程：

```bash
cmake --build --preset Debug
JLink.exe -CommanderScript .vscode/jlink_program.jlink
```

## 烧录

先确认构建产物 `build/Debug/c8t6_vvvf.hex` 存在。在工程根目录执行下列任一方式。

J-Link Commander：

```bash
JLink.exe -CommanderScript .vscode/jlink_program.jlink
```

脚本内容对应 SWD、4 MHz、`STM32F103C8`、加载 hex、复位并运行。VS Code 中对应任务 `C8T6: Flash (J-Link · SEGGER)`；擦除芯片使用 `C8T6: Erase Chip (J-Link)`。

OpenOCD（命令行或 VS Code 任务 `C8T6: Flash (J-Link · OpenOCD)`）：

```bash
openocd -f interface/jlink.cfg -c "transport select swd" -f target/stm32f1x.cfg \
  -c "adapter speed 4000" -c "program build/Debug/c8t6_vvvf.hex verify reset exit"
```

任务配置使用 `c8t6_vvvf.elf`，命令行示例使用 hex，两者均由同一次构建生成。

ST-Link：

```bash
st-flash --format ihex write build/Debug/c8t6_vvvf.hex
```

烧录后串口默认 115200。发送 `PING` 或 `HELLO` 可确认链路；发送 `STRATEGY,CATALOG` 可核对模型 bank 数量与维度。

## PC 上位机

依赖见 `PC/requirements.txt`（`pyserial>=3.5`）。使用虚拟环境：

```bash
python -m venv .venv
.venv/Scripts/activate
pip install -r PC/requirements.txt
python PC/upper_computer.py
```

`PC/run_upper_computer.bat` 使用本机 conda 环境 `%USERPROFILE%\.conda\envs\vvvf\python.exe`；未安装该环境时使用上面的 venv 命令。

上位机包含以下功能页：实时波形显示（PWM 门极、开关角事件、DTC 轨迹、电流）、策略表编辑、手柄级位/加速度、速度模型与速度表、电机状态与故障记录、DTC 高级参数、电流校准与诊断、编码器信息、死区与保护参数、APK 配置导入导出。支持 9600–921600 波特率下拉选择与自动重连；链路速率由操作员切换，程序不以波形刷新为由自行提速。

## Android 客户端

需要 JDK 17 与 Android SDK。设置 `ANDROID_HOME` 或在 `AndroidApp/` 下创建 `local.properties` 写入 `sdk.dir=<你的 SDK 路径>`，然后：

```bash
cd AndroidApp
./gradlew assembleDebug
```

Windows 下使用 `gradlew.bat assembleDebug`，输出位于 `AndroidApp/app/build/outputs/apk/debug/`。运行单元测试：

```bash
./gradlew.bat testDebugUnitTest --offline --console=plain
```

客户端通过 USB OTG 串口或 `ReverseBridgeServer.kt` 提供的网络桥接与固件通信，功能覆盖手柄控制、频率与调制比设定、策略与 DTC 参数编辑、实时波形与 DTC 曲线显示、开关角 bank 目录查看。Kotlin 源码按职责划分：

| 文件 | 职责 |
| --- | --- |
| `MainActivity.kt` | 主界面、串口连接、命令收发与交互调度 |
| `C8Protocol.kt` | 帧格式、CRC、遥测换算与电压比显示 |
| `StrategyModels.kt` | 策略表模型、参数编解码与 DTC 参数 |
| `PolyModelCatalog.kt` | `STRATEGY,CATALOG` 目录解析 |
| `SignalViews.kt` | PWM/事件/电流波形绘制 |
| `CabViews.kt` | 手柄与仪表控件 |
| `FluxGeometry.kt` | 磁链多边形几何计算 |
| `DtcCurveView.kt`、`StrategyCurveView.kt` | DTC 与策略曲线绘制 |
| `ReverseBridgeServer.kt` | 网络反向桥接服务 |

## 通信协议

固件在 USART2 上使用两类通道。文本通道承载控制命令与参数事务，行尾回车换行；二进制通道承载遥测与波形流。VESC 兼容部分采用 `0x02/0x03/0x04` 长度前缀帧与 CRC-16/XMODEM，命令 ID 包括固件版本查询（0）、遥测读取（4）、选择性遥测（50）、占空设定（5）、转速设定（8）、Terminal（20）与自定义应用数据（36）。

文本命令的一级关键字：

| 关键字 | 用途 |
| --- | --- |
| `PING`、`HELLO`、`INIT`、`BAUD` | 链路探测、握手、初始化与波特率切换 |
| `PARAM` | `BEGIN`/`SEG`/`CASCADE`/`GROUP,COMMIT`/`COMMIT`/`ABORT` 参数事务 |
| `STRATEGY` | `CATALOG` 查询开关角策略目录 |
| `FREQ` | `GET`/`SET`/`RATE` 频率读设与变化率 |
| `RATIO`、`GAIN` | 调制比速率、滑行与增益参数 |
| `MOD`、`CARRIER`、`DEADTIME` | 模式、载波与死区参数 |
| `CURRENT`、`CSENSE` | 电流遥测、波形流与校准诊断 |
| `FAULT` | 故障读取、详情查询、消抖设置与清除 |
| `ENC`、`BUS`、`DIR`、`STOP` | 编码器、母线放电、方向与安全停机 |
| `STATE`、`CAPTURE`、`VOFA` | 状态查询、波形捕获与 VOFA 输出 |
| `DTCADV` | DTC 高级参数组 |
| Terminal 别名 | `rpm <值>`、`duty <值>`、`brake` |

波形流以 `0xA5 0x5A` 为帧头，类型码 1 为 PWM、2 为开关角事件、3 为 DTC 压缩轨迹、4 为电流、0x7F 为流复位。完整命令字段与载荷格式见 `Core/Src/main.c` 的 `UART_HandleCommand()`、`Core/Src/usart2_io.c` 与 `PC/protocol_utils.py`。

## 第三方组件许可

| 组件 | 路径 | 许可 |
| --- | --- | --- |
| CMSIS Core | `Drivers/CMSIS/` | Apache-2.0 |
| CMSIS Device STM32F1xx | `Drivers/CMSIS/Device/ST/` | Apache-2.0 |
| STM32F1 HAL Driver | `Drivers/STM32F1xx_HAL_Driver/` | BSD-3-Clause |

各目录内保留了原始 `LICENSE.txt`。

## 许可证

见仓库根目录 `LICENSE` 文件。
