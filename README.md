# C8T6 VVVF 三相异步电机变频器

基于 STM32F103C8T6 的三相 VVVF 变频器工程，由固件、Windows PC 上位机与 Android 客户端三部分组成。固件实现异步/同步 SPWM、不连续 PWM（DPWM）、开关角调制（SHEPWM/CHMPWM/EPWM/中间60度CPWM）、直接转矩控制（DTC）与方波；上位机与客户端通过串口完成控制、参数编辑、实时监视和波形采集。

## 功能

- 基波频率 0–10000 Hz，16 级牵引/制动手柄，多段频率变化率可配置
- 异步调制、同步调制、方波、开关角调制、DTC 五种调制引擎，按频率策略表自动切换
- 9 种参考波形：SPWM、DPWM0/1/2/3、DPWM_MIN/MAX、THI_SINE、THI_TRIANGLE
- 参数分组事务协议，支持在线编辑策略表与开关角模型
- 三相电流、母线电压、温度遥测与二进制波形流
- VESC 6.06 兼容帧结构、命令 ID 与遥测字段
- PC 上位机与 Android 客户端共用同一套串口协议

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `Core/` | 固件源码与头文件：状态机、调制、DTC、参数表、通信 |
| `Drivers/` | STM32F1 HAL、CMSIS 与器件头文件 |
| `cmake/` | arm-none-eabi 工具链配置 |
| `PC/` | Windows 上位机（Python + tkinter） |
| `AndroidApp/` | Android 客户端（Kotlin + Gradle 9.6） |
| `.vscode/tasks.json` | 构建与烧录任务 |
| `.vscode/jlink_program.jlink` | J-Link Commander 烧录脚本 |
| `docs/images/` | 研发文档配图 |
| `VVVF正式版_C8T6.md` | 研发报告源稿 |
| `C8T6_研发报告.docx` | 研发报告 Word 版 |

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

输出文件为 `build/Debug/c8t6_vvvf.elf`、`build/Debug/c8t6_vvvf.hex` 与 `build/Debug/c8t6_vvvf.bin`。

## 烧录

J-Link Commander（在工程根目录执行）：

```bash
JLink.exe -CommanderScript .vscode/jlink_program.jlink
```

OpenOCD：

```bash
openocd -f interface/jlink.cfg -c "transport select swd" -f target/stm32f1x.cfg \
  -c "adapter speed 4000" -c "program build/Debug/c8t6_vvvf.hex verify reset exit"
```

ST-Link：

```bash
st-flash --format ihex write build/Debug/c8t6_vvvf.hex
```

## PC 上位机

依赖见 `PC/requirements.txt`（`pyserial>=3.5`）。使用虚拟环境：

```bash
python -m venv .venv
.venv/Scripts/activate
pip install -r PC/requirements.txt
python PC/upper_computer.py
```

`PC/run_upper_computer.bat` 使用本机 conda 环境 `%USERPROFILE%\.conda\envs\vvvf\python.exe`；未安装该环境时使用上面的 venv 命令。

## Android 客户端

需要 JDK 17 与 Android SDK。设置 `ANDROID_HOME` 或在 `AndroidApp/` 下创建 `local.properties` 写入 `sdk.dir=<你的 SDK 路径>`，然后：

```bash
cd AndroidApp
./gradlew assembleDebug
```

Windows 下使用 `gradlew.bat assembleDebug`，输出位于 `AndroidApp/app/build/outputs/apk/debug/`。

## 通信协议

固件使用 UART 文本协议传输控制命令与参数分组事务，二进制帧传输遥测与波形流。VESC 兼容部分采用 `0x02/0x03/0x04` 长度前缀帧与 CRC-16/XMODEM，支持固件版本查询、遥测读取、占空/电流设定、Terminal 命令与自定义数据。详细命令表与载荷格式见 `C8T6_研发报告.docx`。

## 第三方组件许可

| 组件 | 路径 | 许可 |
| --- | --- | --- |
| CMSIS Core | `Drivers/CMSIS/` | Apache-2.0 |
| CMSIS Device STM32F1xx | `Drivers/CMSIS/Device/ST/` | Apache-2.0 |
| STM32F1 HAL Driver | `Drivers/STM32F1xx_HAL_Driver/` | BSD-3-Clause |

各目录内保留了原始 `LICENSE.txt`。

## 许可证

见仓库根目录 `LICENSE` 文件。
