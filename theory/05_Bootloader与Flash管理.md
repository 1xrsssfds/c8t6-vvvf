# Bootloader 与 Flash 管理

STM32F103C8T6 的 64 KiB Flash 由一个 8 KiB 串口 IAP bootloader 与主固件 App 共享。bootloader 负责三件事：上电后判定启动 App 还是驻留升级、通过串口协议接收固件/策略/开关角表镜像、以按页事务与差异提交的方式保护 Flash 擦写寿命。主固件侧则由 `swa_provision.c` 在启动时把内嵌开关角表供给到表区、由 `modifiy_flash.c` 在加载策略镜像时对缺失引用做降级记录。本文给出分区布局、启动判定与喂狗握手、串口更新协议、按页事务与断点续传、磨损均衡机制的完整说明。实现位于 `Bootloader/bootloader.c`、`Core/Src/boot_meta.c`、`Core/Src/flash_program.c`、`Core/Src/swa_provision.c`。

---

## 一、Flash 空间分区与地址推导

![图 1 Flash 分区布局](images/boot_01_layout.png)

图 1 给出 64 KiB Flash（`0x08000000` – `0x08010000`，页 1 KiB）的分区结构。全片仅两个硬地址：bootloader 基址 `0x08000000` 与固件头 `0x08002000`（链接脚本与 VTOR 依赖）；其余边界全部由 meta 记录与目录扫描推导，随镜像伸缩：

| 分区 | 范围 | 说明 |
|---|---|---|
| bootloader 区 | `0x08000000` – `0x08002000` | 8 KiB，串口 IAP |
| 固件 App | `0x08002000` 起 | 末端 = 固件头 + align_up(fw_size) |
| 调制策略镜像 | meta 记录地址 | 预留 ≥ 1 KiB，页末端向上取整 |
| 开关角表区 | [table_limit, data_end) | 目录项指向，区间不重叠 |
| 系统页 4 页 | 末端向下：cfg / cat / meta / session | cfg 只读，cat 目录，meta 元数据，session 续传会话 |

分区推导集中在 `boot_meta.c`：`BootMeta_ProgramEnd()` 由 meta 的 `fw_size` 得固件末端；`BootMeta_StrategyStart()` 把策略区按固定容量预留（镜像增长时不挪动开关角表）；`BootMeta_TableLimit()` 即表区分配下界；`BootMeta_DataEnd()` = 末端 − 4 页。meta 页无效时 `Boot_FallbackEndInit()` 从数据区末端向下扫描 0xFF 边界推导应用末端，已登记表的最低地址收窄扫描上界，避免把表数据误判为固件。

表区分配遵循两条不变量：表须完整落在 `[table_limit, data_end)` 内且起始 4 字节对齐；目录项指向的表区间互不重叠（同名表允许覆写旧区间，共享擦除页允许但禁止区间重叠）。内嵌表由 `swa_provision.c` 以紧凑排布算法放置：4 字节对齐、不填充页尾，按页事务整体擦写，保证同页多张表的数据完整；用户表与紧凑区共享擦除页时，只在紧凑区需要重写时才把用户表搬到区外空闲页。

---

## 二、bootloader 启动判定与喂狗握手

![图 2 启动判定与喂狗握手流程](images/boot_02_bootflow.png)

图 2 给出复位后的完整判定流程。独立看门狗（IWDG）由 LSI 驱动、启动后不可关闭，bootloader 恢复 8 s 超时窗口并在初始化、握手窗口与停留循环中持续喂狗；App 须在主循环喂狗，形成双向喂狗握手。判定顺序如下：

1. **握手窗口**：复位后固定 115200 监听 400 ms，捕获上位机的 `BOOT,UPDATE` 字节流；命中即置停留请求。窗口内未请求时恢复 BKP 备份寄存器记录的波特率（`BKP->DR2` = 波特率/100，缺省 115200）。
2. **驻留判定**：显式升级请求（BKP 标志 `0x55AA` 或握手命中）、未完成固件会话、或停留请求任一成立，驻留 bootloader 等待串口命令。备份寄存器中的升级请求只有在固件记录有效时才代表真实升级会话——全片擦除后残留请求不得拦截已烧录的 App。
3. **正常启动**：上电/引脚复位，或非看门狗复位且调试器在线（烧录/在线调试），清零失败计数后跳转 App。
4. **失败累计**：其余复位（IWDG 复位、软件复位循环等）说明 App 上一次未能持续运行，累计失败计数。App 曾报告 HEALTHY 时允许连续 `BOOT_FAIL_LIMIT = 3` 次重试；从未报告 HEALTHY 时只尝试一次，尽快驻留。失败达阈值或向量表非法时驻留 bootloader。

双向喂狗握手的细节在 `Boot_JumpToApp()`：跳转前喂狗并把健康标记置为 PENDING（`0xA5A5`），App 初始化完成后回写 HEALTHY（`0x5A5A`）并清零失败计数。坏固件（关中断死循环、软件复位循环、跑飞）不喂狗或不断复位时，看门狗或复位分支接管并累计失败，最终停在 bootloader，串口升级始终可用。健康标记、失败计数、升级请求、波特率全部存于 BKP 备份寄存器，不占 Flash 擦写寿命。

向量表合法性由 `Boot_AppVectorPlausible()` 校验：MSP 落在 SRAM 区、复位入口为 Thumb 地址且落在 `[app_base, data_end)` 内。跳转经 `Boot_LaunchApp()` 切换 MSP 后立即进入，关闭 USART2 与其中断，重设 VTOR。

---

## 三、串口更新协议与命令时序

![图 3 串口更新协议与命令时序](images/boot_03_protocol.png)

### 3.1 帧格式

串口沿用 VESC 短帧：`0x02 len payload CRC16高 CRC16低 0x03`，CRC16 覆盖 len 与 payload，payload 上限 250 字节。`payload[0] = 0x51` 为固件更新命令（`FW_UPDATE_ID`），应答首字节 `0x81`（`FW_UPDATE_ACK`）；`payload[0] = 0x15` 为终端命令，bootloader 运行期间应答 `HELLO` 与 `BOOT,UPDATE`，保证上位机在 bootloader 驻留期间也有串口连接能力。

### 3.2 命令集

| 命令 | 值 | 作用 |
|---|---|---|
| CMD_START | 0x01 | 建立写会话（size/crc32/version[/目标地址]） |
| CMD_DATA | 0x02 | 按 offset 写入镜像数据，逐页提交 |
| CMD_FINISH | 0x03 | 全镜像 CRC32 校验并写 meta 固件记录 |
| CMD_JUMP | 0x04 | 清零失败计数并跳转 App |
| CMD_STATUS | 0x05 | 查询固件记录有效性与数据区容量 |
| CMD_ABORT | 0x06 | 放弃会话并擦除会话页 |
| CMD_PROGRESS | 0x07 | 查询续传偏移与目标 size/crc32 |
| CMD_SWA_INFO/READ/START/DATA/FINISH | 0x08–0x0C | 开关角表区信息、读、写会话 |
| CMD_SWA_CAT_SET/GET | 0x0D/0x0E | 目录项写入与读取 |
| CMD_SWA_ERASE_ALL | 0x0F | 擦除策略与表区（须 token 且固件记录有效） |

目标分三类：`SWA_TARGET_APP`（固件区，缺省）、`SWA_TARGET_STRATEGY`（携带目标地址且高于 app_base 时为策略镜像搬移）、`SWA_TARGET_TABLE`（开关角表区）。固件新镜像不得越过数据区且页范围不得覆盖已登记开关角表；策略目标允许任意 4 字节对齐地址，但覆盖页不得含固件或已登记表。

### 3.3 更新时序

图 3 下半部分给出一次固件更新的完整时序：CMD_START 建立会话并返回续传游标 → CMD_DATA × N 逐页写入（每次 ACK 携带游标）→ CMD_FINISH 全镜像 CRC32 校验、写 meta 固件记录 → CMD_JUMP 跳转 App。任何一步失败都可由上位机重发 CMD_START 续传或 CMD_ABORT 放弃。

---

## 四、按页事务写入与断点续传

![图 4 按页事务写入与断点续传](images/boot_04_session.png)

图 4 给出写入会话的内部结构。核心是三个机制：

1. **会话页**：`Boot_Session_t` 含 magic/size/crc32/target/base/seq 与 128 个逐页提交标记 `done[]`。会话页整页重写，magic 最后从擦除态落盘，中断不会留下半有效会话。
2. **页缓冲与差异提交**：CMD_DATA 把数据填入 1 KiB 页缓冲 `s_page_buf`，页满或写入结束时由 `Boot_CommitPage()` 提交——先 `memcmp` 整页，目标字节与已编程字节一致时跳过擦写；有差异时按需擦除（已擦页免擦）再整页写入，并把 `done[b]` 由 FFFF 编程为 FFFE。每页占一个独立半字、只编程一次，不依赖擦除。
3. **断点续传**：复位后 `Boot_SessionLoad()` 校验会话页 CRC，`Boot_SessionResumeOffset()` 扫描 `done[]` 定位首个未提交页对应的镜像偏移，上位机从该偏移续写；CMD_PROGRESS 可主动查询。CMD_FINISH 要求续传偏移等于 size，即全部页已提交。

同页回写受 `BOOT_PAGE_REWRITE_MAX = 3` 限制：上位机逐页回读校验后的重写允许回退到已提交页，但同一页连续重写超过 3 次即拒绝，防止异常循环写爆 Flash。CMD_ABORT 须擦除会话页，避免残留未完成标记使后续每次复位都停在 bootloader。

---

## 五、Flash 磨损均衡与写入保护

![图 5 磨损均衡与写入保护机制](images/boot_05_wear.png)

STM32 Flash 擦除寿命典型 10k 次/页。本设计把写放大压到最低的机制汇总于图 5：

1. **差异提交**：`Boot_CommitPage()` 与 `FlashProgram_WriteBytes()` 都先比较目标字节与已编程字节，一致时跳过——重复写入同一内容不产生擦除；
2. **magic 最后落盘**：目录页、会话页、meta 页的 magic 均从擦除态最后编程，写入顺序为数据字段先、crc32/magic 后，中断不会留下"半有效"记录；
3. **逐页提交标记**：会话页 `done[]` 半字 FFFF→FFFE 只编程一次，断点续传不重擦已提交页；
4. **同页重写限制**：`BOOT_PAGE_REWRITE_MAX = 3` 防止上位机异常重写循环；
5. **紧凑排布**：内嵌表 4 字节对齐、不填充页尾，同页多表按页事务整体擦写，既保证数据完整又减少页占用；
6. **目录 seq 递增**：目录头 `seq` 单调递增（`swa_provision.c` 每次重建 +1），配合新旧目录比较标识最新目录，旧槽自然淘汰。

bootloader 分区仅 8 KiB，`flash_program.c` 在 `SWA_CATALOG_BOOTLOADER` 宏下直接操作 FPEC 寄存器（解锁键 `0x45670123`/`0xCDEF89AB`、页擦除、半字编程、编程后回读校验），不链接 HAL Flash 驱动；App 侧则走 HAL 的 `HAL_FLASHEx_Erase`/`HAL_FLASH_Program`。两条路径共用同一组 `FlashProgram_*` 接口与范围校验（地址须落在 `[g_app_flash_base, 0x08010000]`）。

---

## 六、PC 侧烧写与复位恢复

`Bootloader/flash_all.py` 是 PC 侧统一烧写入口，支持 ST-LINK（`ST-LINK_CLI` / `STM32_Programmer_CLI`）、J-Link 与 OpenOCD 三种工具链：先 `check_images()` 校验 bin/hex 镜像与 `app_base` 一致性，再按检测到的工具烧写 bootloader 与 App。

一个实际的运维细节是**调试终止后的复位恢复**：ST-LINK GDB 调试会话终止后核心保持 halt，上位机串口将无应答。`flash_all.py --reset-run` 通过 `ST-LINK_CLI -c SWD -Rst -Run`（回退 `STM32_Programmer_CLI -c port=SWD -rst`）把核心恢复运行，跳过镜像校验，专用于烧录/调试后恢复 MCU 运行态。

串口更新（VESC `0x51` 命令）与 SWD 烧写是两条互补路径：前者无需拆机、可断点续传、写入 meta 固件记录；后者用于全片擦除后的首次烧写与 bootloader 自身的更新。SWD 烧录后若固件记录无效，下次启动由 `swa_provision.c` 检测 meta「固件刚更新」标志（`BOOT_META_FLAG_FW_UPDATED`）执行一次性布局整理，重建内嵌表与目录。

---

## 附：本文引用的源码位置

| 内容 | 位置 |
|---|---|
| 启动判定与喂狗握手 | `Bootloader/bootloader.c` `main()`、`Boot_JumpToApp()` |
| 串口协议与命令 | `Bootloader/bootloader.c` `Boot_HandleCommand()`、`Bootloader.h` 命令表 |
| 按页事务与续传 | `Bootloader/bootloader.c` `Boot_CommitPage()`、`Boot_SessionResumeOffset()` |
| 分区推导 | `Core/Src/boot_meta.c`、`Core/Inc/boot_meta.h` |
| Flash 擦写双路径 | `Core/Src/flash_program.c` |
| 内嵌表供给与目录重建 | `Core/Src/swa_provision.c` |
| 策略加载 LOST 降级 | `Core/Src/modifiy_flash.c` `modflash_fix_record()` |
| PC 烧写与复位恢复 | `Bootloader/flash_all.py` |