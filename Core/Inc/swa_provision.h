/* 上电供给接口：固件内嵌开关角表与 meta 固件记录的运行时放置。 */
#ifndef SWA_PROVISION_H
#define SWA_PROVISION_H

#include <stdbool.h>

/* 供给流程：
 * 1. meta 固件记录与实际运行镜像不一致时按链接脚本尺寸与 CRC 修复；
 * 2. 内嵌开关角表逐张供给：目录中同名同 CRC 且数据校验通过的保留原址，
 *    其余在表区内自规划地址写入（紧凑镜像，擦除安全由占位校验保证）；
 * 3. 全部内嵌表就位后重建目录页（仅含内嵌表，内容未变时不重写）。
 * 返回 false 表示供给未完成，目录页保持原内容，调用方可继续启动。 */
bool SwaProvision_Run(void);

#endif /* SWA_PROVISION_H */