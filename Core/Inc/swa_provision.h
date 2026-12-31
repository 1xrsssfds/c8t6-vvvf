/* 上电供给接口：固件内嵌开关角表与 meta 固件记录的运行时放置。 */
#ifndef SWA_PROVISION_H
#define SWA_PROVISION_H

#include <stdbool.h>

/* 供给流程：
 * 1. meta 固件记录与实际运行镜像不一致时按链接脚本尺寸与 CRC 修复（置固件更新标志）；
 * 2. 内嵌开关角表逐张校验：目录中已列出的同名表在固件更新时按规划地址重建，
 *    非更新时保留其现有地址与数据；目录中缺少的同名表视为用户删除，不再重建；
 *    目录无效（首次供给）时按规划地址放置；
 * 3. 目录内容或固件占用变化时重建目录页（内容未变时不重写）。
 * 返回 false 表示供给未完成，目录页保持原内容，调用方可继续启动。 */
bool SwaProvision_Run(void);

#endif /* SWA_PROVISION_H */