/* 固件内嵌开关角表描述接口。
 *
 * 表镜像数据由 PC/embedded_swa_tables_gen.py 从 switchangle/ 目录 CSV
 * 生成于 Core/Src/embedded_swa_tables.c，本头文件声明描述符类型与
 * 描述符表，供运行时供给模块（swa_provision）放置到开关角表区。
 */
#ifndef EMBEDDED_SWA_TABLES_H
#define EMBEDDED_SWA_TABLES_H

#include <stdint.h>

/* 单张内嵌开关角表：镜像为 92 字节表头加 payload 的紧凑字节流。 */
typedef struct {
    const uint8_t *blob;    /* 表镜像首地址（Flash 常量区） */
    uint32_t size;          /* 镜像字节数（表头 + payload） */
    uint32_t crc32;         /* 镜像 CRC32，crc 字段按零参与 */
    uint16_t a_num;         /* 相数 */
    uint16_t seg_num;       /* 分段数 */
    const char *name;       /* 表名，至多 15 字符 */
} EmbeddedSwaTable_t;

/* 内嵌表描述符表与数量，由生成文件定义。 */
extern const EmbeddedSwaTable_t embedded_swa_tables[];
extern const uint16_t embedded_swa_table_count;

#endif /* EMBEDDED_SWA_TABLES_H */