# 生成固件内嵌开关角表数据文件 Core/Src/embedded_swa_tables.c。
#
# 从 switchangle/ 目录的指定 CSV 生成页内紧凑表镜像（92 字节表头 +
# payload，不做页对齐填充），以 C 常量数组形式输出，供固件运行时
# 供给模块放置到开关角表区。生成文件随仓库提交，禁止手工修改。
#
# 用法：python PC/embedded_swa_tables_gen.py [表名1,表名2,...]
# 缺省表名列表与固件默认段绑定一致（L2Chm9Alt1/7Alt1/5Alt1/3Alt1）。

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import poly_model_generator as generator

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_PATH = os.path.join(REPO_ROOT, "Core", "Src", "embedded_swa_tables.c")
DEFAULT_TABLE_NAMES = ["L2Chm9Alt1", "L2Chm7Alt1", "L2Chm5Alt1", "L2Chm3Alt1"]


def c_identifier(name):
    """表名转为 C 标识符后缀（小写、非法字符换下划线）。"""
    return "".join(ch if ch.isalnum() else "_" for ch in name).lower()


def format_byte_rows(data, per_row=16):
    """字节流格式化为每行 per_row 个十六进制字面量的 C 初始化列表。"""
    lines = []
    for start in range(0, len(data), per_row):
        row = data[start:start + per_row]
        lines.append("    " + ", ".join(f"0x{b:02X}" for b in row) + ",")
    return "\n".join(lines)


def build_specs(names):
    """按名从 CSV 目录取表并生成紧凑镜像描述，校验名称与尺寸一致。"""
    banks = {b["name"]: b["path"] for b in generator.list_csv_banks()}
    specs = []
    for name in names:
        path = banks.get(name)
        if path is None:
            raise SystemExit(f"switchangle/ 目录缺少 {name}.csv")
        spec = generator.build_table_blob(path)
        if spec.get("name") != name:
            raise SystemExit(f"{name}: 生成器返回名称不一致 {spec.get('name')!r}")
        blob = spec["blob"]
        if len(blob) != spec["data_size"]:
            raise SystemExit(f"{name}: 镜像长度与 data_size 不一致")
        specs.append({"name": name, "blob": blob, "crc32": spec["crc32"],
                      "a_num": spec["a_num"], "seg_num": spec["seg_num"]})
    return specs


def render_source(specs):
    """渲染 embedded_swa_tables.c 全文。"""
    out = [
        "/* 固件内嵌开关角表数据：由 PC/embedded_swa_tables_gen.py 生成，",
        " * 数据来源 switchangle/ 目录 CSV；重新生成请运行该脚本。 */",
        '',
        '#include "embedded_swa_tables.h"',
        '',
    ]
    for spec in specs:
        ident = c_identifier(spec["name"])
        out.append(f"/* {spec['name']}：a_num={spec['a_num']} seg_num={spec['seg_num']} "
                   f"crc32=0x{spec['crc32']:08X} size={len(spec['blob'])}B */")
        out.append(f"static const uint8_t s_blob_{ident}[{len(spec['blob'])}] = {{")
        out.append(format_byte_rows(spec["blob"]))
        out.append("};")
        out.append("")
    out.append("const EmbeddedSwaTable_t embedded_swa_tables[] = {")
    for spec in specs:
        ident = c_identifier(spec["name"])
        out.append(f"    {{ s_blob_{ident}, sizeof(s_blob_{ident}), "
                   f"0x{spec['crc32']:08X}UL, {spec['a_num']}U, {spec['seg_num']}U, "
                   f"\"{spec['name']}\" }},")
    out.append("};")
    out.append("")
    out.append("const uint16_t embedded_swa_table_count =")
    out.append("    (uint16_t)(sizeof(embedded_swa_tables) / sizeof(embedded_swa_tables[0]));")
    out.append("")
    return "\n".join(out)


def main(argv):
    if len(argv) > 1 and argv[1].strip():
        names = [n.strip() for n in argv[1].split(",") if n.strip()]
    else:
        names = list(DEFAULT_TABLE_NAMES)
    specs = build_specs(names)
    with open(OUTPUT_PATH, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(render_source(specs))
    total = sum(len(s["blob"]) for s in specs)
    for spec in specs:
        print(f"{spec['name']}: size={len(spec['blob'])}B crc32=0x{spec['crc32']:08X} "
              f"a_num={spec['a_num']} seg_num={spec['seg_num']}")
    print(f"合计 {total}B，已写入 {OUTPUT_PATH}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))