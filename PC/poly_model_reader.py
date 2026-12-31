# -*- coding: utf-8 -*-
"""兼容入口：模型与开关角表解析已合并至 poly_model_generator.py。

保留本文件以兼容既有脚本的导入路径；实现唯一来源为 poly_model_generator，
数据源仍是 Core/Src/poly_model.c 与 Core/Inc/poly_model.h，不写死表数量。
"""

from poly_model_generator import (
    find_project_root,
    _parse_models,
    _parse_global_range,
    _parse_bank_layout,
    load_switchangle_banks,
    load_switchangle_layout,
    load_model_tables,
    describe_bank,
    list_model_tables,
    build_model_table_blob,
    SWA_TBL_MAGIC,
    SWA_TBL_VERSION,
    SWA_TBL_HEADER_FMT,
    SWA_TBL_HEADER_SIZE,
    SWA_NAME_LEN,
)

__all__ = [
    "find_project_root",
    "load_switchangle_banks",
    "load_switchangle_layout",
    "load_model_tables",
    "describe_bank",
    "list_model_tables",
    "build_model_table_blob",
]
