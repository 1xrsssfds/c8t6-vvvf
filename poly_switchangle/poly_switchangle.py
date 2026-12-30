# -*- coding: utf-8 -*-
# 开关角模型拟合入口

import os
import sys

_PC_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "PC")
if _PC_DIR not in sys.path:
    sys.path.insert(0, _PC_DIR)

from poly_model_generator import (  # noqa: F401
    CSV_DIR, Q_SHIFT, Q16_COORD_MAX, SWA_TBL_MAGIC, SWA_TBL_VERSION,
    SWA_NAME_LEN, SWA_TBL_HEADER_FMT, SWA_TBL_HEADER_SIZE,
    build_table_blob, list_csv_banks, load, process_file, main,
)

if __name__ == "__main__":
    main(verbose=True)
