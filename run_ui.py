#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from pathlib import Path
import sys
# 允许在“未安装包”时直接运行：python run_ui.py
ROOT_DIR = Path(__file__).resolve().parent
SRC_DIR = ROOT_DIR / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from gripper_standalone.ui import main


if __name__ == "__main__":
    main()
