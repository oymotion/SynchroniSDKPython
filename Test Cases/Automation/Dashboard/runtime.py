# -*- coding: utf-8 -*-
"""源码 / 打包(exe) 两种运行方式下的目录定位。

- 源码：Dashboard 位于 <repo>/Test Cases/Automation/Dashboard
- exe ：脚本与手工用例作为数据打进 _MEIPASS（只读）；
        报告 / 状态 / 运行日志写到 exe 同级目录，保证可写且不随临时目录丢失。
"""

from __future__ import annotations

import sys
from pathlib import Path

FROZEN = bool(getattr(sys, "frozen", False))
_HERE = Path(__file__).resolve().parent

if FROZEN:
    RESOURCE_ROOT = Path(getattr(sys, "_MEIPASS", _HERE.parent))
    TEST_CASES_DIR = RESOURCE_ROOT / "Test Cases"
    AUTOMATION_DIR = TEST_CASES_DIR / "Automation"
    OUTPUT_ROOT = Path(sys.executable).resolve().parent
    STATE_DIR = OUTPUT_ROOT / "Dashboard" / "state"
else:
    RESOURCE_ROOT = _HERE.parent.parent.parent
    TEST_CASES_DIR = _HERE.parent.parent
    AUTOMATION_DIR = _HERE.parent
    OUTPUT_ROOT = RESOURCE_ROOT
    STATE_DIR = _HERE / "state"

REPO_ROOT = RESOURCE_ROOT
MANUAL_DIR = TEST_CASES_DIR / "Manual Cases"
GENERALIZED_DIR = AUTOMATION_DIR / "Generalized"
REPORT_DIR = OUTPUT_ROOT / "Test Reports"
LOG_DIR = STATE_DIR / "logs"
# 失败用例的证据包目录（每个用例一个 zip：SDK 日志 + 终端输出 + env.txt）
EVIDENCE_DIR = STATE_DIR.parent / "evidence"
