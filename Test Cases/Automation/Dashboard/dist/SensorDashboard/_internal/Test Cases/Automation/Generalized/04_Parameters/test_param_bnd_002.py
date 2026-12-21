# -*- coding: utf-8 -*-
"""PARAM-BND-002：setParam/getParam 空串/None key。

对应用例：04_参数.md -> PARAM-BND-002
可自动化：auto（无需设备，仅 controller 级）

流程：
  1) 先把 controller 日志目录指向受控临时目录（setLogPath(True, tempdir)），避免污染默认目录
  2) 逐项执行并捕获返回/异常：
     - setParam("", "ON")
     - setParam(None, "ON")
     - getParam("")
     - getParam(None)
  3) 判定（逐项独立）：返回以 "Error" / "抛异常" / "<" 开头且进程不崩溃 = 被拒绝（PASS）；
     返回 "OK" 或其它非拒绝值 = FAIL（空 key 误命中）
  4) 打印每项实际返回，便于人工核对

说明：
  本用例为 key 入参边界校验，空串/None key 不应误命中任何参数，也不应导致进程崩溃。
  手工用例措辞为"返回 Error 开头或明确拒绝，不崩溃、不抛异常"；脚本按 AGENTS §4.3
  三态统一判定：抛异常但进程存活同样记为"被拒绝"（PASS），实际返回已逐项打印，
  若设备/SDK 真抛出异常可在输出中复核。

前置条件：
  - 无特殊前置条件（无需设备，仅 controller 级测试）
"""

import os
import sys
import tempfile

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match


def _is_rejected(v):
    """SDK 1.4.3 起「被拒绝」三态：Error 开头 / 抛异常 开头 / < 开头。"""
    return isinstance(v, str) and (v.startswith("Error") or v.startswith("抛异常") or v.startswith("<"))


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("PARAM-BND-002 setParam/getParam 空串/None key", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 无特殊前置条件（无需设备，仅 controller 级测试）", flush=True)

    results = []

    # 受控日志目录：避免日志落到默认目录造成污染
    log_dir = tempfile.mkdtemp(prefix="sdklog_bnd_")
    print(f"\n[日志目录] 使用受控目录 {log_dir}", flush=True)
    try:
        ctrl.setLogPath(True, log_dir)
        log_txt = f"setLogPath(True, {log_dir}) 无异常"
        log_ok = True
    except Exception as e:
        log_txt = f"setLogPath 抛异常 {type(e).__name__}: {e}"
        log_ok = False
    print(f"[日志目录] {log_txt}", flush=True)
    record(results, "setLogPath 设置受控日志目录", log_ok,
           "setLogPath(True, dir) 无异常", log_txt)

    # 边界入参清单：(显示名, 实际 key, 说明, 调用)
    cases = [
        ("setParam 空串 key", "", "setParam('', 'ON')",
         lambda: ctrl.setParam("", "ON")),
        ("setParam None key", None, "setParam(None, 'ON')",
         lambda: ctrl.setParam(None, "ON")),
        ("getParam 空串 key", "", "getParam('')",
         lambda: ctrl.getParam("")),
        ("getParam None key", None, "getParam(None)",
         lambda: ctrl.getParam(None)),
    ]

    print("\n[边界] 空串/None key 应被拒绝，不崩溃 ...", flush=True)
    for label, key, call_txt, fn in cases:
        try:
            r = fn()
            raised = False
        except Exception as e:
            r = f"抛异常 {type(e).__name__}: {e}"
            raised = True

        rejected = _is_rejected(r)
        print(f"[边界] {call_txt} -> {r!r}（{'抛出异常，进程存活' if raised else '未抛异常'}）", flush=True)
        record(results, f"{label}（{key!r}）被拒绝且不崩溃", rejected,
               "返回以 'Error'/'抛异常'/'<' 开头（被拒绝），不返回 'OK'",
               f"{call_txt} -> {r!r}")

    # 清理
    ctrl.terminate()

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    all_pass = True
    n_pass = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            n_pass += 1
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
        if status == "FAIL":
            all_pass = False

    if not all_pass:
        verdict = "FAIL"
    elif n_pass == 0:
        verdict = "SKIP"
    else:
        verdict = "PASS"
    print(f"\n[提示] 本次日志落盘目录: {log_dir}", flush=True)
    print("\n结论: " + verdict, flush=True)


if __name__ == "__main__":
    main()
