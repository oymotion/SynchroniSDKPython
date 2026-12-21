# -*- coding: utf-8 -*-
"""CTRL-BND-002：getSensor/requireSensor 空串/None/非法对象。

对应用例：01_控制器与扫描.md -> CTRL-BND-002
可自动化：auto（无需待测设备，仅验证空/None/非法入参的逆向处理）

说明：
  逐个调用 getSensor / requireSensor 传入空串、None、错误类型对象，
  严格按用例预期「均返回 None，不崩溃、不抛异常」判定：
    - 返回 None 且不抛异常 = PASS
    - 返回非 None 或抛异常   = FAIL（打印实际返回值 / 异常类型与信息）
  每个入参都在同一个进程内用 try/except 捕获异常；本组接口是纯参数校验路径，
  不涉及 C 扩展的阻塞调用，单进程即可覆盖。

流程：
  1) getSensor("")
  2) getSensor(None)
  3) requireSensor(None)
  4) requireSensor(object())
  5) requireSensor("not-a-device")

前置条件：无
"""

import os
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record


def _call(fn):
    """执行一次调用，返回 (返回值, 异常文本)；不抛异常时异常文本为 None。"""
    try:
        return fn(), None
    except Exception as e:
        return None, f"{type(e).__name__}: {e}"


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("CTRL-BND-002 getSensor/requireSensor 空串/None/非法对象", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)
    print("本用例无需待测设备；预期所有入参均返回 None，不崩溃、不抛异常。", flush=True)

    results = []

    cases = [
        ('SensorController.getSensor("")', lambda: ctrl.getSensor("")),
        ('SensorController.getSensor(None)', lambda: ctrl.getSensor(None)),
        ('SensorController.requireSensor(None)', lambda: ctrl.requireSensor(None)),
        ('SensorController.requireSensor(object())', lambda: ctrl.requireSensor(object())),
        ('SensorController.requireSensor("not-a-device")', lambda: ctrl.requireSensor("not-a-device")),
    ]

    for label, fn in cases:
        ret, err = _call(fn)
        if err is not None:
            print(f"\n[{label}] -> 抛异常 {err}", flush=True)
            record(results, f"{label} 返回 None 且不抛异常", False,
                   "返回 None 且不抛异常", f"抛异常 {err}")
            continue

        if ret is None:
            print(f"\n[{label}] -> 返回 None", flush=True)
        else:
            print(f"\n[{label}] -> 返回 {type(ret).__name__}（{ret!r}）", flush=True)
        record(results, f"{label} 返回 None 且不抛异常", ret is None,
               "返回 None 且不抛异常", f"返回 {ret!r}")

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    all_pass = True
    for name, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {name}（实际: {actual}）", flush=True)
        else:
            print(f"  [FAIL] {name}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
        if status != "PASS":
            all_pass = False

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
