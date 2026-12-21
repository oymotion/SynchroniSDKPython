# -*- coding: utf-8 -*-
"""MULTI-BND-001：multiStart/multiStop 空集合/None/单台/非法参数。

对应用例：05_多设备同步.md -> MULTI-BND-001
可自动化：auto

流程：
  1) controller 级（无需设备，一定执行）：multiStartDataNotification([])、
     multiStartDataNotification(None)、multiStopDataNotification([])、
     multiStopDataNotification(None)，校验被拒绝/空操作且不崩溃、不误起流
  2) scan -> 匹配 ≥1 台目标设备 -> requireSensor -> connect -> 到达 Ready -> init 第一台
  3) multiStartDataNotification([s], timeout=0)，校验不崩溃且返回列表（记录实际是否起流）
  4) 非法参数：timeout=-1、maxDelayDispersionMs=-1、maxAttempts=0、maxAttempts=-1，
     校验被拒绝（抛异常）或按文档语义处理且不崩溃
  5) multiStopDataNotification([s]) 收尾

说明：
  空/None 入参在 SDK 1.5.0 的 Python 层对 None 直接抛 ValueError
  （"sensors must not be None"）；空列表会下推到原生层，若原生不回回调，
  同步封装会等内部超时（max(timeout,60)+10 秒）后返回 []。两者都属"被拒绝/空操作"，
  不是脚本卡死，故本用例只断言"不崩溃、不误起流"，不断言返回的具体形态。
  单台部分需要 1 台已连接并 init 的设备；不足 1 台时该部分记 SKIP，不判 FAIL。

前置条件：
  - 主机(电脑)：蓝牙已开启（仅单台/非法参数部分需要；空/None 部分无需设备）
  - 待测设备：≥1 台设备上电、在范围内
"""

import os
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record
from multi_common import (
    scan_and_match_all, connect_and_init_all, disconnect_all,
)

# 需要 1 台设备的测试项名称（设备不足/前置不满足时统一记 SKIP，便于汇总逐条可见）
DEVICE_ITEMS = [
    "单台 multiStartDataNotification([s], timeout=0) 不崩溃且返回列表",
    "非法 timeout=-1 被拒绝或按文档语义处理且不崩溃",
    "非法 maxDelayDispersionMs=-1 被拒绝或按文档语义处理且不崩溃",
    "非法 maxAttempts=0 被拒绝或按文档语义处理且不崩溃",
    "非法 maxAttempts=-1 被拒绝或按文档语义处理且不崩溃",
    "单台 multiStopDataNotification([s]) 收尾不崩溃",
]


def _rejected_or_empty(ret):
    """空/None 入参的返回值是否属"被拒绝或空操作"。

    可接受形态：None / False / 空列表 / 空 dict / 列表内没有任何 ok=True 成员。
    """
    if ret is None or ret is False:
        return True
    if isinstance(ret, (list, dict, tuple, set)) and len(ret) == 0:
        return True
    if isinstance(ret, list):
        return all(not (isinstance(x, dict) and x.get("ok") is True) for x in ret)
    return False


def _accepted(ret):
    """非法参数调用的返回形态是否可接受（被拒绝或按文档语义处理）。

    可接受：抛异常（调用方单独处理）/ None / list / dict / bool。
    """
    return ret is None or isinstance(ret, (list, dict, bool))


def _record_skips(results, reason):
    """把需要设备的测试项统一记为 SKIP。"""
    for name in DEVICE_ITEMS:
        record(results, name, None, "前置条件满足后执行", reason)
        print(f"[SKIP] {name}（{reason}）", flush=True)


def _print_summary(results):
    """打印三态汇总（PASS/FAIL/SKIP），返回结论字符串。"""
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    has_fail = False
    has_pass = False
    for rname, status, expect, actual in results:
        if status == "PASS":
            has_pass = True
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            has_fail = True
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
    conclusion = "FAIL" if has_fail else ("PASS" if has_pass else "SKIP")
    print("\n结论: " + conclusion, flush=True)
    return conclusion


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("MULTI-BND-001 multiStart/multiStop 空集合/None/单台/非法参数", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)
    print(f"[本轮目标设备] {common.TARGET_IDENTITIES}", flush=True)

    results = []

    # ---- 阶段 1：controller 级空/None 入参容错（无需设备，一定执行）----
    print("\n[阶段1] controller 级空/None 入参容错（无需设备）", flush=True)
    empty_cases = [
        ("multiStartDataNotification([])", lambda: ctrl.multiStartDataNotification([])),
        ("multiStartDataNotification(None)", lambda: ctrl.multiStartDataNotification(None)),
        ("multiStopDataNotification([])", lambda: ctrl.multiStopDataNotification([])),
        ("multiStopDataNotification(None)", lambda: ctrl.multiStopDataNotification(None)),
    ]
    for label, call in empty_cases:
        err = None
        t0 = time.time()
        try:
            ret = call()
        except Exception as e:
            ret = None
            err = f"抛异常 {type(e).__name__}: {e}"
        elapsed = time.time() - t0
        actual = (err if err is not None else f"返回 {ret!r}") + f"（耗时 {elapsed:.1f}s）"
        print(f"[{label}] {actual}", flush=True)
        ok = (err is not None) or _rejected_or_empty(ret)
        record(results, f"{label} 被拒绝/空操作且不崩溃", ok,
               "返回空列表/False/抛异常，不误起流", actual)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启（单台/非法参数部分需要）", flush=True)
    print("  - 待测设备：≥1 台设备上电、在范围内", flush=True)

    print("\n[配置检查]", flush=True)
    print(f"  TARGET_IDENTITY = {config.TARGET_IDENTITY}", flush=True)
    print(f"  目标设备: {len(common.TARGET_IDENTITIES)} 台", flush=True)
    for tid in common.TARGET_IDENTITIES:
        cfg = common._find_config(tid)
        if cfg:
            print(f"    - identity={tid}, name_prefix={cfg.get('name_prefix','?')}, mac={cfg.get('mac','') or '(auto)'}", flush=True)
    print("\n  请确认:", flush=True)
    print("  1. config.py 中 TARGET_IDENTITY 已正确配置", flush=True)
    print("  2. 目标设备已【开机】且在范围内", flush=True)

    input("\n>>> [人工操作] 确认以上无误后，按回车继续 ...")

    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        _record_skips(results, "电脑蓝牙未开启，跳过")
        ctrl.terminate()
        _print_summary(results)
        return

    # ---- 阶段 2：扫描并连接第一台设备 ----
    print(f"\n[扫描] 目标 identity: {common.TARGET_IDENTITIES}", flush=True)
    matched, devices = scan_and_match_all(ctrl, scan_ms=config.SCAN_TIMEOUT_MS, required=1)
    print(f"[匹配] 目标设备数: {len(common.TARGET_IDENTITIES)}, 匹配到: {len(matched)}", flush=True)
    if len(matched) < 1:
        print("[跳过] 未匹配到目标设备，单台/非法参数部分无法执行", flush=True)
        _record_skips(results, "需至少 1 台设备，跳过")
        ctrl.terminate()
        _print_summary(results)
        return

    sensors = connect_and_init_all(ctrl, matched[:1], results)
    if not sensors:
        print("[跳过] 首台设备连接/初始化失败，单台/非法参数部分无法执行", flush=True)
        _record_skips(results, "首台设备连接/初始化失败，跳过")
        ctrl.terminate()
        _print_summary(results)
        return

    s = sensors[0]
    tid = matched[0][0]

    # ---- multiStart 单台 ----
    print(f"\n[单台] multiStartDataNotification([{tid}], timeout=0) ...", flush=True)
    err = None
    try:
        ret = ctrl.multiStartDataNotification([s], timeout=0)
    except Exception as e:
        ret = None
        err = f"抛异常 {type(e).__name__}: {e}"
    if err is not None:
        actual = err
    else:
        actual = f"返回 {ret!r}，isDataTransfering={s.isDataTransfering}"
    print(f"[单台] {actual}", flush=True)
    # 单台属正常用法：要求不抛异常且返回列表；是否真的起流只记录实际，不断言
    record(results, "单台 multiStartDataNotification([s], timeout=0) 不崩溃且返回列表",
           (err is None and isinstance(ret, list)),
           "无异常且返回 list（起流与否记录实际）", actual)

    # ---- 非法参数 ----
    illegal_cases = [
        ("timeout=-1", {"timeout": -1}),
        ("maxDelayDispersionMs=-1", {"maxDelayDispersionMs": -1}),
        ("maxAttempts=0", {"maxAttempts": 0}),
        ("maxAttempts=-1", {"maxAttempts": -1}),
    ]
    for label, kwargs in illegal_cases:
        print(f"\n[非法参数] multiStartDataNotification([{tid}], **{kwargs}) ...", flush=True)
        err = None
        t0 = time.time()
        try:
            ret = ctrl.multiStartDataNotification([s], **kwargs)
        except Exception as e:
            ret = None
            err = f"抛异常 {type(e).__name__}: {e}"
        elapsed = time.time() - t0
        actual = (err if err is not None else f"返回 {ret!r}") + \
                 f"（耗时 {elapsed:.1f}s，isDataTransfering={s.isDataTransfering}）"
        print(f"[非法参数] {actual}", flush=True)
        record(results, f"非法 {label} 被拒绝或按文档语义处理且不崩溃",
               (err is not None) or _accepted(ret),
               "抛异常（被拒绝）或返回 list/dict，进程不崩溃", actual)

    # ---- multiStop 收尾 ----
    print(f"\n[收尾] multiStopDataNotification([{tid}]) ...", flush=True)
    err = None
    try:
        sret = ctrl.multiStopDataNotification([s])
    except Exception as e:
        sret = None
        err = f"抛异常 {type(e).__name__}: {e}"
    actual = (err if err is not None else f"返回 {sret!r}") + \
             f"（isDataTransfering={s.isDataTransfering}）"
    print(f"[收尾] {actual}", flush=True)
    record(results, "单台 multiStopDataNotification([s]) 收尾不崩溃",
           (err is not None) or isinstance(sret, (list, dict)),
           "抛异常（被拒绝）或返回 list/dict，进程不崩溃", actual)

    # ---- 清理 ----
    try:
        s.stopDataNotification()
    except Exception as e:
        print(f"[清理] stopDataNotification 抛异常 {type(e).__name__}: {e}", flush=True)
    disconnect_all(sensors)
    try:
        ctrl.setDebugEnabled(False)
    except Exception:
        pass
    ctrl.terminate()

    _print_summary(results)


if __name__ == "__main__":
    main()
