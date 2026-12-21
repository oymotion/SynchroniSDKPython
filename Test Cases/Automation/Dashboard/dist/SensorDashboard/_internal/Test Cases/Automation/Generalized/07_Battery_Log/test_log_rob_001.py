# -*- coding: utf-8 -*-
"""LOG-ROB-001：setDebugEnabled/setLogPath 重复调用幂等。

对应用例：07_电量日志调试.md -> LOG-ROB-001
可自动化：auto（无需设备，仅 controller 级测试）

流程（两个临时目录 dirA / dirB）：
  1) setLogPath(True, dirA) 连续两次：都不抛异常，且 dirA 出现日志文件
  2) setDebugEnabled(True) 连续两次：不抛异常；主动 getParam 产生日志，dirA 日志总大小增长
  3) setDebugEnabled(False) 连续两次：不抛异常；按"刹车 2s + 观察 5s"分别取大小，
     观察期增量 <= 0（真的停写）
  4) setDebugEnabled(True) 连续两次：不抛异常，日志恢复增长
  5) setLogPath(True, dirB) 连续两次：不抛异常，新日志写入 dirB
  6) 清理：setDebugEnabled(False) + terminate

说明：
  本用例只测 controller 级日志开关的重复调用幂等性，不涉及设备连接。
  "刹车 + 观察"分离（见 AGENTS §9.3）：先等缓冲日志落盘，再用观察期增量判断是否真停写，
  避免把落盘尾流误判为"仍在写"。

前置条件：
  - 无特殊前置条件（无需设备）
"""

import os
import sys
import time
import tempfile

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match

DISABLE_BRAKE_SECONDS = 2.0    # setDebugEnabled(False) 后的刹车时间：等已缓冲日志落盘
DISABLE_OBSERVE_SECONDS = 5.0  # 观察窗口：判断日志是否真的停止增长
ENABLE_WAIT_SECONDS = 2.0      # 开启日志后等待落盘的时间


def _list_log_files(log_dir):
    """列出日志目录中所有 .log 和 .txt 文件，返回 {filename: fullpath}。"""
    if not log_dir or not os.path.isdir(log_dir):
        return {}
    out = {}
    try:
        for fn in os.listdir(log_dir):
            if fn.lower().endswith((".log", ".txt")):
                out[fn] = os.path.join(log_dir, fn)
    except OSError:
        pass
    return out


def _get_total_size(log_files):
    """返回日志文件总大小（字节）。"""
    total = 0
    for fp in log_files.values():
        try:
            total += os.path.getsize(fp)
        except OSError:
            pass
    return total


def _size_of(log_dir):
    """日志目录当前日志总大小（字节）。"""
    return _get_total_size(_list_log_files(log_dir))


def _dir_txt(log_dir):
    """目录状态文本：文件列表 + 总大小。"""
    files = _list_log_files(log_dir)
    return f"文件={sorted(files.keys())} 总大小={_get_total_size(files)} bytes"


def _call(fn):
    """执行一次调用，返回 (是否抛异常, 描述)。"""
    try:
        fn()
        return False, "未抛异常"
    except Exception as e:
        return True, f"抛异常 {type(e).__name__}: {e}"


def _produce_log(ctrl, rounds=3):
    """主动产生 controller 级日志（无需设备）。"""
    for _ in range(rounds):
        for key in ("BACK_END", "DEBUG_ENABLED", "LOG_PATH"):
            try:
                ctrl.getParam(key)
            except Exception:
                pass


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("LOG-ROB-001 setDebugEnabled/setLogPath 重复调用幂等", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 无特殊前置条件（无需设备，仅 controller 级测试）", flush=True)

    results = []

    dir_a = tempfile.mkdtemp(prefix="sdklog_rob_a_")
    dir_b = tempfile.mkdtemp(prefix="sdklog_rob_b_")
    print(f"\n[日志目录] dirA = {dir_a}", flush=True)
    print(f"[日志目录] dirB = {dir_b}", flush=True)

    # ---- ① setLogPath(True, dirA) 连续两次 ----
    print("\n[①] setLogPath(True, dirA) 连续两次 ...", flush=True)
    raise1, txt1 = _call(lambda: ctrl.setLogPath(True, dir_a))
    print(f"[①] 第 1 次 setLogPath(True, dirA) -> {txt1}", flush=True)
    raise2, txt2 = _call(lambda: ctrl.setLogPath(True, dir_a))
    print(f"[①] 第 2 次 setLogPath(True, dirA) -> {txt2}", flush=True)

    time.sleep(1.0)
    print(f"[①] dirA 状态: {_dir_txt(dir_a)}", flush=True)
    if not _list_log_files(dir_a):
        # 部分 SDK 版本要到开启 debug 后才落盘，这里补一次开启后再判定
        print("[①] 尚未出现日志文件，开启 debug 后再确认（不影响本步判定口径）", flush=True)
        _raise_dbg, dbg_txt = _call(lambda: ctrl.setDebugEnabled(True))
        print(f"[①] setDebugEnabled(True) -> {dbg_txt}", flush=True)
        time.sleep(ENABLE_WAIT_SECONDS)
        print(f"[①] dirA 状态（开启 debug 后）: {_dir_txt(dir_a)}", flush=True)

    dir_a_files = _list_log_files(dir_a)
    step1_ok = (not raise1) and (not raise2) and bool(dir_a_files)
    step1_txt = (f"两次调用均不抛异常={not raise1 and not raise2}；"
                 f"dirA {_dir_txt(dir_a)}")
    print(f"[①] {step1_txt}", flush=True)
    record(results, "setLogPath(True, dirA) 重复调用幂等", step1_ok,
           "两次调用均不抛异常，且 dirA 出现日志文件",
           step1_txt)

    # ---- ② setDebugEnabled(True) 连续两次，日志增长 ----
    print("\n[②] setDebugEnabled(True) 连续两次 ...", flush=True)
    raise1, txt1 = _call(lambda: ctrl.setDebugEnabled(True))
    print(f"[②] 第 1 次 setDebugEnabled(True) -> {txt1}", flush=True)
    raise2, txt2 = _call(lambda: ctrl.setDebugEnabled(True))
    print(f"[②] 第 2 次 setDebugEnabled(True) -> {txt2}", flush=True)

    size_before_enable = _size_of(dir_a)
    _produce_log(ctrl)
    time.sleep(ENABLE_WAIT_SECONDS)
    size_after_enable = _size_of(dir_a)
    growth_enable = size_after_enable - size_before_enable
    print(f"[②] dirA 大小: {size_before_enable} -> {size_after_enable} bytes"
          f"（增长 {growth_enable}）", flush=True)
    print(f"[②] dirA 状态: {_dir_txt(dir_a)}", flush=True)

    step2_ok = (not raise1) and (not raise2) and (growth_enable > 0)
    step2_txt = (f"两次调用均不抛异常={not raise1 and not raise2}；"
                 f"日志大小 {size_before_enable} -> {size_after_enable} bytes（增长 {growth_enable}）")
    print(f"[②] {step2_txt}", flush=True)
    record(results, "setDebugEnabled(True) 重复调用幂等且日志增长", step2_ok,
           "两次调用均不抛异常，且主动产生日志后 dirA 日志总大小增长",
           step2_txt)

    # ---- ③ setDebugEnabled(False) 连续两次，刹车 + 观察 ----
    print("\n[③] setDebugEnabled(False) 连续两次 ...", flush=True)
    raise1, txt1 = _call(lambda: ctrl.setDebugEnabled(False))
    print(f"[③] 第 1 次 setDebugEnabled(False) -> {txt1}", flush=True)
    raise2, txt2 = _call(lambda: ctrl.setDebugEnabled(False))
    print(f"[③] 第 2 次 setDebugEnabled(False) -> {txt2}", flush=True)

    time.sleep(DISABLE_BRAKE_SECONDS)
    size_after_brake = _size_of(dir_a)
    print(f"[③] 刹车 {DISABLE_BRAKE_SECONDS}s 后 dirA 总大小: {size_after_brake} bytes", flush=True)

    time.sleep(DISABLE_OBSERVE_SECONDS)
    size_after_observe = _size_of(dir_a)
    print(f"[③] 观察 {DISABLE_OBSERVE_SECONDS}s 后 dirA 总大小: {size_after_observe} bytes", flush=True)

    growth_disable = size_after_observe - size_after_brake
    no_growth = (growth_disable <= 0)
    step3_ok = (not raise1) and (not raise2) and no_growth
    step3_txt = (f"两次调用均不抛异常={not raise1 and not raise2}；"
                 f"刹车后={size_after_brake} 观察后={size_after_observe}"
                 f"（观察期增长 {growth_disable} bytes）")
    print(f"[③] {step3_txt}", flush=True)
    record(results, "setDebugEnabled(False) 重复调用幂等且日志停止增长", step3_ok,
           "两次调用均不抛异常，且刹车后观察窗口内日志大小不增长（增量 <= 0）",
           step3_txt)

    # ---- ④ setDebugEnabled(True) 连续两次，日志恢复增长 ----
    print("\n[④] setDebugEnabled(True) 连续两次（恢复）...", flush=True)
    raise1, txt1 = _call(lambda: ctrl.setDebugEnabled(True))
    print(f"[④] 第 1 次 setDebugEnabled(True) -> {txt1}", flush=True)
    raise2, txt2 = _call(lambda: ctrl.setDebugEnabled(True))
    print(f"[④] 第 2 次 setDebugEnabled(True) -> {txt2}", flush=True)

    size_before_resume = _size_of(dir_a)
    _produce_log(ctrl)
    time.sleep(ENABLE_WAIT_SECONDS)
    size_after_resume = _size_of(dir_a)
    growth_resume = size_after_resume - size_before_resume
    print(f"[④] dirA 大小: {size_before_resume} -> {size_after_resume} bytes"
          f"（增长 {growth_resume}）", flush=True)

    step4_ok = (not raise1) and (not raise2) and (growth_resume > 0)
    step4_txt = (f"两次调用均不抛异常={not raise1 and not raise2}；"
                 f"日志大小 {size_before_resume} -> {size_after_resume} bytes（增长 {growth_resume}）")
    print(f"[④] {step4_txt}", flush=True)
    record(results, "setDebugEnabled(True) 恢复后日志继续增长", step4_ok,
           "两次调用均不抛异常，且日志恢复增长",
           step4_txt)

    # ---- ⑤ setLogPath(True, dirB) 连续两次，写入 dirB ----
    print("\n[⑤] setLogPath(True, dirB) 连续两次 ...", flush=True)
    raise1, txt1 = _call(lambda: ctrl.setLogPath(True, dir_b))
    print(f"[⑤] 第 1 次 setLogPath(True, dirB) -> {txt1}", flush=True)
    raise2, txt2 = _call(lambda: ctrl.setLogPath(True, dir_b))
    print(f"[⑤] 第 2 次 setLogPath(True, dirB) -> {txt2}", flush=True)

    _produce_log(ctrl)
    time.sleep(ENABLE_WAIT_SECONDS)
    print(f"[⑤] dirB 状态: {_dir_txt(dir_b)}", flush=True)
    if not _list_log_files(dir_b):
        # 切换目录后可能需要一次显式开启/再次触发落盘
        _raise_dbg, dbg_txt = _call(lambda: ctrl.setDebugEnabled(True))
        print(f"[⑤] dirB 尚无日志，重新 setDebugEnabled(True) -> {dbg_txt}", flush=True)
        _produce_log(ctrl)
        time.sleep(ENABLE_WAIT_SECONDS)
        print(f"[⑤] dirB 状态（重新开启后）: {_dir_txt(dir_b)}", flush=True)

    dir_b_files = _list_log_files(dir_b)
    size_b = _get_total_size(dir_b_files)
    step5_ok = (not raise1) and (not raise2) and bool(dir_b_files) and size_b > 0
    step5_txt = (f"两次调用均不抛异常={not raise1 and not raise2}；"
                 f"dirB {_dir_txt(dir_b)}")
    print(f"[⑤] {step5_txt}", flush=True)
    record(results, "setLogPath 切换目录重复调用幂等且写入 dirB", step5_ok,
           "两次调用均不抛异常，且新日志写入 dirB（文件存在且大小 > 0）",
           step5_txt)

    # ---- 清理 ----
    print("\n[清理] setDebugEnabled(False) + terminate ...", flush=True)
    try:
        ctrl.setDebugEnabled(False)
    except Exception as e:
        print(f"[清理] setDebugEnabled(False) 抛异常 {type(e).__name__}: {e}", flush=True)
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
    print(f"\n[提示] 本次日志落盘目录: dirA={dir_a} dirB={dir_b}", flush=True)
    print("\n结论: " + verdict, flush=True)


if __name__ == "__main__":
    main()
