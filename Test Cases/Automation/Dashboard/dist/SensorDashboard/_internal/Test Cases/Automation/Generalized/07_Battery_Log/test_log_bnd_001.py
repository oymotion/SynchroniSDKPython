# -*- coding: utf-8 -*-
"""LOG-BND-001：setLogPath/log 空串/None 入参。

对应用例：07_电量日志调试.md -> LOG-BND-001
可自动化：auto（无需设备，仅 controller 级测试）

流程：
  1) 先 setLogPath(True, tempfile.mkdtemp(...)) 建立合法日志目录，并 setDebugEnabled(True)
  2) 逐项 try/except 调用边界入参：
     - setLogPath(True, "")
     - setLogPath(True, None)
     - ctrl.log(None, "I")
     - ctrl.log("", "I")
     - ctrl.log("level-test", "Z")（非法等级）
  3) 判定：不崩溃、不抛异常（被拒绝或被忽略）= PASS；抛异常 = FAIL
  4) 非法等级后查找 level-test 落盘行，记录等级是否回退默认值（informational，不判失败）
  5) 恢复 setLogPath(True, 合法目录) 并写一条正常日志，确认日志功能仍可用（PASS/FAIL）

说明：
  本用例只测 controller 级日志接口的入参容错，不涉及设备连接。
  注意 SDK 的 setLogPath 是包装：path 为假值（""/None）时退化为 setParam("LOG_PATH","True")，
  即"忽略路径、开启默认目录日志"，因此这三类入参多为"被忽略"而非"被拒绝"；
  只要不崩溃/不抛异常即算通过，实际行为已逐项打印。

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

FLUSH_WAIT_SECONDS = 1.0  # 等待日志落盘（秒）
LEVEL_TAG = "level-test"  # 非法等级测试用的消息标记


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


def _grep_in_logs(log_dir, needle, max_hits=5):
    """在各 .log/.txt 中查找包含 needle 的行，返回 [(文件名, 行内容)]。"""
    hits = []
    for fn, fp in _list_log_files(log_dir).items():
        try:
            with open(fp, "r", encoding="utf-8", errors="ignore") as f:
                for line in f:
                    if needle in line:
                        hits.append((fn, line.strip()))
                        if len(hits) >= max_hits:
                            return hits
        except OSError:
            continue
    return hits


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("LOG-BND-001 setLogPath/log 空串/None 入参", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 无特殊前置条件（无需设备，仅 controller 级测试）", flush=True)

    results = []

    # ---- 建立合法日志目录 ----
    log_dir = tempfile.mkdtemp(prefix="sdklog_bnd_")
    print(f"\n[日志目录] 使用受控目录 {log_dir}", flush=True)
    try:
        ctrl.setLogPath(True, log_dir)
        log_ok = True
        log_txt = f"setLogPath(True, {log_dir}) 无异常"
    except Exception as e:
        log_ok = False
        log_txt = f"setLogPath 抛异常 {type(e).__name__}: {e}"
    print(f"[日志目录] {log_txt}", flush=True)
    record(results, "setLogPath 设置受控日志目录", log_ok,
           "setLogPath(True, dir) 无异常", log_txt)

    if not log_ok:
        print("[FAIL] 无法设置日志目录，终止测试", flush=True)
        ctrl.terminate()
        print("\n结论: FAIL", flush=True)
        return

    # 开启 debug 日志，保证后续 log() 调用有落盘可观察
    try:
        ctrl.setDebugEnabled(True)
        dbg_txt = "setDebugEnabled(True) 无异常"
        dbg_ok = True
    except Exception as e:
        dbg_txt = f"setDebugEnabled(True) 抛异常 {type(e).__name__}: {e}"
        dbg_ok = False
    print(f"[日志目录] {dbg_txt}", flush=True)
    record(results, "setDebugEnabled(True) 开启日志", dbg_ok,
           "setDebugEnabled(True) 无异常", dbg_txt)

    # ---- 边界 1/2：setLogPath 空串 / None 路径 ----
    print("\n[边界] setLogPath 空串/None 路径 ...", flush=True)
    path_cases = [
        ("setLogPath 空串路径", "setLogPath(True, '')", lambda: ctrl.setLogPath(True, "")),
        ("setLogPath None 路径", "setLogPath(True, None)", lambda: ctrl.setLogPath(True, None)),
    ]
    for label, call_txt, fn in path_cases:
        try:
            fn()
            r = "返回正常（未抛异常）"
            raised = False
        except Exception as e:
            r = f"抛异常 {type(e).__name__}: {e}"
            raised = True
        print(f"[边界] {call_txt} -> {r}（{'抛出异常' if raised else '未抛异常'}）", flush=True)
        record(results, f"{label} 被拒绝或忽略且不崩溃", not raised,
               "不崩溃、不抛异常（被拒绝或被忽略）",
               f"{call_txt} -> {r}")

    # 空/None 路径会把 LOG_PATH 退化为默认目录，这里恢复到受控目录再测 log()
    try:
        ctrl.setLogPath(True, log_dir)
        print(f"[恢复] 重新 setLogPath(True, {log_dir})", flush=True)
    except Exception as e:
        print(f"[恢复] setLogPath 抛异常 {type(e).__name__}: {e}", flush=True)

    # ---- 边界 3/4：log 消息空串 / None ----
    print("\n[边界] log 空串/None 消息 ...", flush=True)
    msg_cases = [
        ("log 空串消息", "log('', 'I')", lambda: ctrl.log("", "I")),
        ("log None 消息", "log(None, 'I')", lambda: ctrl.log(None, "I")),
    ]
    for label, call_txt, fn in msg_cases:
        try:
            fn()
            r = "返回正常（未抛异常）"
            raised = False
        except Exception as e:
            r = f"抛异常 {type(e).__name__}: {e}"
            raised = True
        print(f"[边界] {call_txt} -> {r}（{'抛出异常' if raised else '未抛异常'}）", flush=True)
        record(results, f"{label} 被拒绝或忽略且不崩溃", not raised,
               "不崩溃、不抛异常（被拒绝或被忽略）",
               f"{call_txt} -> {r}")

    # ---- 边界 5：log 非法等级 ----
    print("\n[边界] log 非法等级 'Z' ...", flush=True)
    try:
        ctrl.log(LEVEL_TAG, "Z")
        r = "返回正常（未抛异常）"
        raised = False
    except Exception as e:
        r = f"抛异常 {type(e).__name__}: {e}"
        raised = True
    print(f"[边界] log({LEVEL_TAG!r}, 'Z') -> {r}（{'抛出异常' if raised else '未抛异常'}）", flush=True)
    record(results, "log 非法等级 'Z' 不崩溃", not raised,
           "不崩溃、不抛异常（非法等级被忽略或回退默认等级）",
           f"log({LEVEL_TAG!r}, 'Z') -> {r}")

    # 非法等级落盘情况（informational，不判失败）
    time.sleep(FLUSH_WAIT_SECONDS)
    hits = _grep_in_logs(log_dir, LEVEL_TAG)
    for fn, line in hits:
        print(f"[等级回退] {fn}: {line}", flush=True)
    if hits:
        record(results, "非法等级 'Z' 后日志等级（informational）", None,
               "非法等级回退默认等级（不回退也算合法，仅记录）",
               f"受控目录中找到 {len(hits)} 条 level-test 记录，见上方原文")
    else:
        record(results, "非法等级 'Z' 后日志等级（informational）", None,
               "非法等级回退默认等级（不回退也算合法，仅记录）",
               f"受控目录中未找到 level-test 记录（可能被丢弃或写到默认目录），"
               f"目录文件: {list(_list_log_files(log_dir).keys())}")

    # ---- 恢复：合法目录仍可写日志 ----
    print("\n[恢复] 重新指向合法目录并写一条正常日志 ...", flush=True)
    try:
        ctrl.setLogPath(True, log_dir)
        ctrl.log("LOG-BND-001 恢复后正常写入测试", "I")
        time.sleep(FLUSH_WAIT_SECONDS)
        restore_size = _get_total_size(_list_log_files(log_dir))
        restore_ok = restore_size > 0
        restore_txt = (f"setLogPath(True, {log_dir}) 无异常，"
                       f"写日志后目录日志总大小={restore_size} bytes，"
                       f"文件={list(_list_log_files(log_dir).keys())}")
    except Exception as e:
        restore_ok = False
        restore_txt = f"恢复合法目录/写日志抛异常 {type(e).__name__}: {e}"
    print(f"[恢复] {restore_txt}", flush=True)
    record(results, "恢复合法目录后日志仍可用", restore_ok,
           "setLogPath(True, 合法目录) 无异常且日志仍有内容（大小 > 0）",
           restore_txt)

    # 清理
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
    print(f"\n[提示] 本次日志落盘目录: {log_dir}", flush=True)
    print("\n结论: " + verdict, flush=True)


if __name__ == "__main__":
    main()
