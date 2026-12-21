# -*- coding: utf-8 -*-
"""CTRL-ROB-002：startScan/stopScan/scan 重复调用幂等。

对应用例：01_控制器与扫描.md -> CTRL-ROB-002
可自动化：auto（无需待测设备，仅验证扫描相关接口重复调用的幂等性）

说明：
  已扫描态再次 startScan、已停止态再次 stopScan、连续两次 scan，
  验证无死锁、无异常、状态不倒退、最终 isScanning==False。
  startScan/stopScan/scan 都是 C 扩展实现，死锁（内部锁）会让脚本卡住、
  try/except 无法捕获，故整套重复调用放在【独立子进程】执行，主进程以 timeout 判定死锁。

流程（子进程内）：
  1) startScan(3000) -> 记录返回值与 isScanning（S1_RET / S1_SCANNING）
  2) 已扫描态再次 startScan(3000) -> 记录返回值与 isScanning（S2_RET / S2_SCANNING）
  3) stopScan() -> 记录返回值与 isScanning（P1_RET / P1_SCANNING）
  4) 已停止态再次 stopScan() -> 记录返回值与 isScanning（P2_RET / P2_SCANNING）
  5) 连续两次 scan(3000) -> 记录结果条数（SC1_COUNT / SC2_COUNT）
  6) 记录最终 isScanning（FINAL_SCANNING）与异常数/异常列表（ERRS / ERRLIST）

判定：
  - 子进程 returncode==0（不崩溃、不超时）
  - 无异常
  - 两次 startScan 后 isScanning==True
  - 两次 stopScan 后 isScanning==False
  - 两次 scan 均不抛异常（返回值/条数只记录，不强判）
  - 最终 isScanning==False

前置条件：无（不连接任何设备；电脑蓝牙开启与否都只记录，不影响幂等判定）
"""

import os
import subprocess
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from common import record

PERIOD_MS = 3000      # startScan 周期／scan 时长（毫秒），对应用例 startScan(3000)
TIMEOUT = 60          # 死锁判定超时（秒）

# 子进程探针：依次重复调用 startScan/stopScan/scan，逐项输出返回值与 isScanning。
# 每个调用都包在 call() 里，异常只记录到 errs（子进程仍以 returncode==0 正常退出）。
PROBE = (
    "import time\n"
    "from sensor import SensorControllerInstance as c\n"
    "errs = []\n"
    "def mark(k, v):\n"
    "    print(k + '=' + repr(v), flush=True)\n"
    "def call(key, fn):\n"
    "    try:\n"
    "        return fn()\n"
    "    except Exception as e:\n"
    "        errs.append(key + ':' + type(e).__name__ + ':' + str(e))\n"
    "        return None\n"
    "mark('S1_RET', call('start1', lambda: c.startScan(%d)))\n"
    "mark('S1_SCANNING', c.isScanning)\n"
    "mark('S2_RET', call('start2', lambda: c.startScan(%d)))\n"
    "mark('S2_SCANNING', c.isScanning)\n"
    "mark('P1_RET', call('stop1', lambda: c.stopScan()))\n"
    "mark('P1_SCANNING', c.isScanning)\n"
    "mark('P2_RET', call('stop2', lambda: c.stopScan()))\n"
    "mark('P2_SCANNING', c.isScanning)\n"
    "time.sleep(0.5)\n"
    "r1 = call('scan1', lambda: c.scan(%d))\n"
    "mark('SC1_COUNT', len(r1) if isinstance(r1, list) else None)\n"
    "r2 = call('scan2', lambda: c.scan(%d))\n"
    "mark('SC2_COUNT', len(r2) if isinstance(r2, list) else None)\n"
    "mark('FINAL_SCANNING', c.isScanning)\n"
    "mark('ERRS', len(errs))\n"
    "mark('ERRLIST', errs)\n"
) % (PERIOD_MS, PERIOD_MS, PERIOD_MS, PERIOD_MS)


def _parse_key(out, key):
    """从探针输出里解析 KEY=value 的 value 字符串，找不到返回 None。"""
    for line in out.splitlines():
        line = line.strip()
        if line.startswith(key + '='):
            return line[len(key) + 1:]
    return None


def _parse_bool(text):
    """把探针输出的 True/False 文本转成 bool；无法识别返回 None。"""
    if text == 'True':
        return True
    if text == 'False':
        return False
    return None


def _parse_int(text):
    """把探针输出的整数文本转成 int；无法识别返回 None。"""
    if text is not None and text.lstrip('-').isdigit():
        return int(text)
    return None


def main():
    print("=" * 60, flush=True)
    print("CTRL-ROB-002 startScan/stopScan/scan 重复调用幂等", flush=True)
    print("=" * 60, flush=True)
    print(f"startScan 周期 = {PERIOD_MS}ms，scan 时长 = {PERIOD_MS}ms，死锁超时 = {TIMEOUT}s", flush=True)
    print("本用例无需待测设备；重复调用在独立子进程执行，主进程判定死锁。", flush=True)

    results = []

    # 在子进程执行重复调用
    print("\n[执行] 子进程依次执行 start/start/stop/stop/scan/scan ...", flush=True)
    try:
        r = subprocess.run([sys.executable, '-c', PROBE],
                           capture_output=True, text=True, encoding="utf-8", errors="replace", env=dict(os.environ, PYTHONIOENCODING="utf-8"), timeout=TIMEOUT)
        rc = r.returncode
        out = r.stdout or ''
        err = r.stderr or ''
    except subprocess.TimeoutExpired:
        print(f"[执行] 子进程在 {TIMEOUT}s 内未完成（疑似死锁）", flush=True)
        record(results, "重复调用无死锁", False,
               f"在 {TIMEOUT}s 内完成", f"子进程超时（疑似死锁）")
        print("\n结论: FAIL", flush=True)
        return
    except Exception as e:
        print(f"[执行] 子进程启动异常 {type(e).__name__}: {e}", flush=True)
        record(results, "重复调用不崩溃", False, "子进程正常启动", f"启动异常 {type(e).__name__}: {e}")
        print("\n结论: FAIL", flush=True)
        return

    # 检查1：不崩溃
    print(f"[检查1] 子进程 returncode = {rc}", flush=True)
    record(results, "重复调用不崩溃", rc == 0,
           "子进程 returncode==0", f"returncode={rc}" + (f" stderr={err[:200]}" if err else ""))

    if rc != 0:
        print("\n结论: FAIL", flush=True)
        return

    # 解析输出
    s1_ret = _parse_key(out, 'S1_RET')
    s1_scanning_raw = _parse_key(out, 'S1_SCANNING')
    s2_ret = _parse_key(out, 'S2_RET')
    s2_scanning_raw = _parse_key(out, 'S2_SCANNING')
    p1_ret = _parse_key(out, 'P1_RET')
    p1_scanning_raw = _parse_key(out, 'P1_SCANNING')
    p2_ret = _parse_key(out, 'P2_RET')
    p2_scanning_raw = _parse_key(out, 'P2_SCANNING')
    sc1_raw = _parse_key(out, 'SC1_COUNT')
    sc2_raw = _parse_key(out, 'SC2_COUNT')
    final_scanning_raw = _parse_key(out, 'FINAL_SCANNING')
    errs_raw = _parse_key(out, 'ERRS')
    errlist_raw = _parse_key(out, 'ERRLIST')

    s1_scanning = _parse_bool(s1_scanning_raw)
    s2_scanning = _parse_bool(s2_scanning_raw)
    p1_scanning = _parse_bool(p1_scanning_raw)
    p2_scanning = _parse_bool(p2_scanning_raw)
    final_scanning = _parse_bool(final_scanning_raw)
    n_errs = _parse_int(errs_raw)
    sc1_count = _parse_int(sc1_raw)
    sc2_count = _parse_int(sc2_raw)

    print(f"[结果] 首次 startScan -> {s1_ret}，isScanning={s1_scanning_raw}", flush=True)
    print(f"[结果] 再次 startScan -> {s2_ret}，isScanning={s2_scanning_raw}", flush=True)
    print(f"[结果] 首次 stopScan  -> {p1_ret}，isScanning={p1_scanning_raw}", flush=True)
    print(f"[结果] 再次 stopScan  -> {p2_ret}，isScanning={p2_scanning_raw}", flush=True)
    print(f"[结果] scan#1 条数 = {sc1_raw}，scan#2 条数 = {sc2_raw}", flush=True)
    print(f"[结果] 最终 isScanning = {final_scanning_raw}", flush=True)
    print(f"[结果] 异常数 = {n_errs}，异常列表 = {errlist_raw}", flush=True)

    # 检查2：无异常
    if n_errs is None:
        record(results, "重复调用无异常", False,
               "异常数为 0", f"无法解析异常数 out={out!r}")
    else:
        record(results, "重复调用无异常", n_errs == 0,
               "异常数为 0", f"异常数 {n_errs}: {errlist_raw}")

    # 检查3：两次 startScan 后 isScanning==True（状态不倒退）
    start_ok = (s1_scanning is True and s2_scanning is True)
    record(results, "两次 startScan 后 isScanning==True", start_ok,
           "首次 startScan 后 isScanning==True 且再次 startScan 后仍为 True",
           f"首次={s1_scanning_raw} 再次={s2_scanning_raw}（返回值 {s1_ret}/{s2_ret}）")

    # 检查4：两次 stopScan 后 isScanning==False
    stop_ok = (p1_scanning is False and p2_scanning is False)
    record(results, "两次 stopScan 后 isScanning==False", stop_ok,
           "首次 stopScan 后 isScanning==False 且再次 stopScan 后仍为 False",
           f"首次={p1_scanning_raw} 再次={p2_scanning_raw}（返回值 {p1_ret}/{p2_ret}）")

    # 检查5：两次 scan 均不抛异常（返回值/条数只记录，不强判）
    scan_ok = (sc1_count is not None and sc2_count is not None)
    record(results, "连续两次 scan 均不抛异常", scan_ok,
           "scan 正常返回列表（条数不判定）",
           f"scan#1 条数={sc1_raw}，scan#2 条数={sc2_raw}")

    # 检查6：最终 isScanning==False
    record(results, "最终 SensorController.isScanning==False", final_scanning is False,
           "SensorController.isScanning == False", f"isScanning == {final_scanning_raw}")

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


if __name__ == "__main__":
    main()
