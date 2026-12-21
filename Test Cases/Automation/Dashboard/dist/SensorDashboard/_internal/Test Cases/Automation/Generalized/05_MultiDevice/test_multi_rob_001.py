# -*- coding: utf-8 -*-
"""MULTI-ROB-001：multiStop 重复调用幂等。

对应用例：05_多设备同步.md -> MULTI-ROB-001
可自动化：auto

流程：
  1) scan -> 匹配两台目标设备 -> requireSensor -> connect -> 到达 Ready -> init
  2) 按各设备自己的 spec 取第一条 supported=True 且 channels>0 的流键，
     两台分别 setParam(各自的键, "ON")（两台能力可不同，不跨设备复用同一流键；
     流键还需出现在该设备 getParam("NTF") 的权威开关 key 中，无交集则该台记 SKIP）
  3) multiStartDataNotification(sensors) 起流，确认两台 isDataTransfering == True
  4) multiStopDataNotification(sensors) 停流，确认两台 isDataTransfering == False
  5) 再次 multiStopDataNotification(sensors)，确认不抛异常且两台仍 isDataTransfering == False

说明：
  幂等语义：已停流的设备再次停流应被明确处理（计为成功或返回错误字符串），
  不崩溃、不抛异常、不产生副作用（两台仍保持停流）。
  本用例只断言"重复 multiStop 不抛异常 + 两台仍停流"，不强制第二次返回"全部成功"。
  流键/通道数一律读设备 spec，不硬编码型号能力；spec 无 supported 流时记 SKIP。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：≥2 台设备上电、在范围内（不足 2 台记 SKIP，不判 FAIL）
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
    check_device_count,
)

ITEM_NAMES = [
    "multiStartDataNotification 两台均起流（isDataTransfering==True）",
    "multiStop 后两台均停流（isDataTransfering==False）",
    "重复 multiStop 不抛异常且两台仍停流",
]


def _load_spec(target):
    """载入待测设备的 spec（能力单一事实来源）。"""
    identity = common.identity_of_device(target)
    if identity is None:
        print("[FAIL] 无法从广播名/配置提取 identity，无法载入设备 spec", flush=True)
        return None
    try:
        return common.spec_for_identity(identity)
    except Exception as e:
        print(f"[FAIL] 载入设备 spec 失败（identity={identity}）: {type(e).__name__}: {e}", flush=True)
        return None


def _supported_streams(spec):
    """spec 中 supported=True 且 channels>0 的流键（顺序即 spec 声明顺序）。"""
    streams = spec.get("streams") or {}
    return [s for s, c in streams.items()
            if isinstance(c, dict) and c.get("supported") is True and (c.get("channels") or 0) > 0]


def _ntf_switch_keys(sensor):
    """从 getParam('NTF') 取权威流开关 key（返回串形如 NTF_ANGLE|ON|NTF_IMU|ON）。

    spec 里的流键是数据流标识（如 NTF_GFORCE_ACC），未必等于 setParam 的开关 key，
    因此以 SDK 运行时返回的 key 列表为准，只对能真正开关的流做 setParam。
    """
    try:
        raw = sensor.getParam("NTF")
    except Exception as e:
        print(f"[getParam] getParam('NTF') 抛异常 {type(e).__name__}: {e}", flush=True)
        return []
    if not isinstance(raw, str) or "|" not in raw:
        return []
    return [p for p in raw.split("|") if p][0::2]


def _wait_transfer_state(sensors, want, timeout=5.0):
    """等待所有设备 isDataTransfering 达到 want 状态，返回最后一次观测列表。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        states = [s.isDataTransfering for s in sensors]
        if all(bool(x) is want for x in states):
            return states
        time.sleep(0.2)
    return [s.isDataTransfering for s in sensors]


def _record_skips(results, reason):
    """把本用例的断言项统一记为 SKIP。"""
    for name in ITEM_NAMES:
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
    print("MULTI-ROB-001 multiStop 重复调用幂等", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)
    print(f"[本轮目标设备] {common.TARGET_IDENTITIES}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：≥2 台设备上电、在范围内", flush=True)

    print("\n[配置检查]", flush=True)
    print(f"  TARGET_IDENTITY = {config.TARGET_IDENTITY}", flush=True)
    print(f"  目标设备: {len(common.TARGET_IDENTITIES)} 台", flush=True)
    for tid in common.TARGET_IDENTITIES:
        cfg = common._find_config(tid)
        if cfg:
            print(f"    - identity={tid}, name_prefix={cfg.get('name_prefix','?')}, mac={cfg.get('mac','') or '(auto)'}", flush=True)
    print("\n  请确认:", flush=True)
    print("  1. config.py 中 TARGET_IDENTITY 已正确配置 ≥2 台设备", flush=True)
    print("  2. 所有目标设备已【开机】且在范围内", flush=True)

    input("\n>>> [人工操作] 确认以上无误后，按回车继续 ...")

    results = []

    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        _record_skips(results, "电脑蓝牙未开启，跳过")
        ctrl.terminate()
        _print_summary(results)
        return

    # ---- 扫描匹配两台目标设备 ----
    print(f"\n[扫描] 目标 identity: {common.TARGET_IDENTITIES}", flush=True)
    matched, devices = scan_and_match_all(ctrl, scan_ms=config.SCAN_TIMEOUT_MS, required=2)
    print(f"[匹配] 目标设备数: {len(common.TARGET_IDENTITIES)}, 匹配到: {len(matched)}", flush=True)
    if not check_device_count(results, matched, required=2):
        _record_skips(results, "需要 ≥2 台设备，跳过")
        ctrl.terminate()
        _print_summary(results)
        return

    # ---- 连接 + 初始化 ----
    sensors = connect_and_init_all(ctrl, matched, results)
    if len(sensors) < 2:
        _record_skips(results, "两台设备未全部连接/初始化成功，跳过")
        disconnect_all(sensors)
        ctrl.terminate()
        _print_summary(results)
        return

    s1, s2 = sensors[0], sensors[1]
    tid1, tid2 = matched[0][0], matched[1][0]

    # ---- 按各设备自己的 spec 开启第一条受支持流 ----
    # 两台设备能力可以不同（如 EMG 设备 + 无 EMG 的 OB6000C），不能把一端的流键套到另一端
    plan = []
    for tid, sensor, target in ((tid1, s1, matched[0][1]), (tid2, s2, matched[1][1])):
        spec = _load_spec(target)
        if spec is None:
            record(results, f"载入设备 spec @ {tid}", False,
                   "common.spec_for_identity 返回 SPEC dict", "载入失败（见上方日志）")
            _record_skips(results, f"{tid} 设备 spec 载入失败，跳过")
            disconnect_all(sensors)
            ctrl.terminate()
            _print_summary(results)
            return
        supported = _supported_streams(spec)
        switch_keys = _ntf_switch_keys(sensor)
        print(f"[spec] {tid} {spec.get('model', '?')} 受支持流: {supported}"
              f"；SDK 流开关 key: {switch_keys}", flush=True)
        switchable = [s for s in supported if s in switch_keys]
        plan.append((tid, sensor, switchable[0] if switchable else None, supported, switch_keys))

    for tid, sensor, stream_key, supported, switch_keys in plan:
        if stream_key is None:
            record(results, f"setParam(流 ON) @ {tid}", None,
                   "该设备有可开关的受支持流",
                   f"spec 受支持流={supported} 与 getParam('NTF') key={switch_keys} 无交集，跳过")
            continue
        try:
            pret = sensor.setParam(stream_key, "ON")
        except Exception as e:
            pret = None
            print(f"[setParam] {tid} 抛异常 {type(e).__name__}: {e}", flush=True)
        print(f"[setParam] {tid}: setParam({stream_key!r}, 'ON') -> {pret!r}", flush=True)
        # 能力来源只认 spec：该设备 spec 声明该流受支持，SDK 应接受开关
        record(results, f"setParam({stream_key}, 'ON') @ {tid} 返回 OK", pret == "OK",
               "setParam 返回 'OK'", f"setParam -> {pret!r}")

    # ---- multiStart ----
    print("\n[multiStart] multiStartDataNotification(...) ...", flush=True)
    err = None
    try:
        mret = ctrl.multiStartDataNotification(sensors)
    except Exception as e:
        mret = None
        err = f"抛异常 {type(e).__name__}: {e}"
    print(f"[multiStart] 返回: {(err if err is not None else mret)!r}", flush=True)

    if isinstance(mret, list):
        for item in mret:
            print(f"[multiStart] {item.get('mac')}: ok={item.get('ok')}, error={item.get('error')!r}", flush=True)
    states1 = _wait_transfer_state([s1, s2], True)
    print(f"[multiStart] {tid1}({s1.BLEDevice.Address}): isDataTransfering={s1.isDataTransfering}", flush=True)
    print(f"[multiStart] {tid2}({s2.BLEDevice.Address}): isDataTransfering={s2.isDataTransfering}", flush=True)

    started_ok = (err is None) and (states1[0] is True) and (states1[1] is True)
    record(results, ITEM_NAMES[0], started_ok,
           "multiStartDataNotification(list) 无异常，两台 isDataTransfering==True",
           f"异常={err}，两台状态={states1}")

    # 未起流则无法验证停流幂等，后续项记 SKIP
    if not started_ok:
        record(results, ITEM_NAMES[1], None, "两台均起流后可验证", "两台未全部起流，跳过")
        record(results, ITEM_NAMES[2], None, "两台均起流后可验证", "两台未全部起流，跳过")
        disconnect_all(sensors)
        ctrl.terminate()
        _print_summary(results)
        return

    # ---- multiStop（第一次）----
    print("\n[multiStop #1] multiStopDataNotification(...) ...", flush=True)
    err1 = None
    try:
        sret1 = ctrl.multiStopDataNotification(sensors)
    except Exception as e:
        sret1 = None
        err1 = f"抛异常 {type(e).__name__}: {e}"
    print(f"[multiStop #1] 返回: {(err1 if err1 is not None else sret1)!r}", flush=True)
    states2 = _wait_transfer_state([s1, s2], False)
    print(f"[multiStop #1] 两台 isDataTransfering={states2}", flush=True)

    stopped_ok = (err1 is None) and (states2[0] is False) and (states2[1] is False)
    record(results, ITEM_NAMES[1], stopped_ok,
           "multiStop 返回后两台 isDataTransfering==False",
           f"异常={err1}，两台状态={states2}，返回={sret1!r}")

    # ---- multiStop（第二次，幂等）----
    print("\n[multiStop #2] 重复 multiStopDataNotification(...) ...", flush=True)
    err2 = None
    try:
        sret2 = ctrl.multiStopDataNotification(sensors)
    except Exception as e:
        sret2 = None
        err2 = f"抛异常 {type(e).__name__}: {e}"
    print(f"[multiStop #2] 返回: {(err2 if err2 is not None else sret2)!r}", flush=True)
    states3 = _wait_transfer_state([s1, s2], False)
    print(f"[multiStop #2] 两台 isDataTransfering={states3}", flush=True)

    idem_ok = (err2 is None) and (states3[0] is False) and (states3[1] is False)
    record(results, ITEM_NAMES[2], idem_ok,
           "重复 multiStop 不抛异常，两台仍 isDataTransfering==False",
           f"异常={err2}，两台状态={states3}，返回={sret2!r}")

    # ---- 清理 ----
    for sensor in (s1, s2):
        try:
            sensor.stopDataNotification()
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
