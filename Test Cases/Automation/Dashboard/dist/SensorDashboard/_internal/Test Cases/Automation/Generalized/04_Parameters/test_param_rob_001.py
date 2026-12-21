# -*- coding: utf-8 -*-
"""PARAM-ROB-001：同一 key 重复 setParam 幂等。

对应用例：04_参数.md -> PARAM-ROB-001
可自动化：auto（设备上电、在范围内为运行前置）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec，取 spec["streams"] 第一个 supported=True 且 channels>0 的流键作为 key
  3) 静态幂等：连续两次 setParam(key, "ON")，两次均返回 "OK"；两次 getParam(key) 结果一致
  4) 起流中幂等：startDataNotification 起流并收到数据后，再次 setParam(key, "ON")：
     - 不抛异常
     - isDataTransfering 仍为 True（未因重复设参停流）
     - 随后 3s 内数据批数继续增长（未停流重起后卡死）
  5) 清理：停流 -> setParam(key, "OFF") -> disconnect

说明：
  key 一律来自 spec，不写死型号/流键；重复设同一值应无副作用（不无谓停流重起）。
  判定"流仍在跑"同时用 isDataTransfering 与数据批数增长（双证据）。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内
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
from common import record, scan_and_match

OBSERVE_SECONDS = 3  # 起流中重复设参后观察窗口（秒）


def _load_spec(target):
    identity = common.identity_of_device(target)
    if identity is None:
        print("[FAIL] 无法从广播名提取 identity，无法载入设备 spec", flush=True)
        return None
    try:
        return common.spec_for_identity(identity)
    except Exception as e:
        print(f"[FAIL] 载入设备 spec 失败（identity={identity}）: {type(e).__name__}: {e}", flush=True)
        return None


def _set(sensor, key, value):
    try:
        return sensor.setParam(key, value)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def _get(sensor, key):
    try:
        return sensor.getParam(key)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def _first_supported_stream(spec):
    """spec["streams"] 第一个 supported=True 且 channels>0 的流键；无则 None。"""
    for stream_key, cap in (spec.get("streams") or {}).items():
        if isinstance(cap, dict) and cap.get("supported") is True and (cap.get("channels") or 0) > 0:
            return stream_key
    return None


class SampleCounter:
    def __init__(self):
        self.batches = 0

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        self.batches += len(items)


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("PARAM-ROB-001 同一 key 重复 setParam 幂等", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试过程无需额外动作，完成后按回车继续 ...")

    results = []

    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        ctrl.terminate()
        return

    print(f"\n[扫描] SensorController.scan({config.SCAN_TIMEOUT_MS}) ...", flush=True)
    target, devices = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS)
    if target is None:
        print("[FAIL] 未匹配到目标设备", flush=True)
        record(results, "scan 匹配到目标设备", False, "scan 返回含目标设备", "未匹配到目标")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return

    name = getattr(target, 'Name', '?')
    addr = getattr(target, 'Address', '?')
    print(f"[扫描] 目标设备: {name} {addr}", flush=True)
    record(results, "scan 匹配到目标设备", True, "scan 返回含目标设备", f"匹配到 {name} {addr}")

    spec = _load_spec(target)
    if spec is None:
        record(results, "载入设备 spec", False, "能从广播名提取 identity 并载入对应 spec", "spec 载入失败")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "载入设备 spec", True, "能从广播名提取 identity 并载入对应 spec", f"model={spec.get('model')}")

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None", flush=True)
        record(results, "requireSensor 返回 SensorProfile", False, "返回 SensorProfile", "返回 None")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "requireSensor 返回 SensorProfile", isinstance(sensor, SensorProfile),
           "返回 SensorProfile", f"返回 {type(sensor).__name__}")

    print("\n[连接] SensorProfile.connect() ...", flush=True)
    try:
        ok = sensor.connect()
        connect_txt = f"返回 {ok}"
    except Exception as e:
        ok = None
        connect_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[连接] SensorProfile.connect() -> {connect_txt}  state={sensor.deviceState}", flush=True)
    record(results, "SensorProfile.connect 返回 True", ok is True,
           "connect() 返回 True", f"connect() -> {connect_txt}")

    t0 = time.time()
    while time.time() - t0 < 15 and sensor.deviceState != DeviceStateEx.Ready:
        time.sleep(0.2)
    ready = (sensor.deviceState == DeviceStateEx.Ready)
    record(results, "connect 后到达 Ready", ready, "deviceState==Ready", f"state={sensor.deviceState}")

    if not ready:
        print("[FAIL] 未到达 Ready，无法继续", flush=True)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return

    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, {config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    # ---- 取代表 key（只认 spec） ----
    key = _first_supported_stream(spec)
    print(f"\n[能力] spec 中第一个 supported 且 channels>0 的流键 = {key!r}", flush=True)

    if key is None:
        record(results, "重复 setParam 幂等", None,
               "spec['streams'] 中存在 supported=True 且 channels>0 的流键",
               "spec['streams'] 无任何 supported 且 channels>0 的流，跳过")
        try:
            sensor.disconnect()
        except Exception:
            pass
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
        else:
            verdict = "SKIP"
        print("\n结论: " + verdict, flush=True)
        ctrl.terminate()
        return

    # ---- 静态幂等：连续两次 setParam(key, "ON") ----
    print(f"\n[幂等] 连续两次 setParam({key!r}, 'ON') ...", flush=True)
    r1 = _set(sensor, key, "ON")
    print(f"[幂等] 第 1 次 setParam({key!r}, 'ON') -> {r1!r}", flush=True)
    g1 = _get(sensor, key)
    print(f"[幂等] 第 1 次 getParam({key!r}) -> {g1!r}", flush=True)

    r2 = _set(sensor, key, "ON")
    print(f"[幂等] 第 2 次 setParam({key!r}, 'ON') -> {r2!r}", flush=True)
    g2 = _get(sensor, key)
    print(f"[幂等] 第 2 次 getParam({key!r}) -> {g2!r}", flush=True)

    record(results, f"连续两次 setParam({key}, 'ON') 均返回 OK",
           (r1 == "OK" and r2 == "OK"),
           "两次 setParam 均返回 'OK'",
           f"第1次->{r1!r} 第2次->{r2!r}")
    record(results, f"两次 getParam({key}) 结果一致",
           (g1 == g2),
           "两次 getParam 返回相同值",
           f"第1次->{g1!r} 第2次->{g2!r}")

    # ---- 起流中幂等 ----
    counter = SampleCounter()
    sensor.onDataCallback = counter.on_data

    print("\n[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    if sret is not True:
        print("[FAIL] 起流失败，无法验证起流中重复设参，终止测试", flush=True)
        try:
            sensor.setParam(key, "OFF")
        except Exception:
            pass
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n" + "=" * 60, flush=True)
        print("测试结果汇总", flush=True)
        print("=" * 60, flush=True)
        all_pass = True
        for rname, status, expect, actual in results:
            if status == "PASS":
                print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
            elif status == "SKIP":
                print(f"  [SKIP] {rname}（{actual}）", flush=True)
            else:
                print(f"  [FAIL] {rname}", flush=True)
                print(f"         期待: {expect}", flush=True)
                print(f"         实际: {actual}", flush=True)
            if status == "FAIL":
                all_pass = False
        print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
        ctrl.terminate()
        return

    # 等待首批数据
    print("\n[采集] 等待首批数据到达 ...", flush=True)
    t_wait = time.time()
    while counter.batches == 0 and time.time() - t_wait < 15:
        time.sleep(0.1)
    before = counter.batches
    print(f"[采集] 起流后首批观察批次 = {before}", flush=True)
    record(results, "起流后收到数据", before > 0, "起流后收到数据", f"批次={before}")

    # 起流中重复 setParam(key, "ON")
    print(f"\n[起流中] 再次 setParam({key!r}, 'ON') ...", flush=True)
    try:
        r3 = sensor.setParam(key, "ON")
    except Exception as e:
        r3 = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流中] setParam({key!r}, 'ON') -> {r3!r}", flush=True)

    try:
        transferring = sensor.isDataTransfering
    except Exception as e:
        transferring = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流中] isDataTransfering = {transferring!r}", flush=True)

    time.sleep(OBSERVE_SECONDS)
    after = counter.batches
    grew = (after > before)
    print(f"[起流中] 观察 {OBSERVE_SECONDS}s：批次 {before} -> {after}（增长 {after - before}）", flush=True)

    no_raise = not (isinstance(r3, str) and r3.startswith("抛异常"))
    record(results, f"起流中重复 setParam({key}, 'ON') 不抛异常且不停流",
           (no_raise and transferring is True and grew),
           "不抛异常、isDataTransfering 保持 True、观察窗口内批次继续增长",
           f"setParam->{r3!r} isDataTransfering={transferring!r} 批次 {before}->{after}")

    # 清理
    print("\n[清理] 停流、关流、断开 ...", flush=True)
    try:
        sensor.stopDataNotification()
    except Exception as e:
        print(f"[清理] stopDataNotification 抛异常 {type(e).__name__}: {e}", flush=True)
    r_off = _set(sensor, key, "OFF")
    print(f"[清理] setParam({key!r}, 'OFF') -> {r_off!r}", flush=True)

    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)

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
    print("\n结论: " + verdict, flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
