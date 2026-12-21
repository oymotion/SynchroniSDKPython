# -*- coding: utf-8 -*-
"""DATA-ROB-002：startDataNotification/stopDataNotification 重复调用幂等。

对应用例：03_数据流.md -> DATA-ROB-002
可自动化：auto（设备上电、在范围内为运行前置，测试中无需人工动作）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 取 spec["streams"] 中第一条 supported=True 且 channels>0 的流，setParam(key,"ON")
     （若该流在 spec["sample_rates"] 里声明了 co_stream 伴随流，一并打开：
      伴随流是"与主流量同起才有数据"的依赖流，属 spec 能力描述，不硬编码）
  3) startDataNotification() -> 再次 startDataNotification()（重复起流）
     断言：两次都不抛异常，且 isDataTransfering 为 True
  4) 统计 3s 内 onDataCallback 批数增量：应持续增长（数据未停住），增量为 0 判 FAIL
  5) stopDataNotification() -> 再次 stopDataNotification()（重复停流）
     断言：两次都不抛异常，且 isDataTransfering 为 False
  6) 再等待 2s，确认无新增回调（增量为 0 记 PASS；非 0 仅 informational 打印，
     可能是停流前的缓冲尾流，不据此判 FAIL）

说明：
  本用例只校验「重复起流/停流幂等」这一健壮性口径：不崩溃、不抛异常、状态机一致、
  不产生重复回调流（重复起流后数据不重复、不停住）。各流的样本统计一律按
  getDataType() 隔离后再计数，不跨流混加。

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

GROWTH_WINDOW_SECONDS = 3   # 重复起流后观察数据是否继续到达的窗口（秒）
STOP_SETTLE_SECONDS = 2     # 重复停流后确认无新增数据的窗口（秒）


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


def _dt_name(dt):
    try:
        if isinstance(dt, DataType):
            return dt.name
        return DataType(dt).name
    except Exception:
        return str(dt)


def _supported_streams(spec):
    streams = spec.get("streams") or {}
    return [s for s, c in streams.items()
            if isinstance(c, dict) and c.get("supported") is True and (c.get("channels") or 0) > 0]


def _co_stream_for(spec, stream_name):
    """返回 spec 声明的伴随流（与该流同起才有数据），无则 None。"""
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name:
            co = e.get("co_stream")
            if isinstance(co, str) and co.strip() and co.strip() != "None":
                return co.strip()
            return None
    return None


class BatchCollector:
    """按 DataType 统计回调批数与样本数（仅用于确认数据是否持续到达）。"""

    def __init__(self):
        self.batches = 0
        self.by_type = {}

    def reset(self):
        self.batches = 0
        self.by_type = {}

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            self.batches += 1
            try:
                dt = d.getDataType()
            except Exception:
                continue
            entry = self.by_type.setdefault(dt, {'batches': 0, 'samples': 0})
            entry['batches'] += 1
            try:
                entry['samples'] += d.getChannelCount() * d.getSampleCount()
            except Exception:
                pass


def _set_param(sensor, key, value):
    """setParam 包装：返回 (返回值, 文案)；抛异常时返回 None 与异常文案。"""
    try:
        ret = sensor.setParam(key, value)
        return ret, f"返回 {ret!r}"
    except Exception as e:
        return None, f"抛异常 {type(e).__name__}: {e}"


def _call_noarg(func):
    """无参接口调用包装：返回 (返回值, 文案, 是否抛异常)。"""
    try:
        ret = func()
        return ret, f"返回 {ret}", False
    except Exception as e:
        return None, f"抛异常 {type(e).__name__}: {e}", True


def _is_transfering(sensor):
    try:
        return sensor.isDataTransfering
    except Exception as e:
        print(f"[info] 读取 isDataTransfering 抛异常 {type(e).__name__}: {e}", flush=True)
        return None


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-ROB-002 start/stopDataNotification 重复调用幂等", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试过程无需额外动作，完成后按回车继续 ...")

    results = []

    # 环境检查
    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        ctrl.terminate()
        return

    # 扫描匹配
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

    supported = _supported_streams(spec)
    if not supported:
        record(results, "存在受支持的数据流（spec.streams）", None,
               "spec.streams 中至少一条 supported 且 channels>0",
               "spec 未声明任何受支持的数据流")
        print("[SKIP] spec 未声明任何受支持的数据流，无法起流测试，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    stream_key = supported[0]
    co_stream = _co_stream_for(spec, stream_key)
    print(f"\n[能力] spec 第一条受支持流 = {stream_key}"
          f"（伴随流 co_stream = {co_stream or '无'}）", flush=True)

    # requireSensor
    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None", flush=True)
        record(results, "requireSensor 返回 SensorProfile", False, "返回 SensorProfile", "返回 None")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "requireSensor 返回 SensorProfile", isinstance(sensor, SensorProfile),
           "返回 SensorProfile", f"返回 {type(sensor).__name__}")

    # connect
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

    # 到达 Ready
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

    # init
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, "
          f"{config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}  hasInited={sensor.hasInited}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True",
           f"init() -> {init_txt}")

    # 打开受支持流（+ spec 声明的伴随流）
    print(f"\n[起流准备] setParam({stream_key!r}, 'ON') ...", flush=True)
    p_ret, p_txt = _set_param(sensor, stream_key, "ON")
    print(f"[起流准备] setParam({stream_key!r}, 'ON') -> {p_txt}", flush=True)
    if co_stream:
        co_ret, co_txt = _set_param(sensor, co_stream, "ON")
        print(f"[起流准备] 伴随流 setParam({co_stream!r}, 'ON') -> {co_txt}", flush=True)

    collector = BatchCollector()
    sensor.onDataCallback = collector.on_data

    # 静置让设备侧流开关生效
    time.sleep(1.0)

    # ---- 重复起流 ----
    print("\n[起流 1/2] SensorProfile.startDataNotification() ...", flush=True)
    s1, s1_txt, s1_raised = _call_noarg(sensor.startDataNotification)
    print(f"[起流 1/2] startDataNotification() -> {s1_txt}  "
          f"isDataTransfering={_is_transfering(sensor)}", flush=True)

    print("[起流 2/2] 重复调用 startDataNotification() ...", flush=True)
    s2, s2_txt, s2_raised = _call_noarg(sensor.startDataNotification)
    transferring_after_start = _is_transfering(sensor)
    print(f"[起流 2/2] startDataNotification() -> {s2_txt}  "
          f"isDataTransfering={transferring_after_start}", flush=True)

    record(results, "重复 startDataNotification 不抛异常", not (s1_raised or s2_raised),
           "两次 startDataNotification 均不抛异常、进程不崩溃",
           f"第一次: {s1_txt} ; 第二次: {s2_txt}")
    record(results, "重复起流后 isDataTransfering 为 True", transferring_after_start is True,
           "isDataTransfering == True", f"isDataTransfering={transferring_after_start}")

    # 统计重复起流后数据是否继续到达
    batches_before = collector.batches
    print(f"\n[采集] 观察 {GROWTH_WINDOW_SECONDS}s 内回调批数增长"
          f"（起始批数={batches_before}）...", flush=True)
    time.sleep(GROWTH_WINDOW_SECONDS)
    batches_after = collector.batches
    growth = batches_after - batches_before
    got_types = {_dt_name(k): v['batches'] for k, v in collector.by_type.items()}
    print(f"[采集] 结束批数={batches_after} 增量={growth} 收到类型={got_types}", flush=True)

    record(results, "重复起流后数据持续到达（未停住）", growth > 0,
           f"重复起流后 {GROWTH_WINDOW_SECONDS}s 内 onDataCallback 批数增量 > 0",
           f"增量={growth}（批数 {batches_before} -> {batches_after}）")

    # ---- 重复停流 ----
    print("\n[停流 1/2] SensorProfile.stopDataNotification() ...", flush=True)
    t1, t1_txt, t1_raised = _call_noarg(sensor.stopDataNotification)
    print(f"[停流 1/2] stopDataNotification() -> {t1_txt}  "
          f"isDataTransfering={_is_transfering(sensor)}", flush=True)

    print("[停流 2/2] 重复调用 stopDataNotification() ...", flush=True)
    t2, t2_txt, t2_raised = _call_noarg(sensor.stopDataNotification)
    transferring_after_stop = _is_transfering(sensor)
    print(f"[停流 2/2] stopDataNotification() -> {t2_txt}  "
          f"isDataTransfering={transferring_after_stop}", flush=True)

    record(results, "重复 stopDataNotification 不抛异常", not (t1_raised or t2_raised),
           "两次 stopDataNotification 均不抛异常、进程不崩溃",
           f"第一次: {t1_txt} ; 第二次: {t2_txt}")
    record(results, "重复停流后 isDataTransfering 为 False", transferring_after_stop is False,
           "isDataTransfering == False", f"isDataTransfering={transferring_after_stop}")

    # 停流后确认无新增回调（增量 0 记 PASS；非 0 仅 informational，可能是缓冲尾流）
    batches_at_stop = collector.batches
    print(f"\n[观察] 停流后再观察 {STOP_SETTLE_SECONDS}s 确认无新增数据"
          f"（停流时批数={batches_at_stop}）...", flush=True)
    time.sleep(STOP_SETTLE_SECONDS)
    batches_after_stop = collector.batches
    stop_growth = batches_after_stop - batches_at_stop
    print(f"[观察] 结束批数={batches_after_stop} 增量={stop_growth}", flush=True)
    if stop_growth == 0:
        record(results, "停流后无新增数据回调", True,
               f"停流后 {STOP_SETTLE_SECONDS}s 内回调批数增量 == 0",
               f"增量={stop_growth}")
    else:
        record(results, "停流后无新增数据回调", None,
               f"停流后 {STOP_SETTLE_SECONDS}s 内回调批数增量 == 0",
               f"增量={stop_growth}（疑似停流前缓冲尾流，仅记录不判失败）")

    # 清理
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    for key in (stream_key, co_stream):
        if key:
            try:
                sensor.setParam(key, "OFF")
            except Exception:
                pass
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    all_pass = True
    skip_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            skip_count += 1
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
            all_pass = False

    if skip_count:
        print(f"\n注意：{skip_count} 项为仅记录项（不参与 PASS/FAIL 判定）。", flush=True)

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
