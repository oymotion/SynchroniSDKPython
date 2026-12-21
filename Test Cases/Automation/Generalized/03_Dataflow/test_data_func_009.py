# -*- coding: utf-8 -*-
"""DATA-FUNC-009：每批样本数 ≈ 主数据流期望批大小。

对应用例：03_数据流.md -> DATA-FUNC-009
可自动化：auto（设备上电、在范围内且已佩戴为运行前置，测试中无需人工动作）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init(config.PACKAGE_SAMPLE_COUNT, ...)
  2) 从 spec 选择一条受支持的主数据流起流
  3) startDataNotification 后采集窗口内收集所有批次，按 getDataType() 分桶
  4) 只对主数据流的 DataType 断言每批样本数：
     - 多数批 == 期望批大小（满批占比 >= 80%）
     - 无超批（每批样本数 <= 期望批大小）
     - 允许首尾边界批不足

说明：
  packageSampleCount 是 init 时设定的"每包样本数"（时间维度样本点数）。
  同一会话往往同时投递多条流（起 EEG/EMG 时 ACC/GYRO/PPG/阻抗等伴随流同时上来），
  各流打包粒度不同（实测主数据流 20/批，IMU 子流 1~4/批，阻抗/SPO2 1/批），
  混在一起统计会把满批占比拉低（Cerelax Pro 实测混统计 34%，按流分桶后 100%），
  因此必须按 getDataType() 分桶，只断言主数据流，其它流仅打印分布作诊断。
  期望批大小取自 spec["streams"][流]["package_samples"]（型号能力，单一事实来源）；
  spec 未声明时回退 init 的 packageSampleCount，并在实际值里标注来源。
  起流数据源从 spec 动态选取（spec.streams 中 supported 且 channels>0 的流），
  不写死具体设备/流。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内
"""

import os
import re
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match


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


def _supported_streams(spec):
    streams = spec.get("streams") or {}
    return [s for s, c in streams.items()
            if isinstance(c, dict) and c.get("supported") is True and (c.get("channels") or 0) > 0]


def _stream_default_hz(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name:
            try:
                return float(e.get("default") or 0)
            except Exception:
                return 0.0
    return 0.0


def _has_sub_streams(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name and e.get("sub_streams"):
            return True
    return False


def _primary_stream(spec):
    """选一条「能产生本流 DataType 数据」的受支持流作为数据源：
    优先采样率最高、且非聚合（无 sub_streams）的流；全为聚合时退回第一个受支持流。"""
    supported = _supported_streams(spec)
    if not supported:
        return None
    direct = [s for s in supported if not _has_sub_streams(spec, s)]
    pool = direct or supported
    return max(pool, key=lambda s: _stream_default_hz(spec, s))


# spec 流键 -> DataType 名（IMU 子流无独立开关，spec 键与 DataType 名不同）
_DT_ALIAS = {
    "NTF_GFORCE_ACC": "NTF_ACC",
    "NTF_GFORCE_GYRO": "NTF_GYRO",
    "NTF_GFORCE_EULER": "NTF_EULER_DATA",
    "NTF_GFORCE_QUAT": "NTF_QUATERNION",
}


def _dt_of(name):
    return getattr(DataType, _DT_ALIAS.get(name, name), None)


def _stream_sub_streams(spec, stream_name):
    """聚合流拆出的子流 DataType 名列表（无 sub_streams 声明时为空）。"""
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name and e.get("sub_streams"):
            return [s for s in (e.get("sub_streams") or []) if _dt_of(s) is not None]
    return []


def _package_samples(spec, names):
    """期望每批样本数：优先 spec 声明，其次回退 init 的 packageSampleCount。

    返回 (期望值, 来源说明)；来源会写进断言实际值，便于区分「型号声明」与「回退」。
    """
    for n in names:
        cap = (spec.get("streams") or {}).get(n) or {}
        try:
            value = int(cap.get("package_samples") or 0)
        except Exception:
            value = 0
        if value > 0:
            return value, f"spec.streams[{n}].package_samples"
    return config.PACKAGE_SAMPLE_COUNT, "回退 init packageSampleCount（spec 未声明）"


def _target_stream_types(spec, stream_key):
    """主数据流参与断言的 [(显示名, DataType, spec 流键), ...]。

    无独立 DataType 的聚合流按 spec 的 sub_streams 拆分；拆不出可用 DataType 时返回空列表。
    """
    subs = _stream_sub_streams(spec, stream_key)
    names = subs or [stream_key]
    out = []
    for n in names:
        dt = _dt_of(n)
        if dt is None:
            continue
        disp = n[len("NTF_"):] if n.startswith("NTF_") else n
        out.append((disp, dt, n))
    return out


class BatchSizeCollector:
    """按 getDataType() 分桶收集每批的"每通道样本数"（len(channelSamples[0])）。

    同一会话可能同时投递多条流（EEG/EMG 起流时 IMU/PPG/阻抗等伴随流同时上来），
    各流打包粒度不同，混在一起统计会把主数据流的满批占比拉低，故必须分桶。
    """

    def __init__(self):
        self.by_type = {}  # DataType -> [每批样本数, ...]
        self.by_name = {}  # DataType 名 -> [每批样本数, ...]（含非目标流，仅用于诊断）

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
                n_s = d.getSampleCount()
            except Exception:
                continue
            self.by_type.setdefault(dt, []).append(n_s)
            self.by_name.setdefault(_dt_name(dt), []).append(n_s)


def check_batch_sizes(collector, targets, spec, results):
    """按主数据流的每个 DataType 分别校验每批样本数（其它流不参与断言）。"""

    def add(name, ok, expect, actual):
        record(results, name, ok, expect, actual)

    for disp, dt, spec_key in targets:
        sizes = collector.by_type.get(dt, [])
        expected, _source = _package_samples(spec, [spec_key])
        total = len(sizes)
        full = sum(1 for n in sizes if n == expected)
        over = sum(1 for n in sizes if n > expected)
        under = sum(1 for n in sizes if 0 < n < expected)
        empty = sum(1 for n in sizes if n == 0)
        ratio = full / total if total else 0

        # 判定 1：收到足够批次
        add(f"{disp} 采集窗口内收到足够批次（>= 5 批）", total >= 5,
            f"收到 >= 5 批 {disp} SensorData", f"批数={total}")

        # 判定 2：多数批满批
        add(f"{disp} 多数批样本数 == {expected}（满批占比 >= 80%）",
            total > 0 and ratio >= 0.8,
            f"满批（=={expected}）占比 >= 80%",
            f"期望={expected} 总批数={total} 满批={full} "
            f"不足批={under} 空批={empty} 超批={over} 满批占比={ratio:.0%}")

        # 判定 3：无超批
        add(f"{disp} 无超批（每批样本数 <= {expected}）", total > 0 and over == 0,
            f"每批样本数 <= {expected}", f"超批={over}" if over else "无超批")


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-009 每批样本数 ≈ 主数据流期望批大小", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)
    print(f"  - init packageSampleCount = {config.PACKAGE_SAMPLE_COUNT}", flush=True)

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

    stream_key = _primary_stream(spec)
    if stream_key is None:
        record(results, "存在受支持的数据流（spec.streams）", None,
               "spec.streams 中至少一条 supported 且 channels>0",
               "spec 未声明任何受支持的数据流")
        print("[SKIP] spec 未声明任何受支持的数据流，无法起流测试，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    # 主数据流参与断言的 DataType（聚合流按 spec 的 sub_streams 拆分）
    targets = _target_stream_types(spec, stream_key)
    if not targets:
        record(results, "主数据流存在可断言的 DataType", None,
               "主数据流或其子流能映射到 DataType",
               f"主数据流 {stream_key} 无法映射到任何 DataType")
        print(f"[SKIP] 主数据流 {stream_key} 无法映射到 DataType，无法校验批大小，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return
    expect_desc = "、".join(
        f"{disp}={_package_samples(spec, [key])[0]}" for disp, _dt, key in targets)
    source_desc = "、".join(
        f"{disp}: {_package_samples(spec, [key])[1]}" for disp, _dt, key in targets)
    record(results, "期望批大小来源（spec/回退）", True,
           "期望批大小取自 spec.streams[...].package_samples 或回退 init 值",
           f"主数据流={stream_key} 期望 {expect_desc}（{source_desc}）")
    print(f"\n[能力] 主数据流={stream_key} 断言流={[d for d, _t, _k in targets]} 期望 {expect_desc}", flush=True)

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
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, {config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    # 起主数据流
    print(f"\n[起流] SensorProfile.setParam({stream_key!r}, 'ON') ...", flush=True)
    try:
        p_ret = sensor.setParam(stream_key, "ON")
        p_txt = f"返回 {p_ret!r}"
    except Exception as e:
        p_ret = None
        p_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] setParam({stream_key!r}, 'ON') -> {p_txt}", flush=True)

    collector = BatchSizeCollector()
    sensor.onDataCallback = collector.on_data

    print("[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    # 采集窗口，收集所有批次（按 DataType 分桶）
    print(f"\n[采集] 等待 {config.COLLECT_SECONDS}s 观察 onDataCallback ...", flush=True)
    time.sleep(config.COLLECT_SECONDS)
    print(f"[采集] 收到批数={sum(len(v) for v in collector.by_name.values())}", flush=True)

    # 打印每流每批样本数分布（供定位；非目标流不参与断言）
    from collections import Counter
    for type_name, sizes in sorted(collector.by_name.items(), key=lambda kv: -len(kv[1])):
        dist = Counter(sizes)
        print(f"[采集]   {type_name:14s} 批数={len(sizes):4d} "
              f"每批样本数分布={dict(sorted(dist.items()))}", flush=True)

    check_batch_sizes(collector, targets, spec, results)

    # 清理
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    try:
        sensor.setParam(stream_key, "OFF")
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
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        else:
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
        if status != "PASS":
            all_pass = False

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
