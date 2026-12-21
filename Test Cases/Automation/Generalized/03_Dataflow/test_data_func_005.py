# -*- coding: utf-8 -*-
"""DATA-FUNC-005：各 DataType 流能收到对应 SensorData。

对应用例：03_数据流.md -> DATA-FUNC-005
可自动化：semi-auto（能力判定自动；需人工做手势/晃动/用力激发数据）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec，遍历 spec["streams"]
  3) 对每个流：
     - supported=True 且 channels>0：setParam("NTF_xxx","ON") 起流，人工激发，统计 getDataType()
       断言收到该 DataType 数据且样本数>0
     - supported=False 或 channels==0：记录"不支持，跳过"（SKIP）

目标流（据设备 spec 的 spec["streams"] 运行时判定，不写死具体型号）：
  遍历 spec["streams"] 中的每一条流，supported=True 且 channels>0 的逐流 setParam("NTF_xxx","ON")
  起流并校验收到对应 DataType 数据；supported=False 或 channels==0 的流记 SKIP。

说明：
  - 各流逐个测完 setParam OFF，避免串扰（如 GEST/EMG 互斥）。
  - 本用例显式锁定拆分模式（控制器 TRANSLATE_IMU=True）；聚合流（sample_rates 中
    带 sub_streams 的流，如 NTF_IMU）数据按子流 DataType 投递，断言类型取子流集合；
    非聚合流断言其自身 DataType。聚合模式由 DATA-FUNC-016 覆盖。
  - 采集时长按流默认采样率推导：低采样率流（如 1Hz 阻抗）需更长采集凑满一批。
  - 通道数口径取自 spec["streams"] 的 channels，不再写死 DeviceInfo 字段名。
  - 伴随流（spec["sample_rates"] 的 co_stream，如阻抗需与 EEG 同起才有数据）：测该流时
    先一起开伴随流，测完一起 OFF；否则伴随型流单独开不会产出任何数据。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内，且已佩戴/可手持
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


def _dt_name(dt):
    try:
        if isinstance(dt, DataType):
            return dt.name
        return DataType(dt).name
    except Exception:
        return str(dt)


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


def _stream_default_hz(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name:
            try:
                return float(e.get("default") or 0)
            except Exception:
                return 0.0
    return 0.0


def _stream_sub_streams(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name and e.get("sub_streams"):
            return [s for s in (e.get("sub_streams") or [])]
    return []


def _stream_co_stream(spec, stream_name):
    """该流的伴随流（spec["sample_rates"] 里的 co_stream）；无则 None。"""
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name and e.get("co_stream"):
            return e.get("co_stream")
    return None


def _collect_seconds_for(spec, stream_name):
    hz = _stream_default_hz(spec, stream_name)
    if hz > 0:
        need = int(config.PACKAGE_SAMPLE_COUNT / hz) + 5
    else:
        need = 5
    return max(5, need)


def _build_modalities(spec):
    """把 spec["streams"] 转成逐流测试清单（含支持与不支持的流）。

    返回 [(stream_key, DataType, channels, supported, 动作提示, 采集秒数, 断言类型列表,
    伴随流), ...]。
    断言类型列表非 None 时按这些类型聚合统计样本（聚合流如 NTF_IMU 按子流投递）；
    伴随流非 None 时测该流需先把伴随流一起打开（如阻抗需与 EEG 同起才有数据）。
    """
    mods = []
    for stream_key, cap in (spec.get("streams") or {}).items():
        if not isinstance(cap, dict):
            continue
        supported = bool(cap.get("supported") is True and (cap.get("channels") or 0) > 0)
        channels = int(cap.get("channels") or 0)
        dt = getattr(DataType, stream_key, None)
        subs = _stream_sub_streams(spec, stream_key)
        assert_types = [getattr(DataType, s) for s in subs if getattr(DataType, s, None) is not None] or None
        collect_sec = _collect_seconds_for(spec, stream_key)
        co_stream = _stream_co_stream(spec, stream_key)
        if co_stream:
            hint = (f"请佩戴到位并让电极接触良好（伴随流 {co_stream} 会一起开启），"
                    f"让 {stream_key} 产生数据")
        else:
            hint = f"请激发该数据流对应的信号（佩戴/动作/晃动等），让 {stream_key} 产生数据"
        mods.append((stream_key, dt, channels, supported, hint, collect_sec, assert_types, co_stream))
    return mods

# DeviceInfo 候选字段（来自 README L313-323 与 example），用于运行时 dump 验证真实字段名
DEVICE_INFO_FIELDS = [
    "DeviceName", "ModelName", "HardwareVersion", "FirmwareVersion", "MTUSize",
    "PpgChannelCount", "PpgSampleRate",
    "Spo2ChannelCount", "Spo2SampleRate",
    "ImpeChannelCount", "ImpeSampleRate",
    "EmgChannelCount", "EmgSampleRate",
    "EegChannelCount", "EegSampleRate",
    "EcgChannelCount", "EcgSampleRate",
    "AccChannelCount", "AccSampleRate",
    "GyroChannelCount", "GyroSampleRate",
    "BrthChannelCount", "BrthSampleRate",
    "MagAngleChannelCount", "MagAngleSampleRate",
    "EulerChannelCount", "EulerSampleRate",
    "QuatChannelCount", "QuatSampleRate",
    "EmgMaxSampleRate", "EegMaxSampleRate", "EcgMaxSampleRate",
    "ImuChannelCount", "ImuSampleRate",
    "ConnectionIntervalMs", "PeripheralLatency", "SupervisionTimeoutMs",
]


def dump_device_info(info):
    """运行时读取 DeviceInfo 全部候选字段，返回可读字符串（用于验证字段名是否正确）。"""
    parts = []
    for f in DEVICE_INFO_FIELDS:
        try:
            v = getattr(info, f, None)
        except Exception as e:
            v = f"<{type(e).__name__}>"
        parts.append(f"{f}={v}")
    return ", ".join(parts)


class DataCollector:
    """按 DataType 统计收到的批次与样本数。"""

    def __init__(self):
        self.by_type = {}  # {DataType: {'batches': n, 'samples': m}}

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            dt = d.getDataType()
            entry = self.by_type.setdefault(dt, {'batches': 0, 'samples': 0})
            entry['batches'] += 1
            try:
                n = d.getChannelCount() * d.getSampleCount()
            except Exception:
                n = 0
            entry['samples'] += n

    def clear(self):
        self.by_type.clear()


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-005 各 DataType 流能收到对应 SensorData", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内，且已佩戴/可手持", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试中需要你配合做手势/晃动/用力动作，完成后按回车继续 ...")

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
        print("[FAIL] 未匹配到 config 中启用的设备", flush=True)
        record(results, "scan 匹配到目标设备", False, "scan 返回含启用的目标设备", "未匹配到目标")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return

    name = getattr(target, 'Name', '?')
    addr = getattr(target, 'Address', '?')
    print(f"[扫描] 目标设备: {name} {addr}", flush=True)
    record(results, "scan 匹配到目标设备", True, "scan 返回含启用的目标设备", f"匹配到 {name} {addr}")

    spec = _load_spec(target)
    if spec is None:
        record(results, "载入设备 spec", False, "能从广播名提取 identity 并载入对应 spec", "spec 载入失败")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "载入设备 spec", True, "能从广播名提取 identity 并载入对应 spec", f"model={spec.get('model')}")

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

    # 显式锁定拆分模式，避免控制器残留/默认聚合导致子流断言误报
    split_status, split_txt = common.set_imu_translate_mode(ctrl, aggregate=False)
    print(f"\n[模式] 锁定 IMU 拆分模式（TRANSLATE_IMU=True）: {split_txt}", flush=True)
    if split_status != "ok":
        rejected = (split_status == "rejected")
        record(results, "锁定 IMU 拆分模式（TRANSLATE_IMU=True）",
               None if rejected else False,
               'ctrl.setParam("TRANSLATE_IMU","True") 返回 OK 且回读 True',
               f"{split_txt}（{'设备/SDK 不支持该开关' if rejected else '拆分模式未生效'}）")
        print("[SKIP] 设备/SDK 不支持 TRANSLATE_IMU 开关，跳过本用例" if rejected
              else "[FAIL] 锁定 IMU 拆分模式失败", flush=True)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: " + ("SKIP" if rejected else "FAIL"), flush=True)
        ctrl.terminate()
        return

    # getDeviceInfo（运行时 dump，供交叉验证；能力判定以 spec 为准）
    info = sensor.getDeviceInfo()
    record(results, "getDeviceInfo() 返回 DeviceInfo", info is not None,
           "getDeviceInfo() 返回 DeviceInfo（非 None）",
           f"返回 {type(info).__name__ if info is not None else None}")

    if info is not None:
        print(f"\n[DeviceInfo 全字段 dump]", flush=True)
        print(f"  {dump_device_info(info)}", flush=True)

    # 逐流能力判定 + 数据验证
    modalities = _build_modalities(spec)
    collector = DataCollector()
    sensor.onDataCallback = collector.on_data

    # 先全部 OFF，清理初始状态（尤其 GEST/EMG 互斥）
    print("\n[准备] 关闭所有目标流，清理初始状态 ...", flush=True)
    for stream_key, _dt, _ch, _supported, _hint, _sec, _assert_types, _co in modalities:
        try:
            sensor.setParam(stream_key, "OFF")
        except Exception as e:
            print(f"  [清理] {stream_key} OFF 抛异常 {type(e).__name__}: {e}", flush=True)

    for stream_key, dt, channels, supported, hint, collect_sec, assert_types, co_stream in modalities:
        print(f"\n{'=' * 40}", flush=True)
        print(f"[流] {stream_key}  DataType={_dt_name(dt)}  channels={channels}  "
              f"supported={supported}  co_stream={co_stream}", flush=True)
        print("=" * 40, flush=True)

        if not supported:
            record(results, f"{stream_key} 流能收到数据（supported 且 channels>0）", None,
                   f"supported=True 且 channels>0 时收到 {_dt_name(dt)} 数据",
                   f"supported={supported} channels={channels}，设备不支持该流")
            print(f"[SKIP] {stream_key} 设备不支持（spec channels==0），跳过", flush=True)
            continue

        # setParam ON（伴随流先开，否则如阻抗这类伴随型流不会产数）
        if co_stream:
            try:
                c_ret = sensor.setParam(co_stream, "ON")
            except Exception as e:
                c_ret = f"抛异常 {type(e).__name__}: {e}"
            print(f"[setParam] 伴随流 SensorProfile.setParam({co_stream!r}, 'ON') -> {c_ret!r}", flush=True)
        try:
            p_ret = sensor.setParam(stream_key, "ON")
        except Exception as e:
            p_ret = f"抛异常 {type(e).__name__}: {e}"
        print(f"[setParam] SensorProfile.setParam({stream_key!r}, 'ON') -> {p_ret!r}", flush=True)
        record(results, f"{stream_key} setParam 返回 OK", p_ret == "OK",
               f"setParam({stream_key!r}, 'ON') 返回 'OK'", f"返回 {p_ret!r}")

        # 起流
        try:
            s_ret = sensor.startDataNotification()
        except Exception as e:
            s_ret = f"抛异常 {type(e).__name__}: {e}"
        print(f"[起流] startDataNotification() -> {s_ret!r}", flush=True)

        # 采集（人工激发）
        print(f"[动作] {hint}", flush=True)
        input("        按回车开始采集（采集期间请持续做动作）...")
        collector.clear()
        time.sleep(collect_sec)

        # 停流 + 关流（伴随流一起关，避免串扰）
        try:
            sensor.stopDataNotification()
        except Exception:
            pass
        try:
            sensor.setParam(stream_key, "OFF")
        except Exception:
            pass
        if co_stream:
            try:
                sensor.setParam(co_stream, "OFF")
            except Exception:
                pass

        # 统计该流数据：assert_types 非 None 时按子流多类型聚合（聚合流按子流投递）
        if assert_types:
            samples = sum(collector.by_type.get(t, {}).get('samples', 0) for t in assert_types)
            batches = sum(collector.by_type.get(t, {}).get('batches', 0) for t in assert_types)
            type_label = "+".join(_dt_name(t) for t in assert_types)
        else:
            entry = collector.by_type.get(dt, {'batches': 0, 'samples': 0})
            samples = entry['samples']
            batches = entry['batches']
            type_label = _dt_name(dt)
        got = samples > 0
        got_types = {_dt_name(k): v['batches'] for k, v in collector.by_type.items()}
        print(f"[采集] {stream_key} 收到批次={batches} 样本数={samples} 全部类型={got_types}", flush=True)
        record(results, f"{stream_key} 流能收到数据且类型匹配", got,
               f"收到 {type_label} 数据（样本数>0）",
               f"该类型样本数={samples} 批次={batches}")

    # 清理
    try:
        sensor.stopDataNotification()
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


if __name__ == "__main__":
    main()
