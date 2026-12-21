# -*- coding: utf-8 -*-
"""DATA-PERF-003：getSampleRate() 标称值与实测一致。

对应用例：03_数据流.md -> DATA-PERF-003
可自动化：auto（设备上电、在范围内为运行前置，测试中无需人工动作）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec，选一条受支持流：spec["streams"] 中 supported=True 且 channels>0，
     优先取无 sub_streams 的直连流，再取 spec 默认采样率最高者
  3) 按该流在 spec["sample_rates"] 的默认档位生效（settable 时 setParam(key, default)），
     打开该流（若 spec 声明 co_stream 伴随流，一并打开），startDataNotification
  4) 预热 WARMUP_SECONDS=3s（丢弃起流初期不稳定样本）后，固定窗口采集 MEASURE_SECONDS=10s：
     onDataCallback 中只处理 getDataType() == 目标流，用该流 通道0 的 sampleIndex
     去重集合计数（绝不跨流混加），实测采样率 = 唯一索引数 / 采集窗口
  5) 记录首批该流数据 getSampleRate() 的标称值，断言 |实测-标称|/标称 <= 5%

说明：
  防"标称值错误"（如标称为 A 而实际数据率为 B）：标称采样率是上层解析/对齐的依赖。
  各流 sampleIndex 各自独立从 0 递增，必须按 getDataType() 隔离后统计。
  若 pop 不到 sampleIndex（返回 None），退化为 sampleCount/窗口 计算并标注口径。
  spec 无可用流时记 SKIP 并给出结论 SKIP。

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

MEASURE_SECONDS = 10      # 固定窗口采集时长（秒），实测采样率分母
WARMUP_SECONDS = 3        # 起流预热时长（秒），丢弃起流初期不稳定样本
RATE_TOLERANCE = 0.05     # 标称与实测容差 ±5%
FIRST_DATA_TIMEOUT = 12   # 等待首批数据超时（秒）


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


def _rate_entry(spec, stream_name):
    """返回 spec["sample_rates"] 中 stream 字段等于该流的条目，无则 None。"""
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name:
            return e
    return None


def _stream_default_hz(spec, stream_name):
    e = _rate_entry(spec, stream_name)
    if not e:
        return 0.0
    try:
        return float(e.get("default") or 0)
    except Exception:
        return 0.0


def _primary_stream(spec):
    """选主测流：受支持流中优先无 sub_streams 的直连流，再取 spec 默认采样率最高者。"""
    supported = _supported_streams(spec)
    if not supported:
        return None
    direct = []
    for s in supported:
        e = _rate_entry(spec, s)
        if not (e and e.get("sub_streams")):
            direct.append(s)
    pool = direct or supported
    return max(pool, key=lambda s: _stream_default_hz(spec, s))


def _stat_datatype(spec, stream_name):
    """确定用于统计的 DataType。

    聚合流（spec 条目声明 sub_streams）在 SDK 侧不按聚合 DataType 投递，
    此处取第一个子流的 DataType 用于统计（子流与聚合流共用同一采样时钟）。
    返回 (DataType 或 None, 说明文案)。
    """
    dt = getattr(DataType, stream_name, None)
    if dt is not None:
        return dt, stream_name
    e = _rate_entry(spec, stream_name)
    subs = (e or {}).get("sub_streams") or []
    for s in subs:
        sub_dt = getattr(DataType, s, None)
        if sub_dt is not None:
            return sub_dt, f"{s}（{stream_name} 聚合流的第一个子流）"
    return None, f"{stream_name}（DataType 不存在）"


def _co_stream_for(spec, stream_name):
    """返回 spec 声明的伴随流（与该流同起才有数据），无则 None。"""
    e = _rate_entry(spec, stream_name)
    co = (e or {}).get("co_stream")
    if isinstance(co, str) and co.strip() and co.strip() != "None":
        return co.strip()
    return None


class RateCollector:
    """只统计目标 DataType：通道0 sampleIndex 去重集合 + 样本数（退化口径）。"""

    def __init__(self, target_dt):
        self.target_dt = target_dt
        self.reset()

    def reset(self):
        self.first_ts = None       # 目标流首批到达时间（固定窗口起点）
        self.batches = 0           # 目标流回调批数
        self.samples = 0           # 目标流样本数（退化口径用）
        self.channels = 0
        self.idx_set = set()       # 通道0 sampleIndex 去重集合
        self.nominal_rate = None   # 首批数据 getSampleRate() 标称值
        self.other_types = set()   # 顺带记录其它流，便于诊断

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
            except Exception:
                continue
            if dt != self.target_dt:
                self.other_types.add(_dt_name(dt))
                continue
            self.batches += 1
            if self.first_ts is None:
                self.first_ts = time.time()
            if self.nominal_rate is None:
                try:
                    self.nominal_rate = float(d.getSampleRate())
                except Exception:
                    self.nominal_rate = None
            try:
                n_ch = d.getChannelCount()
                n_smp = d.getSampleCount()
            except Exception:
                continue
            if n_ch > 0:
                self.channels = n_ch
            self.samples += max(n_smp, 0)
            for si in range(n_smp):
                try:
                    idx = d.getSampleIndex(0, si)
                except Exception:
                    continue
                if idx is not None:
                    self.idx_set.add(idx)


def _set_param(sensor, key, value):
    try:
        ret = sensor.setParam(key, value)
        return ret, f"返回 {ret!r}"
    except Exception as e:
        return None, f"抛异常 {type(e).__name__}: {e}"


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-PERF-003 getSampleRate() 标称值与实测一致", flush=True)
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

    stream_key = _primary_stream(spec)
    if stream_key is None:
        record(results, "存在受支持的数据流（spec.streams）", None,
               "spec.streams 中至少一条 supported 且 channels>0",
               "spec 未声明任何受支持的数据流")
        print("[SKIP] spec 未声明任何受支持的数据流，无法起流测试，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    stat_dt, stat_note = _stat_datatype(spec, stream_key)
    co_stream = _co_stream_for(spec, stream_key)
    default_hz = _stream_default_hz(spec, stream_key)
    print(f"\n[能力] 主测流 = {stream_key}（spec 默认采样率={default_hz or 'N/A'}Hz，"
          f"统计类型 = {stat_note}，伴随流 = {co_stream or '无'}）", flush=True)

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

    # 按 spec 默认档位设置采样率（仅 settable 条目；固定流无参数则不设）
    e = _rate_entry(spec, stream_key) or {}
    if e.get("settable") is True and e.get("default") not in (None, "", "0"):
        rate_key = None
        for k, v in (spec.get("sample_rates") or {}).items():
            if v is e:
                rate_key = k
                break
        if rate_key:
            default_str = str(e.get("default"))
            sr_ret, sr_txt = _set_param(sensor, rate_key, default_str)
            print(f"[采样率] setParam({rate_key!r}, {default_str!r}) -> {sr_txt}", flush=True)

    # 起流
    print(f"\n[起流] setParam({stream_key!r}, 'ON') ...", flush=True)
    p_ret, p_txt = _set_param(sensor, stream_key, "ON")
    print(f"[起流] setParam({stream_key!r}, 'ON') -> {p_txt}", flush=True)
    if co_stream:
        co_ret, co_txt = _set_param(sensor, co_stream, "ON")
        print(f"[起流] 伴随流 setParam({co_stream!r}, 'ON') -> {co_txt}", flush=True)

    print("[等待] 静置 2s 等待采样率/开关生效 ...", flush=True)
    time.sleep(2.0)

    collector = RateCollector(stat_dt)
    sensor.onDataCallback = collector.on_data

    print("[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}  "
          f"isDataTransfering={sensor.isDataTransfering}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    # 采集：等首批 -> 预热 -> 重新等首批 -> 固定窗口
    window_duration = None
    print("\n[采集] 等待目标流首批数据到达 ...", flush=True)
    t_wait0 = time.time()
    while collector.first_ts is None and time.time() - t_wait0 < FIRST_DATA_TIMEOUT:
        time.sleep(0.05)

    if collector.first_ts is None:
        print(f"[采集] {FIRST_DATA_TIMEOUT}s 内未收到目标流数据", flush=True)
    else:
        print(f"[采集] 首批已到达，预热 {WARMUP_SECONDS}s（丢弃起流初期数据）...", flush=True)
        time.sleep(WARMUP_SECONDS)

        collector.reset()
        print("[采集] 预热结束，等待正式采集首批数据 ...", flush=True)
        t_wait1 = time.time()
        while collector.first_ts is None and time.time() - t_wait1 < FIRST_DATA_TIMEOUT:
            time.sleep(0.05)

        if collector.first_ts is None:
            print(f"[采集] 预热后 {FIRST_DATA_TIMEOUT}s 内未收到目标流数据", flush=True)
        else:
            t_end = collector.first_ts + MEASURE_SECONDS
            print(f"[采集] 固定窗口采集 {MEASURE_SECONDS}s ...", flush=True)
            while time.time() < t_end:
                time.sleep(0.05)
            window_duration = MEASURE_SECONDS

    # 停流 + 关流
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

    # ---- 统计与判定 ----
    unique_cnt = len(collector.idx_set)
    print(f"\n[统计] 目标类型={_dt_name(stat_dt)} 批数={collector.batches} "
          f"通道数={collector.channels} 跑样本={collector.samples} "
          f"唯一索引={unique_cnt}", flush=True)
    print(f"[统计] 固定窗口时长={window_duration if window_duration is not None else 'N/A'}s"
          f"  其它流={sorted(collector.other_types)}", flush=True)

    nominal = collector.nominal_rate
    print(f"[统计] 首批数据 getSampleRate() 标称值 = {nominal}", flush=True)
    record(results, "首批数据 getSampleRate() 可读", nominal is not None and nominal > 0,
           "该流首批 SensorData.getSampleRate() 返回 >0 的标称采样率",
           f"getSampleRate()={nominal}")

    if window_duration is None:
        record(results, "getSampleRate() 标称值与实测一致（偏差 <= 容差）", False,
               f"|实测-标称|/标称 <= {RATE_TOLERANCE:.1%}",
               "采集窗口内未收到目标流数据，无法计算实测采样率")
    elif nominal is None or nominal <= 0:
        record(results, "getSampleRate() 标称值与实测一致（偏差 <= 容差）", False,
               f"|实测-标称|/标称 <= {RATE_TOLERANCE:.1%}",
               f"标称采样率非法（{nominal}），无法比较")
    else:
        if unique_cnt > 0:
            measured = unique_cnt / window_duration
            caliber = "sampleIndex 去重集合"
        else:
            measured = collector.samples / window_duration
            caliber = "退化口径 sampleCount（sampleIndex 不可用）"
        deviation = abs(measured - nominal) / nominal
        print(f"[统计] 实测采样率={measured:.2f}Hz（口径: {caliber}） 标称={nominal:.2f}Hz "
              f"偏差={deviation:.2%}", flush=True)
        record(results, "getSampleRate() 标称值与实测一致（偏差 <= 容差）",
               deviation <= RATE_TOLERANCE,
               f"|实测-标称|/标称 <= {RATE_TOLERANCE:.1%}",
               f"实测={measured:.2f}Hz 标称={nominal:.2f}Hz 偏差={deviation:.2%} 口径={caliber}")

    # 清理
    try:
        sensor.disconnect()
    except Exception as ex:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(ex).__name__}: {ex}", flush=True)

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
        print(f"\n注意：{skip_count} 项因能力/前置条件不满足被跳过。", flush=True)

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
