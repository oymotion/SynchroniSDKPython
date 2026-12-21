# -*- coding: utf-8 -*-
"""DATA-PERF-001：实测采样率与标称偏差 ≤ 容差。

对应用例：03_数据流.md -> DATA-PERF-001
可自动化：auto（设备上电、在范围内为运行前置，测试中无需人工动作）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 从 spec 选择一条受支持的主数据流起流（setParam(stream_key,"ON")）
  3) startDataNotification 后采集窗口内，按 DataType 分别统计样本
  4) 对每一路流：实际采样率与各自标称比较，偏差 ≤ 容差（默认 ±0.5%，粗判）

说明：
  固定窗口计时：从首批数据到达起精确采集 PERF_COLLECT_SECONDS 秒，窗口到点即截止
  （t_end 之后到达的批次一律剔除），避免停流耗时把尾部数据算进分母造成正偏差：
      实测采样率 = 该流投递样本数 / PERF_COLLECT_SECONDS
  投递样本数（delivered）为主判定口径；索引跨度（span = 各段 max-min+1 之和）作
  连续性交叉校验，双向都判：
      delivered > span -> 重复投递；delivered < span -> 中间缺样；相等 -> 一致
  按 getDataType() 隔离后逐流统计，绝不跨流混加（各流 sampleIndex 是独立编号空间）；
  每个流单独记录批次数、索引分段、lostPackageCount 与批到达时间。
  索引大幅回退（自动重连/重起流导致重置）另开一段，不计为重复。
  标称采样率取自 spec["sample_rates"]（stream -> default；聚合流的子流沿用聚合流默认值），
  spec 未声明时回退该流首批 SensorData.getSampleRate()。
  容差回归手工用例规格（DATA-PERF-001：偏差 ≤ 容差，如 ±5%）；索引跨度口径的
  ±0.5% 偏差仅打印参考、不参与判定，采样率精判交给 test_measure_sample_rate.py。
  采样率统计与是否佩戴无关（佩戴只影响信号内容，不影响采样速率）。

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
    supported = _supported_streams(spec)
    if not supported:
        return None
    direct = [s for s in supported if not _has_sub_streams(spec, s)]
    pool = direct or supported
    return max(pool, key=lambda s: _stream_default_hz(spec, s))


SAMPLE_RATE_TOLERANCE = 0.05   # 采样率容差 ±5%（对齐手工用例 DATA-PERF-001「偏差 ≤ 容差，如 ±5%」）
INFO_TOLERANCE = 0.005         # 索引跨度口径的参考偏差阈值，仅打印、不参与判定
MIN_SAMPLES_FOR_RATE = 100    # 计算采样率所需最小样本数（保证统计精度）
PERF_COLLECT_SECONDS = 30     # 固定窗口采集时长（秒），用于实测采样率统计
STABILIZE_SECONDS = 10        # 起流后稳定期（秒），丢弃起流初期不稳定样本（与 30 分钟脚本预热一致）


def _dt_name(dt):
    try:
        if isinstance(dt, DataType):
            return dt.name
        return DataType(dt).name
    except Exception:
        return str(dt)


def _nominal_map(spec):
    """从 spec["sample_rates"] 构建 stream -> 标称采样率(Hz) 映射。

    聚合流的子流（sub_streams）沿用聚合流的默认采样率；default 为 0/空 的条目跳过。
    """
    m = {}
    for e in (spec.get("sample_rates") or {}).values():
        stream = e.get("stream")
        default = e.get("default")
        if stream is None or default in (None, "", "0"):
            continue
        try:
            rate = float(default)
        except Exception:
            continue
        if rate <= 0:
            continue
        m[stream] = rate
        for s in (e.get("sub_streams") or []):
            m[s] = rate
    return m


def _nominal_for(dt, sensor_data, nominal_map):
    """返回某 DataType 的标称采样率（Hz）：优先 spec 声明的默认值，否则取 getSampleRate()。"""
    stream = _dt_name(dt)
    if stream in nominal_map:
        return nominal_map[stream]
    try:
        return float(sensor_data.getSampleRate())
    except Exception:
        return None


class RateCollector:
    """按 DataType 分别统计样本：投递样本数为主口径，索引跨度为连续性校验。"""

    def __init__(self, nominal_map=None):
        self.nominal_map = nominal_map or {}
        self.cutoff_ts = None    # 统计截止时间（窗口 t_end），之后到达的批次不计入
        self.first_ts = None     # 首批到达时间（任意流，作为固定窗口起点）
        self.last_ts = None      # 窗口内末批到达时间
        self.batches = 0         # 窗口内非空批次总数（跨流诊断）
        self.after_cutoff = 0    # 窗口到点后到达、被剔除的批次数
        # {data_type: {"delivered", "channels", "nominal_rate", "segments", "span",
        #              "seg_first", "seg_last", "lost_pkg", "arrivals"}}
        self.by_type = {}

    def reset(self):
        self.cutoff_ts = None
        self.first_ts = None
        self.last_ts = None
        self.batches = 0
        self.after_cutoff = 0
        self.by_type = {}

    def on_data(self, sensor, data):
        now = time.time()
        if self.cutoff_ts is not None and now > self.cutoff_ts:
            # 固定窗口已到点：只统计窗口内数据，避免停流耗时把尾部算进 30s 分母
            self.after_cutoff += 1
            return
        if self.first_ts is None:
            self.first_ts = now
        self.last_ts = now
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
                n_ch = d.getChannelCount()
                n_smp = d.getSampleCount()
            except Exception:
                continue
            if n_ch <= 0 or n_smp <= 0:
                continue
            self.batches += 1
            stat = self.by_type.get(dt)
            if stat is None:
                stat = {
                    "delivered": 0,
                    "channels": n_ch,
                    "nominal_rate": None,
                    "segments": 0,       # 索引分段数（重置会新开一段）
                    "span": 0,           # 已结束段的索引跨度合计
                    "seg_first": None,   # 当前段首个索引
                    "seg_last": None,    # 当前段末个索引
                    "lost_pkg": 0,       # SDK 报的丢包计数（仅本流，诊断用）
                    "arrivals": [],      # 窗口内各批到达时间（本流）
                }
                self.by_type[dt] = stat
            stat["delivered"] += n_smp
            if stat["nominal_rate"] is None:
                stat["nominal_rate"] = _nominal_for(dt, d, self.nominal_map)
            try:
                stat["lost_pkg"] += int(d.getLostPackageCount())
            except Exception:
                pass
            # 本批通道0 的首/末索引（批量取，避免逐样本遍历大包）
            try:
                b_first = d.getSampleIndex(0, 0)
                b_last = d.getSampleIndex(0, n_smp - 1)
            except Exception:
                continue
            if b_first is None or b_last is None:
                continue
            if b_last < b_first:
                b_first, b_last = b_last, b_first
            stat["arrivals"].append(now)
            self._merge_indices(stat, b_first, b_last, n_smp)

    @staticmethod
    def _merge_indices(stat, b_first, b_last, n_smp):
        """把一批索引并入当前流的分段跨度，识别正常前进/重复重叠/索引重置。"""
        seg_first, seg_last = stat["seg_first"], stat["seg_last"]
        if seg_first is None:
            stat["segments"] = 1
            stat["seg_first"], stat["seg_last"] = b_first, b_last
            return
        if b_first > seg_last:
            # 正常前进（b_first > seg_last+1 即中间缺样，由「投递数 < 跨度」体现）
            stat["seg_last"] = max(seg_last, b_last)
            return
        if b_first <= seg_last - 4 * n_smp:
            # 大幅回退：自动重连/重起流导致的索引重置，另开一段，不计为重复
            stat["span"] += seg_last - seg_first + 1
            stat["segments"] += 1
            stat["seg_first"], stat["seg_last"] = b_first, b_last
            return
        # 小幅回退：重复/重叠投递（投递数会大于索引跨度，由 diff 判定）
        if b_last > seg_last:
            stat["seg_last"] = b_last


def _close_segments(by_type):
    """统计收尾：把每个流当前未结束段的索引跨度并入 span。"""
    for stat in by_type.values():
        if stat["seg_first"] is not None:
            stat["span"] += stat["seg_last"] - stat["seg_first"] + 1


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-PERF-001 实测采样率与标称偏差 <= 容差", flush=True)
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

    nominal_map = _nominal_map(spec)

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

    # 清理：关闭所有受支持流（避免 GEST/EMG 互斥等串扰）
    print("\n[准备] 关闭所有受支持流，清理初始状态 ...", flush=True)
    for s in _supported_streams(spec):
        try:
            sensor.setParam(s, "OFF")
        except Exception as e:
            print(f"  [清理] {s} OFF 抛异常 {type(e).__name__}: {e}", flush=True)

    # 遍历 spec["sample_rates"]：对 settable 的流设置其默认采样率（替代硬编码 IMU_SAMPLE_RATE）
    print("\n[采样率] 按 spec.sample_rates 设置可调流的默认采样率 ...", flush=True)
    for key, e in (spec.get("sample_rates") or {}).items():
        if e.get("settable") is True and e.get("default") not in (None, "", "0"):
            default_str = str(e.get("default"))
            try:
                sr_ret = sensor.setParam(key, default_str)
                sr_txt = f"返回 {sr_ret!r}"
            except Exception as ex:
                sr_txt = f"抛异常 {type(ex).__name__}: {ex}"
            print(f"[采样率] setParam({key!r}, {default_str!r}) -> {sr_txt}", flush=True)

    # 起主数据流
    print(f"\n[起流] SensorProfile.setParam({stream_key!r}, 'ON') ...", flush=True)
    try:
        p_ret = sensor.setParam(stream_key, "ON")
        p_txt = f"返回 {p_ret!r}"
    except Exception as e:
        p_ret = None
        p_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] setParam({stream_key!r}, 'ON') -> {p_txt}", flush=True)

    # 静置等待设备异步生效
    print("[等待] 静置 2s 等待采样率/开关生效 ...", flush=True)
    time.sleep(2.0)

    collector = RateCollector(nominal_map)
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

    # 采集窗口：等首批 -> 预热丢弃起流初期数据 -> 清空 -> 从正式首批起固定窗口采集
    print("\n[采集] 等待首批数据到达 ...", flush=True)
    t_wait0 = time.time()
    while collector.first_ts is None and time.time() - t_wait0 < 10:
        time.sleep(0.05)

    if collector.first_ts is None:
        print("[采集] 10s 内未收到任何数据", flush=True)
        window_duration = None
    else:
        # 预热：丢弃起流初期 STABILIZE_SECONDS 秒数据（与 30 分钟专项脚本预热一致）
        print(f"[采集] 首批已到达，预热 {STABILIZE_SECONDS}s（丢弃起流初期数据）...", flush=True)
        warmup_end = time.time() + STABILIZE_SECONDS
        while time.time() < warmup_end:
            time.sleep(0.05)

        # 预热结束，清空统计，重新从正式采集首批到达起计时
        collector.reset()
        print("[采集] 预热结束，重新等待正式采集首批数据 ...", flush=True)
        t_wait1 = time.time()
        while collector.first_ts is None and time.time() - t_wait1 < 10:
            time.sleep(0.05)

        if collector.first_ts is None:
            print("[采集] 预热后 10s 内未收到任何数据", flush=True)
            window_duration = None
        else:
            t_end = collector.first_ts + PERF_COLLECT_SECONDS
            collector.cutoff_ts = t_end  # 窗口到点截断：之后到达的批次不再计入统计
            print(f"[采集] 固定窗口采集 {PERF_COLLECT_SECONDS}s ...", flush=True)
            while time.time() < t_end:
                time.sleep(0.05)
            window_duration = PERF_COLLECT_SECONDS

    # 停流
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    try:
        sensor.setParam(stream_key, "OFF")
    except Exception:
        pass

    # 按 DataType 逐流统计：投递样本数为主口径，索引跨度为连续性校验
    _close_segments(collector.by_type)
    print(f"\n[统计] 批次数={collector.batches}"
          f"（窗口到点后剔除 {collector.after_cutoff} 批）", flush=True)
    print(f"[统计] 收到数据类型: {[_dt_name(dt) for dt in collector.by_type]}", flush=True)
    print(f"[统计] 固定窗口时长={window_duration if window_duration is not None else 'N/A'}s", flush=True)

    record(results, "收到数据（首批已到达）", collector.first_ts is not None,
           "首批数据已到达", "未收到数据" if collector.first_ts is None else "已收到数据")

    if window_duration is None or not collector.by_type:
        record(results, "实测采样率偏差 <= 容差（投递口径）", False,
               f"各数据类型 |实测-标称|/标称 <= {SAMPLE_RATE_TOLERANCE:.1%}",
               "未收到任何数据，无法计算实测采样率")
    else:
        for dt, stat in sorted(collector.by_type.items(), key=lambda kv: _dt_name(kv[0])):
            name = _dt_name(dt)
            nominal = stat["nominal_rate"]
            delivered = stat["delivered"]
            span = stat["span"]
            diff = delivered - span
            measured_rate = delivered / window_duration   # 主口径：投递样本数
            span_rate = span / window_duration            # 参考口径：索引跨度

            print(f"\n[{name}] 标称={nominal}Hz 通道={stat['channels']} 投递样本={delivered} "
                  f"索引跨度={span} 分段={stat['segments']} lostPackage={stat['lost_pkg']}", flush=True)
            print(f"[{name}] 实测(投递)={measured_rate:.1f}Hz 实测(索引跨度)={span_rate:.1f}Hz", flush=True)

            arrivals = stat["arrivals"]
            if len(arrivals) >= 2:
                gaps_ms = [(arrivals[i] - arrivals[i - 1]) * 1000
                           for i in range(1, len(arrivals))]
                base = collector.first_ts or arrivals[0]
                print(f"[{name}] 批到达: 首达 +{(arrivals[0] - base) * 1000:.0f}ms "
                      f"末达 +{(arrivals[-1] - base) * 1000:.0f}ms 批数={len(arrivals)} "
                      f"间隔 最小={min(gaps_ms):.0f}ms 最大={max(gaps_ms):.0f}ms "
                      f"平均={sum(gaps_ms) / len(gaps_ms):.0f}ms", flush=True)

            # 连续性交叉校验（同一路流内）：投递数 vs 索引跨度，两个方向都要判
            if diff > 0:
                cont_txt = f"重复投递 {diff} 个样本（投递={delivered} > 索引跨度={span}）"
            elif diff < 0:
                cont_txt = f"中间缺样 {-diff} 个样本（投递={delivered} < 索引跨度={span}）"
            else:
                cont_txt = f"一致（投递={delivered} == 索引跨度={span}）"
            record(results, f"{name} 样本索引连续（投递数 == 索引跨度）", diff == 0,
                   "投递样本数 == 索引跨度（无重复、无缺样）", cont_txt)

            if delivered < MIN_SAMPLES_FOR_RATE:
                print(f"[{name}] 投递样本 < {MIN_SAMPLES_FOR_RATE}，采样率统计精度可能不足", flush=True)

            if nominal is None or nominal <= 0:
                record(results, f"{name} 实测采样率偏差 <= 容差", False,
                       f"|实测-标称|/标称 <= {SAMPLE_RATE_TOLERANCE:.1%}",
                       f"标称采样率非法（{nominal}），无法比较")
                continue

            deviation = abs(measured_rate - nominal) / nominal
            span_deviation = abs(span_rate - nominal) / nominal
            record(results, f"{name} 实测采样率偏差 <= 容差（投递口径）",
                   deviation <= SAMPLE_RATE_TOLERANCE,
                   f"|实测(投递)-标称|/标称 <= {SAMPLE_RATE_TOLERANCE:.1%}",
                   f"实测(投递)={measured_rate:.1f}Hz 标称={nominal:.1f}Hz 偏差={deviation:.2%}"
                   f"（索引跨度口径={span_rate:.1f}Hz 偏差={span_deviation:.2%}，仅参考）")
            print(f"[{name}] 参考: 索引跨度口径偏差={span_deviation:.2%}"
                  f"（阈值 {INFO_TOLERANCE:.1%}，仅参考不参与判定；采样率精判见 test_measure_sample_rate.py）",
                  flush=True)

    # 清理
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
