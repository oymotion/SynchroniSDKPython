# -*- coding: utf-8 -*-
"""DATA-FUNC-014：IMU/PPG 采样率变更后 data rate 变化（能力门控）。

对应用例：03_数据流.md -> DATA-FUNC-014
可自动化：auto（能力判定后执行/跳过；设备上电、在范围内为运行前置）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 显式锁定控制器 TRANSLATE_IMU=True（拆分模式）；被拒绝则记录不支持并跳过
  3) 载入设备 spec，分别处理 spec["sample_rates"] 中的 IMU_SAMPLE_RATE 与 PPG_SAMPLE_RATE：
     - spec 无该键，或该键对应流在 spec["streams"] 不 supported / channels<=0
       -> 该项记「不支持，跳过」（SKIP，不判失败）
  4) 候选档位：优先 getParam("<KEY>_LIST")（返回非错误且含 "|" 时按 "|" 拆分），
     否则回退 spec["sample_rates"][key]["rates"]
  5) 每档：
     - setParam(key, rate) 期望返回 "OK"
     - 按 spec 条目打开对应流（有 co_stream 伴随流一并打开；拆分模式下有 sub_streams
       的聚合流没有独立 DataType，数据按子流投递，统计时合并全部子流）
     - 起流 -> 预热 2s -> 固定窗口采集 8s
     - 速率 = 每通道实收样本 / 窗口（delivered / channels / 窗口，多子流同速不重复计数）
     - 与设置值比对，容差 ±10%
     - 测完 stopDataNotification、关闭流
  6) 全部档位测完恢复 spec 默认档位

说明：
  本用例在拆分模式（控制器 TRANSLATE_IMU=True，SDK 1.5.0 实测默认）下统计子流；
  聚合模式（NTF_IMU 单包）由采样率实测工具脚本覆盖。
  验证采样率设置"真正生效"（数据率随之变化），不能只改参数不回读数据率。
  统计一律按 getDataType() 隔离，绝不跨流混加（各流 channelIndex 是独立编号空间）；
  唯一例外是 spec 声明 sub_streams 的同一聚合流（如 IMU 的 acc/gyro），必须合并统计。
  能力缺失或档位列表为空时记 SKIP，不判失败；任一项 FAIL 则总体 FAIL。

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

RATE_KEYS = ("IMU_SAMPLE_RATE", "PPG_SAMPLE_RATE")  # 本用例覆盖的采样率参数键
WARMUP_SECONDS = 2        # 每档起流预热时长（秒）
MEASURE_SECONDS = 8       # 每档固定窗口采集时长（秒）
RATE_TOLERANCE = 0.10     # 实测 data rate 与设置值容差 ±10%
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


def _is_err(r):
    """错误判定三态：以 Error / 抛异常 / < 开头均视为被拒绝（非有效返回值）。"""
    return isinstance(r, str) and (r.startswith("Error") or r.startswith("抛异常") or r.startswith("<"))


def _stream_supported(spec, stream_name):
    cap = (spec.get("streams") or {}).get(stream_name) or {}
    return bool(cap.get("supported") is True and (cap.get("channels") or 0) > 0)


def _stat_datatypes(entry):
    """确定统计用 DataType 列表：spec 声明 sub_streams 的聚合流按子流聚合统计。

    IMU 类聚合流没有独立数据类型（数据按 acc/gyro/... 多路投递），必须用子流统计，
    否则会一直等不到 NTF_IMU 数据、误判「无数据」。返回 (dts, 说明)。
    """
    subs = [s for s in (entry.get("sub_streams") or []) if getattr(DataType, s, None) is not None]
    stream = entry.get("stream")
    if subs:
        return [getattr(DataType, s) for s in subs], f"{'、'.join(subs)}（{stream} 聚合流的子流）"
    dt = getattr(DataType, stream, None) if stream else None
    if dt is not None:
        return [dt], stream
    return [], f"{stream}（DataType 不存在）"


def _candidate_rates(sensor, key, entry):
    """候选档位：优先 getParam('<KEY>_LIST')（含 | 时拆分），否则回退 spec rates。"""
    list_key = f"{key}_LIST"
    try:
        raw = sensor.getParam(list_key)
    except Exception as e:
        raw = f"抛异常 {type(e).__name__}: {e}"
    print(f"[档位] getParam({list_key!r}) -> {raw!r}", flush=True)

    if not _is_err(raw) and isinstance(raw, str) and "|" in raw:
        rates = [s.strip() for s in raw.split("|") if s.strip()]
        if rates:
            return rates, f"getParam({list_key})"

    spec_rates = [str(r) for r in (entry.get("rates") or []) if str(r).strip()]
    if spec_rates:
        return spec_rates, "spec.sample_rates"
    return [], "无候选档位"


class RateCollector:
    """按统计类型收集样本：聚合流（sub_streams）合并多路 DataType。

    合并口径与 test_measure_sample_rate 一致：delivered 累计「通道数 × 每通道样本数」，
    channels 取各子流通道数之和，速率 = delivered / channels / 窗口——多子流同速投递时
    不会重复计数。仅统计目标 DataType，其它流只记名字用于诊断。
    """

    def __init__(self, target_dts):
        self.target_dts = list(target_dts)
        self.reset()

    def reset(self):
        self.first_ts = None
        self.per_dt = {}
        self.idx_set = set()
        self.other_types = set()

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
            except Exception:
                continue
            if dt not in self.target_dts:
                if dt is not None:
                    self.other_types.add(_dt_name(dt))
                continue
            try:
                n_ch = d.getChannelCount()
                n_smp = d.getSampleCount()
            except Exception:
                continue
            if n_ch <= 0 or n_smp <= 0:
                continue
            if self.first_ts is None:
                self.first_ts = time.time()
            bucket = self.per_dt.setdefault(dt, {"batches": 0, "delivered": 0, "channels": 0})
            bucket["batches"] += 1
            bucket["delivered"] += n_ch * n_smp
            if bucket["channels"] == 0:
                bucket["channels"] = n_ch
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


def _close_streams(sensor, keys):
    for k in keys:
        if k:
            try:
                sensor.setParam(k, "OFF")
            except Exception:
                pass


def _measure_at_rate(sensor, key, rate, stream, co_stream, stat_dts):
    """某档位下测量实测 data rate，返回结果 dict（含 set_ret / measured / caliber 等）。"""
    out = {
        "set_ret": None, "batches": 0, "samples": 0, "channels": 0, "unique": 0,
        "measured": None, "caliber": "", "window": None, "other": [],
    }

    # 每档开始前清理：停流并关闭相关流，避免上一档残留
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    _close_streams(sensor, (stream, co_stream))
    time.sleep(0.5)

    set_ret, set_txt = _set_param(sensor, key, rate)
    out["set_ret"] = set_ret
    print(f"[setParam] setParam({key!r}, {rate!r}) -> {set_txt}", flush=True)
    if set_ret != "OK":
        return out

    # 打开对应流（+ spec 声明的伴随流）
    for s in (stream, co_stream):
        if s:
            ret, txt = _set_param(sensor, s, "ON")
            print(f"[起流] setParam({s!r}, 'ON') -> {txt}", flush=True)

    collector = RateCollector(stat_dts)
    sensor.onDataCallback = collector.on_data

    try:
        sret = sensor.startDataNotification()
        print(f"[起流] startDataNotification() -> 返回 {sret}  "
              f"isDataTransfering={sensor.isDataTransfering}", flush=True)
    except Exception as e:
        print(f"[起流] startDataNotification() 抛异常 {type(e).__name__}: {e}", flush=True)

    # 等首批 -> 预热 -> 重新等首批 -> 固定窗口
    t_wait0 = time.time()
    while collector.first_ts is None and time.time() - t_wait0 < FIRST_DATA_TIMEOUT:
        time.sleep(0.05)

    if collector.first_ts is not None:
        print(f"[采集] 首批已到达，预热 {WARMUP_SECONDS}s ...", flush=True)
        time.sleep(WARMUP_SECONDS)
        collector.reset()
        t_wait1 = time.time()
        while collector.first_ts is None and time.time() - t_wait1 < FIRST_DATA_TIMEOUT:
            time.sleep(0.05)
        if collector.first_ts is not None:
            t_end = collector.first_ts + MEASURE_SECONDS
            print(f"[采集] 固定窗口采集 {MEASURE_SECONDS}s ...", flush=True)
            while time.time() < t_end:
                time.sleep(0.05)
            out["window"] = MEASURE_SECONDS
    else:
        print(f"[采集] {FIRST_DATA_TIMEOUT}s 内未收到目标流数据", flush=True)

    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    _close_streams(sensor, (stream, co_stream))

    buckets = collector.per_dt
    delivered = sum(b["delivered"] for b in buckets.values())
    channels = sum(b["channels"] for b in buckets.values())
    out["batches"] = sum(b["batches"] for b in buckets.values())
    out["samples"] = delivered
    out["channels"] = channels
    out["unique"] = len(collector.idx_set)
    out["other"] = sorted(collector.other_types)
    # 子流明细：聚合流各子流应同速，便于定位是某一路缺失还是整体无数据
    for dt, b in sorted(buckets.items(), key=lambda kv: _dt_name(kv[0])):
        per_ch = (b["delivered"] / b["channels"]) if b["channels"] else 0.0
        txt = f"[采集] {_dt_name(dt)}: 批数={b['batches']} 每通道样本={per_ch:.0f} 通道={b['channels']}"
        if out["window"]:
            txt += f" 速率≈{per_ch / out['window']:.2f}Hz"
        print(txt, flush=True)
    if out["window"]:
        if channels > 0:
            out["measured"] = (delivered / channels) / out["window"]
            out["caliber"] = "每通道实收样本 / 窗口"
        elif out["unique"] > 0:
            out["measured"] = out["unique"] / out["window"]
            out["caliber"] = "退化口径 sampleIndex 去重集合（通道数不可用）"
    return out


def _diagnose(spec, info):
    """打印设备信息诊断（能力缺失/无数据时定位用）。"""
    print("\n[诊断] spec 与设备信息 ...", flush=True)
    print(f"[诊断] spec.model = {spec.get('model')}", flush=True)
    for k in RATE_KEYS:
        print(f"[诊断] spec.sample_rates.get({k!r}) = {(spec.get('sample_rates') or {}).get(k)}", flush=True)
    if info is not None:
        for field in ("ModelName", "FirmwareVersion", "ImuChannelCount", "PpgChannelCount",
                      "ImuSampleRate", "PpgSampleRate"):
            try:
                print(f"[诊断] DeviceInfo.{field} = {getattr(info, field, None)}", flush=True)
            except Exception:
                pass


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-014 IMU/PPG 采样率变更后 data rate 变化", flush=True)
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

    # 显式锁定拆分模式，避免控制器残留/默认聚合导致子流采样率统计无数据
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

    info = None
    try:
        info = sensor.getDeviceInfo()
    except Exception as e:
        print(f"[info] getDeviceInfo 抛异常 {type(e).__name__}: {e}", flush=True)

    sample_rates = spec.get("sample_rates") or {}

    decisions = []  # 本用例自身判定项（能力跳过 / 每档测量），用于裁决总结论

    def dec(name, ok, expect, actual):
        """本用例判定项：写入 results，并单独记录状态供结论裁决。"""
        record(results, name, ok, expect, actual)
        decisions.append(ok)

    # ---- 逐采样率键处理（能力门控）----
    for key in RATE_KEYS:
        print("\n" + "-" * 60, flush=True)
        print(f"[{key}] 采样率变更生效校验", flush=True)
        print("-" * 60, flush=True)

        entry = sample_rates.get(key)
        if not isinstance(entry, dict):
            print(f"[SKIP] spec 未声明 {key}，该能力不支持，跳过", flush=True)
            dec(f"{key} 采样率变更生效", None,
                "spec.sample_rates 声明该键且对应流受支持时校验 data rate 变化",
                "spec 未声明该采样率键（不支持，跳过）")
            continue

        stream = entry.get("stream")
        if not stream or not _stream_supported(spec, stream):
            print(f"[SKIP] {key} 对应流 {stream} 在 spec 中不支持（或 channels<=0），跳过", flush=True)
            dec(f"{key} 采样率变更生效", None,
                "对应流在 spec.streams 中 supported 且 channels>0 时校验",
                f"spec.streams.{stream} 不支持（跳过）")
            continue

        if entry.get("settable") is not True:
            print(f"[SKIP] {key} 在 spec 中标记为不可设置（settable=False），跳过", flush=True)
            dec(f"{key} 采样率变更生效", None,
                "spec 标记 settable=True 时校验采样率变更",
                "spec.sample_rates 标记该键不可设置（跳过）")
            continue

        stat_dts, stat_note = _stat_datatypes(entry)
        if not stat_dts:
            print(f"[SKIP] {key} 无法确定统计用 DataType（{stat_note}），跳过", flush=True)
            dec(f"{key} 采样率变更生效", None,
                "能确定对应的 DataType 时校验 data rate",
                f"无法确定 DataType：{stat_note}")
            continue

        co_stream = entry.get("co_stream")
        if not (isinstance(co_stream, str) and co_stream.strip() and co_stream.strip() != "None"):
            co_stream = None

        rates, rate_source = _candidate_rates(sensor, key, entry)
        print(f"[能力] {key}: 流={stream} 统计类型={stat_note} 伴随流={co_stream or '无'} "
              f"档位={rates}（来源: {rate_source}）", flush=True)

        if not rates:
            print(f"[SKIP] {key} 无可用候选档位，跳过", flush=True)
            dec(f"{key} 采样率变更生效", None,
                "存在候选档位时逐档校验",
                "候选档位列表为空（跳过）")
            continue

        for rate in rates:
            print(f"\n[{key} = {rate}Hz] 起测 ...", flush=True)
            out = _measure_at_rate(sensor, key, rate, stream, co_stream, stat_dts)

            dec(f"{key}={rate} setParam 返回 OK", out["set_ret"] == "OK",
                'setParam(key, rate) 返回 "OK"',
                f"setParam({key!r}, {rate!r}) 返回 {out['set_ret']!r}")

            if out["set_ret"] != "OK":
                dec(f"{key}={rate} 实测 data rate 与设置一致", None,
                    f"实测 data rate 与 {rate}Hz 偏差 <= {RATE_TOLERANCE:.0%}",
                    "setParam 未返回 OK，该档未测（跳过）")
                continue

            print(f"[{key} = {rate}Hz] 批数={out['batches']} 总样本={out['samples']} "
                  f"通道={out['channels']} 唯一索引={out['unique']} 其它流={out['other']}", flush=True)

            if out["measured"] is None:
                dec(f"{key}={rate} 实测 data rate 与设置一致", False,
                    f"实测 data rate 与 {rate}Hz 偏差 <= {RATE_TOLERANCE:.0%}",
                    f"采集窗口内未收到流 {stat_note} 的数据，无法计算实测 data rate")
                continue

            try:
                expected = float(rate)
            except Exception:
                expected = 0.0
            if expected <= 0:
                dec(f"{key}={rate} 实测 data rate 与设置一致", False,
                    f"设置档位为正数采样率，偏差 <= {RATE_TOLERANCE:.0%}",
                    f"设置档位非法（{rate}），无法比较")
                continue

            measured = out["measured"]
            deviation = abs(measured - expected) / expected
            print(f"[{key} = {rate}Hz] 实测={measured:.2f}Hz（口径: {out['caliber']}） "
                  f"设置={expected:.2f}Hz 偏差={deviation:.2%}", flush=True)
            dec(f"{key}={rate} 实测 data rate 与设置一致",
                deviation <= RATE_TOLERANCE,
                f"|实测-设置|/设置 <= {RATE_TOLERANCE:.0%}",
                f"实测={measured:.2f}Hz 设置={expected:.2f}Hz 偏差={deviation:.2%} "
                f"口径={out['caliber']}")

        # 恢复 spec 默认档位
        default = entry.get("default")
        if default not in (None, "", "0"):
            ret, txt = _set_param(sensor, key, str(default))
            print(f"[恢复] setParam({key!r}, {str(default)!r}) -> {txt}", flush=True)

    # 诊断输出（便于定位能力缺失/无数据）
    _diagnose(spec, info)

    # 清理：停流 + 关闭受支持流 + 断开
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    for s, cap in (spec.get("streams") or {}).items():
        if isinstance(cap, dict) and cap.get("supported") is True and (cap.get("channels") or 0) > 0:
            try:
                sensor.setParam(s, "OFF")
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
    fail_count = 0
    pass_count = 0
    skip_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            pass_count += 1
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            skip_count += 1
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            fail_count += 1
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)

    print(f"\n统计：PASS={pass_count} FAIL={fail_count} SKIP={skip_count}", flush=True)
    # 结论：任一 FAIL -> FAIL；本用例判定项全部 SKIP（能力缺失/无档位）-> SKIP；否则 PASS
    if fail_count:
        conclusion = "FAIL"
    elif not decisions or all(d is None for d in decisions):
        conclusion = "SKIP"
    else:
        conclusion = "PASS"
    print("\n结论: " + conclusion, flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
