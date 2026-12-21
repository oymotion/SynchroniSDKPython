# -*- coding: utf-8 -*-
"""DATA-FUNC-011：EEG_SAMPLE_RATE 变更后 data rate 变化（EEG 设备核心）。

对应用例：03_数据流.md -> DATA-FUNC-011
可自动化：auto（能力判定后执行/跳过；设备上电、在范围内为运行前置）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec，判定 EEG 采样率能力：
     - spec 未声明 EEG_SAMPLE_RATE，或对应流在 spec["streams"] 不 supported / channels<=0
       -> 记录「设备不支持 NTF_EEG，本用例不适用」并跳过（SKIP）
  3) 候选档位：优先 getParam("EEG_SAMPLE_RATE_LIST")（返回非错误且含 "|" 时拆分），
     否则回退 spec["sample_rates"]["EEG_SAMPLE_RATE"]["rates"]
  4) 每档：
     - setParam("EEG_SAMPLE_RATE", rate) 期望返回 "OK"
     - 打开 NTF_EEG 起流 -> 预热 -> 固定窗口采集
     - 实测 data rate 与设置值比对，容差 ±10%
  5) 测完恢复 spec 默认档位

说明：
  data rate 测量与 DATA-FUNC-014 共用同一套实现（按 getDataType() 分桶、sampleIndex 去重）。
  不支持 NTF_EEG 的型号（gForce 等 EMG 设备）按「设备不支持，不适用，跳过」记录。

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
sys.path.insert(0, BASE_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match
from test_data_func_014 import (
    _load_spec,
    _stream_supported,
    _stat_datatypes,
    _candidate_rates,
    _measure_at_rate,
    _set_param,
    RATE_TOLERANCE,
)

RATE_KEY = "EEG_SAMPLE_RATE"


def _cleanup(sensor, *streams):
    """停流、关闭本次打开的流并断开连接。"""
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    for s in streams:
        if s:
            try:
                sensor.setParam(s, "OFF")
            except Exception:
                pass
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-011 EEG_SAMPLE_RATE 变更后 data rate 变化", flush=True)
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
        _cleanup(sensor)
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

    info = None
    try:
        info = sensor.getDeviceInfo()
    except Exception as e:
        print(f"[info] getDeviceInfo 抛异常 {type(e).__name__}: {e}", flush=True)
    if info is not None:
        for field in ("ModelName", "FirmwareVersion", "EegChannelCount", "EegSampleRate"):
            try:
                print(f"[诊断] DeviceInfo.{field} = {getattr(info, field, None)}", flush=True)
            except Exception:
                pass

    # ---- EEG 采样率能力判定 ----
    entry = (spec.get("sample_rates") or {}).get(RATE_KEY)
    stream = (entry.get("stream") if isinstance(entry, dict) else None) or "NTF_EEG"

    if not isinstance(entry, dict) or not _stream_supported(spec, stream):
        reason = (f"设备不支持 {stream}（spec 未声明 {RATE_KEY} 或 {stream} channels==0），"
                  f"本用例不适用，跳过")
        record(results, f"{RATE_KEY} 变更生效", None,
               f"spec 声明 {RATE_KEY} 且 {stream} supported、channels>0",
               reason)
        print(f"[SKIP] {reason}", flush=True)
        _cleanup(sensor, stream)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    stat_dts, stat_note = _stat_datatypes(entry)
    if not stat_dts:
        reason = f"无法确定 {RATE_KEY} 统计用 DataType（{stat_note}），跳过"
        record(results, f"{RATE_KEY} 变更生效", None,
               "能确定对应的 DataType 时校验 data rate", reason)
        print(f"[SKIP] {reason}", flush=True)
        _cleanup(sensor, stream)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    co_stream = entry.get("co_stream")
    if not (isinstance(co_stream, str) and co_stream.strip() and co_stream.strip() != "None"):
        co_stream = None

    rates, rate_source = _candidate_rates(sensor, RATE_KEY, entry)
    print(f"[能力] {RATE_KEY}: 流={stream} 统计类型={stat_note} 伴随流={co_stream or '无'} "
          f"档位={rates}（来源: {rate_source}）", flush=True)

    if not rates:
        reason = f"{RATE_KEY} 无可用候选档位（getParam LIST 与 spec 均为空），跳过"
        record(results, f"{RATE_KEY} 变更生效", None, "存在候选档位时逐档校验", reason)
        print(f"[SKIP] {reason}", flush=True)
        _cleanup(sensor, stream)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    for rate in rates:
        print(f"\n[{RATE_KEY} = {rate}Hz] 起测 ...", flush=True)
        out = _measure_at_rate(sensor, RATE_KEY, rate, stream, co_stream, stat_dts)

        record(results, f"{RATE_KEY}={rate} setParam 返回 OK", out["set_ret"] == "OK",
               f'setParam({RATE_KEY!r}, {rate!r}) 返回 "OK"',
               f"setParam 返回 {out['set_ret']!r}")
        if out["set_ret"] != "OK":
            record(results, f"{RATE_KEY}={rate} 实测 data rate 与设置一致", None,
                   f"实测 data rate 与 {rate}Hz 偏差 <= {RATE_TOLERANCE:.0%}",
                   "setParam 未返回 OK，该档未测（跳过）")
            continue

        print(f"[{RATE_KEY} = {rate}Hz] 批数={out['batches']} 总样本={out['samples']} "
              f"通道={out['channels']} 唯一索引={out['unique']} 其它流={out['other']}", flush=True)

        if out["measured"] is None:
            record(results, f"{RATE_KEY}={rate} 实测 data rate 与设置一致", False,
                   f"实测 data rate 与 {rate}Hz 偏差 <= {RATE_TOLERANCE:.0%}",
                   f"采集窗口内未收到流 {stat_note} 的数据，无法计算实测 data rate")
            continue

        try:
            expected = float(rate)
        except Exception:
            expected = 0.0
        if expected <= 0:
            record(results, f"{RATE_KEY}={rate} 实测 data rate 与设置一致", False,
                   f"设置档位为正数采样率，偏差 <= {RATE_TOLERANCE:.0%}",
                   f"设置档位非法（{rate}），无法比较")
            continue

        measured = out["measured"]
        deviation = abs(measured - expected) / expected
        print(f"[{RATE_KEY} = {rate}Hz] 实测={measured:.2f}Hz（口径: {out['caliber']}） "
              f"设置={expected:.2f}Hz 偏差={deviation:.2%}", flush=True)
        record(results, f"{RATE_KEY}={rate} 实测 data rate 与设置一致",
               deviation <= RATE_TOLERANCE,
               f"|实测-设置|/设置 <= {RATE_TOLERANCE:.0%}",
               f"实测={measured:.2f}Hz 设置={expected:.2f}Hz 偏差={deviation:.2%} "
               f"口径={out['caliber']}")

    # 恢复 spec 默认档位
    default = entry.get("default")
    if default not in (None, "", "0"):
        ret, txt = _set_param(sensor, RATE_KEY, str(default))
        print(f"[恢复] setParam({RATE_KEY!r}, {str(default)!r}) -> {txt}", flush=True)

    _cleanup(sensor, stream, co_stream)

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    fail_count = 0
    pass_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            pass_count += 1
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            fail_count += 1
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)

    conclusion = "FAIL" if fail_count else ("PASS" if pass_count else "SKIP")
    print("\n结论: " + conclusion, flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
