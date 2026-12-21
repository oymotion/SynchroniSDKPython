# -*- coding: utf-8 -*-
"""PARAM-FUNC-013：PPG_SAMPLE_RATE 设置（能力门控）。

对应用例：04_参数.md -> PARAM-FUNC-013
可自动化：auto（设备上电、在范围内为运行前置）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec，能力判定：spec["sample_rates"] 存在 "PPG_SAMPLE_RATE"，
     且其 stream 在 spec["streams"] 中 supported=True 且 channels>0；
     不满足则记录"设备无 PPG 能力，跳过"（SKIP）
  3) 候选档位：优先 getParam("PPG_SAMPLE_RATE_LIST")（非拒绝且含 "|" 时拆分），
     否则用 spec 的 rates
  4) 逐档 setParam("PPG_SAMPLE_RATE", v)，期望返回 "OK"，getParam 回读与 v 一致
  5) 另测列表外值（"1000"）与空串 ""，期望被拒绝
     （Error 开头 / 抛异常 开头 / < 开头 = 被拒绝；返回 "OK" = 校验缺失，FAIL）
  6) 恢复 spec 默认档位（spec 无 default 时恢复首次 getParam 读到的原值）

说明：
  与 PARAM-FUNC-012（IMU 采样率）逻辑同构，仅参数键与列表外值示例不同。
  能力来源只认 spec["sample_rates"] / spec["streams"]，不写死型号与档位；
  设备无 PPG 能力时本用例恒为 SKIP（不是 FAIL）。
  SDK 1.5.0 对不支持键的 getParam 会抛 OSError("Error: Not supported")，
  统一包成"抛异常 ..."后按三态判定为被拒绝（见 AGENTS §4.3）。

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

RATE_KEY = "PPG_SAMPLE_RATE"        # setParam/getParam 采样率参数键
RATE_LIST_KEY = RATE_KEY + "_LIST"  # 可选档位列表键
OUT_OF_RANGE = "1000"               # 列表外取值示例（PPG 列表为 50|100|200|400）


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


def _is_rejected(v):
    """SDK 1.4.3 起「被拒绝」三态：Error 开头 / 抛异常 开头 / < 开头。"""
    return isinstance(v, str) and (v.startswith("Error") or v.startswith("抛异常") or v.startswith("<"))


def _candidates(sensor, spec_rates):
    """候选档位：优先设备返回的 _LIST（非拒绝且含 '|'），否则回退 spec 的 rates。"""
    v = _get(sensor, RATE_LIST_KEY)
    print(f"[能力] getParam({RATE_LIST_KEY!r}) = {v!r}", flush=True)
    if isinstance(v, str) and not _is_rejected(v) and "|" in v:
        vals = [s.strip() for s in v.split("|") if s.strip()]
        if vals:
            return vals, f"设备 {RATE_LIST_KEY} 返回 {v!r}"
    return list(spec_rates), f"设备 {RATE_LIST_KEY} 不可用，改用 spec rates={list(spec_rates)}"


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("PARAM-FUNC-013 PPG_SAMPLE_RATE 设置（能力门控）", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试过程无需额外动作，完成后按回车继续 ...")

    results = []
    gate_skipped = False  # 能力门控未通过时置 True，最终结论为 SKIP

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

    # ---- 能力判定（只认 spec，不写死型号/档位） ----
    sample_rates = spec.get("sample_rates") or {}
    entry = sample_rates.get(RATE_KEY)
    stream_key = entry.get("stream") if isinstance(entry, dict) else None
    stream_cap = (spec.get("streams") or {}).get(stream_key) or {}
    cap_ok = (isinstance(entry, dict)
              and stream_cap.get("supported") is True
              and (stream_cap.get("channels") or 0) > 0)
    print(f"\n[能力判定] spec[{RATE_KEY!r}] = {entry}", flush=True)
    print(f"[能力判定] spec['streams'][{stream_key!r}] = {stream_cap} -> cap_ok={cap_ok}", flush=True)

    if not cap_ok:
        record(results, f"设备具备 {RATE_KEY} 设置能力", None,
               f"spec['sample_rates'] 有 {RATE_KEY} 且其 stream supported=True 且 channels>0",
               f"spec 无 {RATE_KEY} 或其 stream 不支持，设备无 PPG 能力，跳过")
        gate_skipped = True
        print(f"[SKIP] 设备无 PPG 能力（{RATE_KEY}），跳过", flush=True)
    else:
        # 记录原值（无 spec default 时用于恢复）
        original = _get(sensor, RATE_KEY)
        print(f"\n[能力] getParam({RATE_KEY!r}) 原值 = {original!r}", flush=True)

        candidates, cand_txt = _candidates(sensor, entry.get("rates") or [])
        print(f"[能力] 候选档位 = {candidates}（来源：{cand_txt}）", flush=True)

        if not candidates:
            record(results, f"{RATE_KEY} 候选档位非空", None,
                   f"设备 {RATE_LIST_KEY} 或 spec rates 至少一档",
                   f"候选档位为空（{cand_txt}）")
            gate_skipped = True
            print(f"[SKIP] {RATE_KEY} 候选档位为空，跳过逐档设置", flush=True)
        else:
            # ---- 逐档设置 + 回读 ----
            print(f"\n[逐档] setParam({RATE_KEY!r}, v) 并回读 ...", flush=True)
            for v in candidates:
                r = _set(sensor, RATE_KEY, v)
                rv = _get(sensor, RATE_KEY)
                ok_set = (r == "OK")
                ok_get = (rv == v)
                print(f"[逐档] setParam({RATE_KEY!r}, {v!r}) -> {r!r}；getParam 回读 -> {rv!r}", flush=True)
                record(results, f"设置 {RATE_KEY}={v} 返回 OK 且回读一致", ok_set and ok_get,
                       f"setParam 返回 'OK' 且 getParam 回读 == {v!r}",
                       f"setParam->{r!r} 回读={rv!r}")

            # ---- 列表外值 / 空串 被拒绝 ----
            print(f"\n[边界] 列表外值与空串应被拒绝 ...", flush=True)
            for label, bad in (("列表外值", OUT_OF_RANGE), ("空串", "")):
                r = _set(sensor, RATE_KEY, bad)
                ok_rej = _is_rejected(r)
                print(f"[边界] setParam({RATE_KEY!r}, {bad!r}) -> {r!r}", flush=True)
                record(results, f"{RATE_KEY} {label}({bad!r}) 被拒绝", ok_rej,
                       "返回 Error/抛异常/< 开头（不返回 'OK'）",
                       f"setParam->{r!r}")

            # ---- 恢复默认档位 ----
            restore_val = entry.get("default") or original
            r = _set(sensor, RATE_KEY, restore_val)
            rv = _get(sensor, RATE_KEY)
            print(f"[恢复] setParam({RATE_KEY!r}, {restore_val!r}) -> {r!r}；回读 {rv!r}", flush=True)
            record(results, f"恢复 {RATE_KEY} 到 {restore_val!r}", r == "OK",
                   "setParam 恢复默认档位返回 'OK'",
                   f"setParam->{r!r} 回读={rv!r}")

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
    elif n_pass == 0 or gate_skipped:
        verdict = "SKIP"
    else:
        verdict = "PASS"
    print("\n结论: " + verdict, flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
