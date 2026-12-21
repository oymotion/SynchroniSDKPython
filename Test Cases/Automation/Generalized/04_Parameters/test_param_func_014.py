# -*- coding: utf-8 -*-
"""PARAM-FUNC-014：EEG_SAMPLE_RATE 设置并回读一致（spec 驱动）。

对应用例：04_参数.md -> PARAM-FUNC-014
可自动化：auto（能力判定后执行/跳过；设备上电、在范围内为运行前置）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 载入设备 spec；spec["sample_rates"].get("EEG_SAMPLE_RATE") 为 None 或
     settable != True → 设备无 EEG_SAMPLE_RATE 可设参数，SKIP
  3) 候选档位：优先 getParam("EEG_SAMPLE_RATE_LIST")（返回 pipe 列表且非错误时拆分），
     否则回退 spec["sample_rates"]["EEG_SAMPLE_RATE"]["rates"]
  4) 记下测前档位；逐档 setParam("EEG_SAMPLE_RATE", rate) 期望返回 OK，
     getParam("EEG_SAMPLE_RATE") 回读应与设置值一致
  5) 测完恢复测前档位（测前值非法时回退 spec default）

说明：
  只管「设置生效 + 回读一致」；非法值拒绝由 PARAM-FUNC-005 覆盖，
  LIST 与 spec 一致性由 PARAM-FUNC-006 覆盖，数据率变化由 DATA-FUNC-011 覆盖。
  不支持 EEG_SAMPLE_RATE 的型号（gForce 等 EMG 设备）按「设备不支持，跳过」记录。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：上电、在范围内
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

RATE_KEY = "EEG_SAMPLE_RATE"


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


def _read_param(sensor, key):
    """读取参数，异常时返回带前缀的字符串，避免中断。"""
    try:
        return sensor.getParam(key)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def _is_error(txt):
    """参数返回是否表示「被拒绝/出错」：Error 开头 / 抛异常开头 / '<' 开头。"""
    if not isinstance(txt, str):
        return False
    return txt.startswith("Error") or txt.startswith("抛异常") or txt.startswith("<")


def _candidate_rates(sensor, spec_rates):
    """候选档位：优先 getParam(_LIST) 的 pipe 列表，取不到回退 spec。"""
    list_txt = _read_param(sensor, RATE_KEY + "_LIST")
    if isinstance(list_txt, str) and not _is_error(list_txt) and "|" in list_txt:
        rates = [x.strip() for x in list_txt.split("|") if x.strip()]
        if rates:
            return rates, f"getParam({RATE_KEY}_LIST)={list_txt!r}"
    return list(spec_rates), f"spec rates={spec_rates}（LIST 返回 {list_txt!r}）"


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("PARAM-FUNC-014 EEG_SAMPLE_RATE 设置并回读一致（spec 驱动）", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：上电、在范围内", flush=True)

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
    print(f"\n[扫描] 目标 identity: {common.TARGET_IDENTITIES}", flush=True)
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
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, {config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    # 能力判定（spec 驱动）：EEG_SAMPLE_RATE 可设才继续
    entry = (spec.get("sample_rates") or {}).get(RATE_KEY)
    if not isinstance(entry, dict) or entry.get("settable") is not True:
        reason = (f"设备无 {RATE_KEY} 可设参数（spec={entry!r}），本用例不适用，跳过")
        record(results, f"{RATE_KEY} 设置并回读一致", None,
               f"spec['sample_rates']['{RATE_KEY}'] 存在且 settable=True", reason)
        print(f"[SKIP] {reason}", flush=True)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    spec_rates = list(entry.get("rates") or [])
    default = entry.get("default")
    rates, rate_source = _candidate_rates(sensor, spec_rates)
    print(f"[能力] {RATE_KEY} 档位={rates}（来源: {rate_source}），spec default={default!r}", flush=True)

    # 记录测前档位，测完恢复
    original = _read_param(sensor, RATE_KEY)
    print(f"[测前] getParam({RATE_KEY!r}) = {original!r}", flush=True)
    restore = original if isinstance(original, str) and original in rates else default

    if not rates:
        reason = f"{RATE_KEY} 无可用候选档位（LIST 与 spec 均为空），跳过"
        record(results, f"{RATE_KEY} 设置并回读一致", None, "存在候选档位时逐档校验", reason)
        print(f"[SKIP] {reason}", flush=True)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    # ---- 逐档设置 + 回读一致 ----
    for rate in rates:
        print(f"\n[测试] {RATE_KEY} = {rate}", flush=True)

        try:
            set_ret = sensor.setParam(RATE_KEY, rate)
            set_txt = f"返回 {set_ret!r}"
        except Exception as e:
            set_ret = None
            set_txt = f"抛异常 {type(e).__name__}: {e}"
        print(f"[setParam] {RATE_KEY}={rate} -> {set_txt}", flush=True)
        record(results, f"{RATE_KEY}={rate} setParam 返回 OK", set_ret == "OK",
               f'setParam({RATE_KEY!r}, {rate!r}) 返回 "OK"', f"setParam 返回 {set_ret!r}")

        cur = _read_param(sensor, RATE_KEY)
        print(f"[getParam] {RATE_KEY} = {cur!r}", flush=True)
        record(results, f"{RATE_KEY}={rate} 回读一致", str(cur) == str(rate),
               f"getParam({RATE_KEY!r}) == '{rate}'", f"getParam={cur!r}")

    # ---- 恢复测前档位 ----
    if restore:
        try:
            ret = sensor.setParam(RATE_KEY, str(restore))
            print(f"[恢复] setParam({RATE_KEY!r}, {str(restore)!r}) -> 返回 {ret!r}", flush=True)
        except Exception as e:
            print(f"[恢复] setParam 抛异常 {type(e).__name__}: {e}", flush=True)

    # 清理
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
