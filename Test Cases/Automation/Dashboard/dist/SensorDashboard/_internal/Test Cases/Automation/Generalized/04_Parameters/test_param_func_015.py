# -*- coding: utf-8 -*-
"""PARAM-FUNC-015：TRANSLATE_IMU 开关 get/set、非法值拒绝与还原（控制器级）。

对应用例：04_参数.md -> PARAM-FUNC-015
可自动化：auto（能力判定后执行/跳过；设备上电、在范围内为运行前置）

流程：
  1) scan -> 载入 spec，判定 NTF_IMU 能力（supported=True 且 channels>0），
     不支持则记录「不支持，跳过」并给出结论 SKIP
  2) requireSensor -> connect -> 到达 Ready -> init
  3) 读取测前 getParam("TRANSLATE_IMU") 原值（有效值为 "True"/"False"；
     返回错误则记录「设备/SDK 不支持该开关」并跳过）
  4) 依次校验（每条独立 record）：
     ① setParam("TRANSLATE_IMU","False") 返回 OK 且回读 == "False"
     ② setParam("TRANSLATE_IMU","True")  返回 OK 且回读 == "True"
     ③ setParam("TRANSLATE_IMU","abc")   被拒绝（Error 开头/抛异常/<），
        且回读仍保持 "True"（状态未被破坏）
     ④ 还原测前原值：setParam 返回 OK 且回读 == 原值
  5) 结束：断开连接

说明：
  TRANSLATE_IMU 是控制器级参数（SensorControllerInstance.setParam/getParam），
  不是 SensorProfile 的流参数；SDK 1.5.0 实测默认值为 "True"（拆分）。
  本用例只管开关本身（get/set/非法值/还原）；切换后的数据投递形态由
  DATA-FUNC-016（聚合模式）与 DATA-FUNC-010（拆分模式）覆盖。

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

TRANSLATE_KEY = "TRANSLATE_IMU"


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


def _is_error(txt):
    """返回是否表示被拒绝/出错：Error 开头 / 抛异常开头 / '<' 开头。"""
    if not isinstance(txt, str):
        return False
    return txt.startswith("Error") or txt.startswith("抛异常") or txt.startswith("<")


def _imu_capability(spec):
    """从 spec 读取 NTF_IMU 能力：返回 (supported, channels)。"""
    cap = (spec.get("streams") or {}).get("NTF_IMU") or {}
    channels = int(cap.get("channels") or 0)
    return bool(cap.get("supported") is True and channels > 0), channels


def _get_ctrl_param(ctrl, key):
    try:
        return ctrl.getParam(key)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def _set_ctrl_param(ctrl, key, value):
    try:
        return ctrl.setParam(key, value)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("PARAM-FUNC-015 TRANSLATE_IMU 开关 get/set、非法值拒绝与还原（控制器级）", flush=True)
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

    # 能力判定：设备有 IMU（spec 声明 NTF_IMU）才验证该开关
    imu_supported, imu_channels = _imu_capability(spec)
    print(f"\n[能力] spec.streams.NTF_IMU：supported={imu_supported} channels={imu_channels}", flush=True)
    if not imu_supported:
        record(results, f"{TRANSLATE_KEY} 开关校验（spec 能力判定）", None,
               "spec 声明 NTF_IMU（supported 且 channels>0）时校验开关",
               "spec 未声明 NTF_IMU 能力（不支持，跳过）")
        print("[SKIP] spec 未声明 NTF_IMU 能力，本用例不适用，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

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
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True,
           "init() 返回 True", f"init() -> {init_txt}")

    # 读取测前原值
    print(f"\n[读取] getParam({TRANSLATE_KEY!r}) ...", flush=True)
    original = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[读取] getParam({TRANSLATE_KEY!r}) -> {original!r}", flush=True)
    if _is_error(original):
        record(results, f"读取测前 {TRANSLATE_KEY}", None,
               f'ctrl.getParam("{TRANSLATE_KEY}") 返回 "True"/"False"',
               f"被拒绝：{original}（设备/SDK 不支持该开关，跳过）")
        print("[SKIP] 设备/SDK 不支持 TRANSLATE_IMU 开关，跳过开关校验", flush=True)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

    valid_orig = original in ("True", "False")
    record(results, f"测前 {TRANSLATE_KEY} 值为有效状态", valid_orig,
           'getParam 返回 "True" 或 "False"', f"原值={original!r}")
    restore = original if valid_orig else "True"

    # ① False（聚合）
    print(f"\n[设置] setParam({TRANSLATE_KEY!r}, 'False') ...", flush=True)
    ret = _set_ctrl_param(ctrl, TRANSLATE_KEY, "False")
    print(f"[设置] setParam({TRANSLATE_KEY!r}, 'False') -> {ret!r}", flush=True)
    record(results, f"{TRANSLATE_KEY}=False setParam 返回 OK", ret == "OK",
           f'setParam("{TRANSLATE_KEY}", "False") 返回 "OK"', f"返回 {ret!r}")
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[回读] getParam({TRANSLATE_KEY!r}) -> {rb!r}", flush=True)
    record(results, f"{TRANSLATE_KEY}=False 回读一致", str(rb) == "False",
           f'getParam("{TRANSLATE_KEY}") == "False"', f"getParam={rb!r}")

    # ② True（拆分）
    print(f"\n[设置] setParam({TRANSLATE_KEY!r}, 'True') ...", flush=True)
    ret = _set_ctrl_param(ctrl, TRANSLATE_KEY, "True")
    print(f"[设置] setParam({TRANSLATE_KEY!r}, 'True') -> {ret!r}", flush=True)
    record(results, f"{TRANSLATE_KEY}=True setParam 返回 OK", ret == "OK",
           f'setParam("{TRANSLATE_KEY}", "True") 返回 "OK"', f"返回 {ret!r}")
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[回读] getParam({TRANSLATE_KEY!r}) -> {rb!r}", flush=True)
    record(results, f"{TRANSLATE_KEY}=True 回读一致", str(rb) == "True",
           f'getParam("{TRANSLATE_KEY}") == "True"', f"getParam={rb!r}")

    # ③ 非法值被拒绝且状态不变
    print(f"\n[非法值] setParam({TRANSLATE_KEY!r}, 'abc') ...", flush=True)
    ret = _set_ctrl_param(ctrl, TRANSLATE_KEY, "abc")
    print(f"[非法值] setParam({TRANSLATE_KEY!r}, 'abc') -> {ret!r}", flush=True)
    rejected = _is_error(ret)
    record(results, f"{TRANSLATE_KEY} 非法值被拒绝", rejected,
           "返回 Error 开头 / 抛异常 / < 开头",
           f"返回 {ret!r}")
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[非法值后回读] getParam({TRANSLATE_KEY!r}) -> {rb!r}", flush=True)
    record(results, f"{TRANSLATE_KEY} 非法值后状态不变", str(rb) == "True",
           '非法值被拒后回读仍为 "True"', f"getParam={rb!r}")

    # ④ 还原测前原值
    print(f"\n[还原] setParam({TRANSLATE_KEY!r}, {restore!r}) ...", flush=True)
    ret = _set_ctrl_param(ctrl, TRANSLATE_KEY, restore)
    print(f"[还原] setParam({TRANSLATE_KEY!r}, {restore!r}) -> {ret!r}", flush=True)
    record(results, f"还原测前 {TRANSLATE_KEY} 值返回 OK", ret == "OK",
           f'setParam("{TRANSLATE_KEY}", "{restore}") 返回 "OK"', f"返回 {ret!r}")
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[还原回读] getParam({TRANSLATE_KEY!r}) -> {rb!r}", flush=True)
    record(results, f"还原后 {TRANSLATE_KEY} 回读一致", str(rb) == str(restore),
           f'getParam("{TRANSLATE_KEY}") == "{restore}"', f"getParam={rb!r}")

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
