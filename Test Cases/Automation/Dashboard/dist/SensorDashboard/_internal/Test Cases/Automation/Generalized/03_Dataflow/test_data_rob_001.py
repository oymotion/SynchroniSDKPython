# -*- coding: utf-8 -*-
"""DATA-ROB-001：init 重复调用幂等。

对应用例：03_数据流.md -> DATA-ROB-001
可自动化：auto（设备上电、在范围内为运行前置，测试中无需人工动作）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready
  2) 首次 init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)，
     记录返回值与 hasInited
  3) 紧接着重复 init 两次（第二次、第三次），每次同样记录返回值与 hasInited
  4) 断言：
     - 首次 init 返回 True
     - 重复 init 不抛异常、进程不崩溃
     - 重复 init 返回后 hasInited 仍为 True（初始化状态不丢失）
     重复 init 的"返回 False（拒绝重复初始化）"或"返回 True（幂等重入）"都属
     可接受实现，仅记录实际值，不据此判 FAIL

说明：
  本用例只校验「重复 init 幂等」这一健壮性口径：不崩溃、不抛异常、hasInited 状态一致，
  目的是防止重复 init 导致资源重复分配或状态错乱。重复 init 的具体返回值 README 未规定，
  属 SDK 实现细节，故只记录不判定。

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


def _has_inited(sensor):
    """安全读取 hasInited（属性不存在时返回 None，避免脚本崩溃）。"""
    try:
        return sensor.hasInited
    except Exception as e:
        print(f"[info] 读取 hasInited 抛异常 {type(e).__name__}: {e}", flush=True)
        return None


def _call_init(sensor, package_sample_count, power_refresh_interval_ms):
    """调用一次 init，返回 (返回值, 文案, 是否抛异常)。"""
    try:
        ret = sensor.init(package_sample_count, power_refresh_interval_ms)
        return ret, f"返回 {ret}", False
    except Exception as e:
        return None, f"抛异常 {type(e).__name__}: {e}", True


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-ROB-001 init 重复调用幂等", flush=True)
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

    # ---- 首次 init ----
    print(f"\n[init 1/3] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, "
          f"{config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    ret1, txt1, raised1 = _call_init(sensor, config.PACKAGE_SAMPLE_COUNT,
                                     config.POWER_REFRESH_INTERVAL_MS)
    inited1 = _has_inited(sensor)
    print(f"[init 1/3] init() -> {txt1}  hasInited={inited1}", flush=True)
    record(results, "首次 init 返回 True", ret1 is True, "init() 返回 True",
           f"init() -> {txt1}  hasInited={inited1}")

    # ---- 重复 init：第二次、第三次 ----
    repeat_raised = False
    repeat_inited_ok = True
    for round_no in (2, 3):
        print(f"\n[init {round_no}/3] 重复调用 init({config.PACKAGE_SAMPLE_COUNT}, "
              f"{config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
        ret, txt, raised = _call_init(sensor, config.PACKAGE_SAMPLE_COUNT,
                                      config.POWER_REFRESH_INTERVAL_MS)
        inited = _has_inited(sensor)
        print(f"[init {round_no}/3] init() -> {txt}  hasInited={inited}", flush=True)
        if raised:
            repeat_raised = True
        if inited is not True:
            repeat_inited_ok = False
        # 重复 init 的返回值：False/True 都可接受，仅记录实际值（不判 FAIL）
        record(results, f"第 {round_no} 次 init 返回值（仅记录，不判失败）", None,
               "重复 init 返回 False（拒绝）或 True（幂等重入）均可接受",
               f"返回 {ret}  hasInited={inited}")

    record(results, "重复 init 不抛异常", not repeat_raised,
           "重复 init 不抛异常、进程不崩溃", "未抛异常" if not repeat_raised else "重复 init 抛异常")
    record(results, "重复 init 后 hasInited 仍为 True", repeat_inited_ok,
           "重复 init 返回后 hasInited == True", f"hasInited={_has_inited(sensor)}")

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
    fail_count = 0
    skip_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            skip_count += 1
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            fail_count += 1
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
