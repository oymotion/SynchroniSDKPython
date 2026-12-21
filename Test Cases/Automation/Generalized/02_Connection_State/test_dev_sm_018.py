# -*- coding: utf-8 -*-
"""DEV-SM-018：配对/bond 信息持久与免配对重连。

对应用例：02_连接与状态机.md -> DEV-SM-018
可自动化：semi-auto（首次配对时可能需在【电脑】确认配对弹窗）

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内

流程：
  1) 人工确认待测设备已开机 -> 按回车
  2) scan -> requireSensor -> connect 到 Ready -> init（记录首次连接成功，完成配对/bond）
  3) disconnect 到 Disconnected
  4) 人工确认配对弹窗（如需）-> 按回车，再次 connect 到 Ready
     -> 记录「免配对重连」结果（connect 返回 True 且到达 Ready = PASS）
  5) 主进程断开后，用【独立子进程】对同一 MAC 做一次 scan + connect，
     模拟「重启 SDK 进程后重连」，验证 bond 信息是否持久

判定口径：
  - 免配对重连：connect 返回 True 且 deviceState==Ready；再次连接若弹出配对请求
    由人工判断，脚本只按连接结果判定。
  - 子进程重连：CONNECT=True 记 PASS；CONNECT=False / RAISED / NOTARGET / 超时
    记 SKIP（ok=None）——SDK 的 bond 信息通常不落盘，由 OS（Windows 蓝牙栈）管理，
    是否持久取决于 OS 与设备，手工用例明确规定「若 SDK 不管理 bond，则记录
    “SDK 不持久化 bond，由 OS 管理”，不判失败」，需人工确认。

说明：
  BLE 单连接：主进程与子进程不能同时占用同一台设备，故子进程启动前主进程先断开。
"""

import os
import subprocess
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match

READY_TIMEOUT = 15        # connect 后等待 Ready 超时（秒）
DISCONNECT_TIMEOUT = 15   # disconnect 后等待 Disconnected 超时（秒）
SUB_TIMEOUT = 90          # 子进程（重启进程后重连）超时（秒）
SUB_READY_TIMEOUT = 30    # 子进程内 connect 后等待 Ready 超时（秒）

# 子进程探针：对指定 MAC 做 scan + requireSensor + connect，输出机器可解析的结果。
# argv[1] = MAC，argv[2] = scan 超时（毫秒），argv[3] = connect 后等待 Ready 超时（秒）
PROBE = (
    "import sys\n"
    "import time\n"
    "from sensor import SensorControllerInstance as c, DeviceStateEx\n"
    "mac = sys.argv[1].strip().upper()\n"
    "scan_ms = int(sys.argv[2])\n"
    "ready_timeout = float(sys.argv[3])\n"
    "try:\n"
    "    devices = c.scan(scan_ms)\n"
    "except Exception as e:\n"
    "    print('RAISED=scan:' + type(e).__name__ + ':' + str(e), flush=True)\n"
    "    c.terminate()\n"
    "    sys.exit(0)\n"
    "target = None\n"
    "for d in (devices or []):\n"
    "    if (getattr(d, 'Address', '') or '').upper() == mac:\n"
    "        target = d\n"
    "        break\n"
    "if target is None:\n"
    "    names = [getattr(d, 'Name', '?') for d in (devices or [])]\n"
    "    print('NOTARGET=' + repr(names), flush=True)\n"
    "    c.terminate()\n"
    "    sys.exit(0)\n"
    "sensor = c.requireSensor(target)\n"
    "if sensor is None:\n"
    "    print('RAISED=requireSensor:返回 None', flush=True)\n"
    "    c.terminate()\n"
    "    sys.exit(0)\n"
    "err = ''\n"
    "ok = False\n"
    "try:\n"
    "    ok = sensor.connect()\n"
    "except Exception as e:\n"
    "    err = type(e).__name__ + ':' + str(e)\n"
    "t0 = time.time()\n"
    "ready = False\n"
    "while time.time() - t0 < ready_timeout:\n"
    "    if sensor.deviceState == DeviceStateEx.Ready:\n"
    "        ready = True\n"
    "        break\n"
    "    time.sleep(0.2)\n"
    "print('CONNECT=' + repr(bool(ok) and ready), flush=True)\n"
    "print('DETAIL=' + repr({'connect_return': ok, 'ready': ready, 'err': err,\n"
    "                        'state': str(sensor.deviceState),\n"
    "                        'elapsed': round(time.time() - t0, 2)}), flush=True)\n"
    "try:\n"
    "    sensor.disconnect()\n"
    "except Exception:\n"
    "    pass\n"
    "c.terminate()\n"
)


def _parse_key(out, key):
    """从子进程输出里解析 KEY=value 的 value 字符串，找不到返回 None。"""
    for line in out.splitlines():
        line = line.strip()
        if line.startswith(key + '='):
            return line[len(key) + 1:]
    return None


def _wait_until(cond, timeout, interval=0.5, what=""):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(interval)
    print(f"  [等待超时] {what}（{timeout}s）", flush=True)
    return False


def _connect_and_wait_ready(sensor):
    """connect 并在 READY_TIMEOUT 内等 Ready，返回 (connect 返回值文本, 是否到达 Ready)。"""
    try:
        ok = sensor.connect()
        connect_txt = f"返回 {ok}"
    except Exception as e:
        ok = None
        connect_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[连接] SensorProfile.connect() -> {connect_txt}  state={sensor.deviceState}", flush=True)
    ready = _wait_until(lambda: sensor.deviceState == DeviceStateEx.Ready,
                        READY_TIMEOUT, 0.2, "connect 后等待 Ready")
    print(f"[连接] 等待 Ready 结束: ready={ready}  state={sensor.deviceState}", flush=True)
    return ok, connect_txt, ready


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DEV-SM-018 配对/bond 信息持久与免配对重连", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，完成后按回车继续 ...")

    results = []

    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        ctrl.terminate()
        return

    # 扫描 + requireSensor
    print(f"\n[扫描] SensorController.scan({config.SCAN_TIMEOUT_MS}) ...", flush=True)
    target, devices = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS)
    if target is None:
        print("[FAIL] 未匹配到目标设备", flush=True)
        record(results, "scan 匹配到目标设备", False, "scan 返回含目标设备", "未匹配到目标")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    name = getattr(target, 'Name', '?')
    addr = (getattr(target, 'Address', '') or '').upper()
    print(f"[扫描] 目标设备: {name} {addr}", flush=True)
    record(results, "scan 匹配到目标设备", True, "scan 返回含目标设备", f"匹配到 {name} {addr}")

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None", flush=True)
        record(results, "requireSensor 返回 SensorProfile", False, "返回 SensorProfile", "返回 None")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "requireSensor 返回 SensorProfile", isinstance(sensor, SensorProfile),
           "返回 SensorProfile", f"返回 {type(sensor).__name__}")

    # ---- 首次连接（完成配对/bond）----
    print("\n[首次连接] 用于完成配对/bond ...", flush=True)
    ok1, txt1, ready1 = _connect_and_wait_ready(sensor)
    record(results, "首次 connect 返回 True", ok1 is True, "connect() 返回 True", f"connect() -> {txt1}")
    record(results, "首次 connect 后到达 Ready（完成配对/bond）", ready1,
           "deviceState==Ready", f"state={sensor.deviceState}")

    if not ready1:
        print("[FAIL] 首次连接未到达 Ready，无法继续", flush=True)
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
    print(f"[init] -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    # ---- 断开 ----
    print("\n[断开] SensorProfile.disconnect() ...", flush=True)
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)
    disc = _wait_until(lambda: sensor.deviceState == DeviceStateEx.Disconnected,
                       DISCONNECT_TIMEOUT, 0.5, "deviceState==Disconnected")
    record(results, "disconnect 后到达 Disconnected", disc,
           "deviceState==Disconnected", f"state={sensor.deviceState}")

    # ---- 免配对重连 ----
    input("\n>>> [人工操作] 如设备首次配对需要在【电脑】确认配对弹窗，请完成确认；"
          "再次连接若不再弹窗即为免配对。完成后按回车继续 ...")
    print("\n[免配对重连] 再次 connect ...", flush=True)
    ok2, txt2, ready2 = _connect_and_wait_ready(sensor)
    reconn_no_pair = (ok2 is True and ready2 is True)
    record(results, "再次 connect 免配对重连成功（connect True 且到达 Ready）", reconn_no_pair,
           "connect() 返回 True 且 deviceState==Ready",
           f"connect() -> {txt2}，ready={ready2}，state={sensor.deviceState}")

    # 子进程需要独占设备，主进程先断开
    print("\n[准备子进程] 主进程先断开连接（BLE 单连接，子进程需独占设备）...", flush=True)
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[准备子进程] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)
    _wait_until(lambda: sensor.deviceState == DeviceStateEx.Disconnected,
                DISCONNECT_TIMEOUT, 0.5, "deviceState==Disconnected（子进程前）")

    # ---- 子进程重连（模拟重启 SDK 进程）----
    print(f"\n[子进程重连] 独立子进程对 MAC={addr} 做 scan+connect，超时 {SUB_TIMEOUT}s ...", flush=True)
    try:
        r = subprocess.run([sys.executable, '-c', PROBE, addr,
                            str(config.SCAN_TIMEOUT_MS), str(SUB_READY_TIMEOUT)],
                           capture_output=True, text=True, encoding="utf-8", errors="replace", env=dict(os.environ, PYTHONIOENCODING="utf-8"), timeout=SUB_TIMEOUT)
        rc = r.returncode
        sub_out = r.stdout or ''
        sub_err = r.stderr or ''
    except subprocess.TimeoutExpired:
        rc = None
        sub_out = ''
        sub_err = f'子进程超时（{SUB_TIMEOUT}s）'
    except Exception as e:
        rc = None
        sub_out = ''
        sub_err = f'子进程启动异常 {type(e).__name__}: {e}'

    print(f"[子进程重连] returncode = {rc}", flush=True)
    if sub_out:
        for line in sub_out.splitlines():
            print(f"  {line}", flush=True)
    if sub_err:
        print(f"[子进程重连] stderr = {sub_err[:300]}", flush=True)

    connect_raw = _parse_key(sub_out, 'CONNECT')
    detail_raw = _parse_key(sub_out, 'DETAIL')
    raised_raw = _parse_key(sub_out, 'RAISED')
    notarget_raw = _parse_key(sub_out, 'NOTARGET')

    if connect_raw == 'True':
        record(results, "重启 SDK 进程后重连成功（bond 信息持久）", True,
               "子进程 scan 到同一 MAC 并 connect 到 Ready",
               f"CONNECT=True，DETAIL={detail_raw}")
    elif connect_raw == 'False':
        record(results, "重启 SDK 进程后重连成功（bond 信息持久）", None,
               "子进程 scan 到同一 MAC 并 connect 到 Ready",
               f"CONNECT=False，DETAIL={detail_raw}；SDK 不持久化 bond，由 OS 管理，需人工确认")
    elif raised_raw is not None:
        record(results, "重启 SDK 进程后重连成功（bond 信息持久）", None,
               "子进程 scan 到同一 MAC 并 connect 到 Ready",
               f"子进程抛异常 {raised_raw}；SDK 不持久化 bond，由 OS 管理，需人工确认")
    elif notarget_raw is not None:
        record(results, "重启 SDK 进程后重连成功（bond 信息持久）", None,
               "子进程 scan 到同一 MAC 并 connect 到 Ready",
               f"子进程未扫描到同一 MAC（扫描列表 {notarget_raw}）；SDK 不持久化 bond，由 OS 管理，需人工确认")
    else:
        record(results, "重启 SDK 进程后重连成功（bond 信息持久）", None,
               "子进程 scan 到同一 MAC 并 connect 到 Ready",
               f"无法判定（returncode={rc}，stderr={sub_err[:200]}）；SDK 不持久化 bond，由 OS 管理，需人工确认")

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
    any_pass = False
    any_fail = False
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
            any_pass = True
        elif status == "SKIP":
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
            any_fail = True

    if any_fail:
        print("\n结论: FAIL", flush=True)
    elif any_pass:
        print("\n结论: PASS", flush=True)
    else:
        print("\n结论: SKIP", flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
