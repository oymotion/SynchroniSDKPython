# -*- coding: utf-8 -*-
"""DEV-SM-017：onAutoReconnectingStateChange 回调触发（sensor, is_auto_reconnecting）。

对应用例：02_连接与状态机.md -> DEV-SM-017
可自动化：semi-auto（需人工断电/移出范围，再恢复供电/移回范围）

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内

流程：
  1) 人工确认待测设备已开机 -> 按回车
  2) scan -> requireSensor -> autoReconnect=True
  3) connect 到 Ready -> init -> startDataNotification 起流
  4) 注册 onAutoReconnectingStateChange（签名 (sensor, is_auto_reconnecting)）
  5) 人工断电/移出范围 -> 观察断链
  6) 人工恢复供电/移回范围 -> 断言设备已真正连上（deviceState==Ready 且保持
     READY_STABLE_SECONDS 稳定，排除设备刚上电时的瞬时 Ready）
  7) 断言回调 (sensor, True) 与 (sensor, False) 各至少一次
     （Ready 后在观察窗内继续等 False，避免收尾晚于 Ready 导致误判；同时采集 onErrorCallback）

说明：
  SDK 1.4.4 新增 onAutoReconnectingStateChange / on_auto_reconnecting_state_change，
  在自动重连开始/结束时通知上层，与 isAutoReconnecting 查询互补。
"""

import os
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
from common import record, scan_and_match

DISCONNECT_TIMEOUT = 60   # 断链检测超时（秒）
RECONNECT_TIMEOUT = 120   # 自动重连恢复超时（秒）
READY_STABLE_SECONDS = 5  # Ready 稳定性观察窗（秒）：连续保持这么久才算真正恢复
AR_CLEAR_TIMEOUT = 90     # Ready 后等待 (sensor, False) 回调的观察窗（秒）
TRANSFER_RECOVER_TIMEOUT = 20  # Ready 后等待数据流恢复（isDataTransfering==True）的超时（秒）
POLL_INTERVAL = 0.2       # 轮询间隔（秒）
PROBE_SCAN_TIMEOUT = 60      # 重连失败后取证扫描超时（秒）


def _wait_until(cond, timeout, interval=0.5, what=""):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(interval)
    print(f"  [等待超时] {what}（{timeout}s）", flush=True)
    return False


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DEV-SM-017 onAutoReconnectingStateChange 回调触发（sensor, is_auto_reconnecting）", flush=True)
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

    # scan + requireSensor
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

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None", flush=True)
        record(results, "requireSensor 返回 SensorProfile", False, "返回 SensorProfile", "返回 None")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "requireSensor 返回 SensorProfile", isinstance(sensor, SensorProfile),
           "返回 SensorProfile", f"返回 {type(sensor).__name__}")

    sensor.autoReconnect = True
    print(f"[检查] SensorProfile.autoReconnect = {sensor.autoReconnect}", flush=True)

    # 注册回调（在连接后、起流前注册，覆盖完整重连过程）
    events = []
    ar_events = []    # 相对时间线：[(时间戳, is_auto_reconnecting)]
    state_events = []  # [(时间戳, DeviceStateEx值)] — 用回调抓状态转变，轮询可能跳过 Connected

    def on_state(s, st):
        now = time.time()
        state_events.append((now, st))
        print(f"  [状态回调] {time.strftime('%H:%M:%S')} → {st}", flush=True)

    sensor.onStateChanged = on_state

    def on_ar_state(s, is_auto_reconnecting):
        events.append((s, is_auto_reconnecting))
        ar_events.append((time.time(), is_auto_reconnecting))
        pname = getattr(getattr(s, 'BLEDevice', None), 'Name', '?')
        print(f"  [SensorProfile.onAutoReconnectingStateChange] sensor={pname} is_auto_reconnecting={is_auto_reconnecting}", flush=True)

    sensor.onAutoReconnectingStateChange = on_ar_state

    # 诊断用：采集 onErrorCallback 错误字符串。
    # 自动重连在 SDK 内部线程执行，失败不会向用户线程抛异常，只会走错误回调
    errors = []

    def on_error(s, reason):
        errors.append((time.time(), reason))
        print(f"  [错误回调] {time.strftime('%H:%M:%S')} onErrorCallback reason={reason!r}", flush=True)

    sensor.onErrorCallback = on_error

    # connect 到 Ready
    print("\n[连接] SensorProfile.connect() ...", flush=True)
    try:
        ok = sensor.connect()
        connect_txt = f"返回 {ok}"
    except Exception as e:
        ok = None
        connect_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[连接] SensorProfile.connect() -> {connect_txt}  state={sensor.deviceState}", flush=True)
    record(results, "SensorProfile.connect 返回 True", ok is True, "connect() 返回 True", f"connect() -> {connect_txt}")

    _wait_until(lambda: sensor.deviceState == DeviceStateEx.Ready, 10, 0.2, "connect 后等待 Ready")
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

    # init + 起流
    print(f"\n[init] SensorProfile.init(...) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    print("[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] -> {start_txt}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    # 阶段 1：人工断电，观察断链
    input("\n>>> [人工操作] 请【关闭】待测设备电源（或移出蓝牙范围），完成后按回车继续 ...")
    print(f"\n[等待断链] 最多 {DISCONNECT_TIMEOUT}s ...", flush=True)
    state_disconnected = _wait_until(lambda: sensor.deviceState == DeviceStateEx.Disconnected,
                                     DISCONNECT_TIMEOUT, 0.5, "deviceState==Disconnected")
    t_disc = time.time()   # 断链时刻（重连时间线基准）
    record(results, "断链后 deviceState==Disconnected", state_disconnected,
           "deviceState==Disconnected", f"state={sensor.deviceState}")

    # 阶段 2：人工恢复，观察回调 + 记录状态转变时刻
    input("\n>>> [人工操作] 请【重新开启】待测设备电源（或移回范围），完成后按回车继续 ...\n"
          ">>> （若按回车前设备已自动恢复也照常回车，时间线按断链时刻计算）")
    print(f"\n[等待自动重连] 最多 {RECONNECT_TIMEOUT}s，用回调抓状态转变（计时基准=断链时刻）...", flush=True)

    t0 = t_disc          # 时间线基准 = 断链时刻（操作员可能在上电后、回车前就已完成重连）
    t_obs = time.time()  # 观察窗口起点（回车后），避免人工耗时挤占 RECONNECT_TIMEOUT

    t_connected = None
    t_ready = None
    ready_since = None    # 当前连续处于 Ready 的起点（稳定性判定用）
    last_state_count = 0
    while time.time() - t_obs < RECONNECT_TIMEOUT:
        elapsed = time.time() - t0
        now_state = sensor.deviceState

        # 用回调抓新状态（只处理 t0 之后的，过滤历史）
        if len(state_events) > last_state_count:
            for ev_ts, ev_st in state_events[last_state_count:]:
                if ev_ts < t0:
                    continue
                rel = round(ev_ts - t0, 2)
                print(f"  [断链后 {rel:6.2f}s] [回调抓] state={ev_st}", flush=True)
                if ev_st == DeviceStateEx.Connected and t_connected is None:
                    t_connected = ev_ts
                    print(f"  [捕获] ★ t_connected = 断链后 {rel:.2f}s（来自回调）", flush=True)
                if ev_st == DeviceStateEx.Ready and t_ready is None:
                    t_ready = ev_ts
                    print(f"  [捕获] ★ t_ready = 断链后 {rel:.2f}s（来自回调）", flush=True)
            last_state_count = len(state_events)

        # Ready 需保持 READY_STABLE_SECONDS 才算真正恢复：设备刚上电时会出现
        # 「连上 → Ready → 几秒后被固件重启踢掉」的瞬时 Ready，一见 Ready 就判成功会误报
        if now_state == DeviceStateEx.Ready:
            if ready_since is None:
                ready_since = time.time()
                if t_ready is None:
                    t_ready = ready_since
                    print(f"  [轮询兜底] t_ready = 断链后 {elapsed:.2f}s", flush=True)
                print(f"  [稳定性观察] 出现 Ready，保持观察 {READY_STABLE_SECONDS}s ...", flush=True)
        elif ready_since is not None:
            print(f"  [稳定性观察] Ready 仅维持 {time.time() - ready_since:.2f}s 后变为 {now_state}，"
                  f"判定为瞬时 Ready，继续等待重连", flush=True)
            ready_since = None

        if ready_since is not None and time.time() - ready_since >= READY_STABLE_SECONDS:
            print(f"  [稳定性观察] Ready 已稳定 {time.time() - ready_since:.2f}s，判定重连恢复", flush=True)
            break
        time.sleep(0.2)
    else:
        print(f"\n[超时] {RECONNECT_TIMEOUT}s 内未获得稳定 Ready（deviceState 仍为 {sensor.deviceState}）", flush=True)

    ready_stable = (ready_since is not None
                    and time.time() - ready_since >= READY_STABLE_SECONDS)
    reconnected = (sensor.deviceState == DeviceStateEx.Ready and ready_stable)
    state_timeline_filtered = [(round(ts - t0, 2), st) for ts, st in state_events if ts >= t0]
    print(f"\n[状态回调时间线(t0之后)] {state_timeline_filtered!r}", flush=True)
    print(f"[状态耗时]", flush=True)
    if t_connected is not None:
        print(f"  断链 → Connected : {t_connected - t0:.2f}s", flush=True)
    else:
        print(f"  断链 → Connected : 未被回调捕获（SDK 可能跳过了 Connected）", flush=True)
    if t_ready is not None:
        if t_connected is not None:
            print(f"  Connected → Ready    : {t_ready - t_connected:.2f}s", flush=True)
        else:
            print(f"  Connected → Ready    : 无法计算（未捕获 Connected）", flush=True)
        print(f"  断链 → Ready      : {t_ready - t0:.2f}s", flush=True)
    else:
        print(f"  Ready : 未到达", flush=True)
    print(f"[恢复] deviceState={sensor.deviceState}  收到 {len(events)} 次重连回调 events={[v for _, v in events]!r}", flush=True)
    stable_txt = (f"，Ready 未稳定满 {READY_STABLE_SECONDS}s"
                  if ready_since is not None else "，未出现 Ready")
    record(results, "自动重连后设备真正连上（deviceState==Ready）", reconnected,
           f"deviceState==Ready 且保持 {READY_STABLE_SECONDS}s",
           f"state={sensor.deviceState}{stable_txt}")

    # 重连成功不能只看 deviceState==Ready：Ready 后 SDK 仍需重放 init/setParam/startDataNotification，
    # 数据流恢复才是链路真的可用的证据（与 DEV-SM-008 口径一致）。
    if reconnected:
        print(f"\n[起流] 重连恢复后显式 startDataNotification() ...", flush=True)
        try:
            sret2 = sensor.startDataNotification()
            print(f"[起流] -> 返回 {sret2}", flush=True)
        except Exception as e:
            sret2 = None
            print(f"[起流] -> 抛异常 {type(e).__name__}: {e}", flush=True)

        print(f"\n[等待恢复起流] 最多 {TRANSFER_RECOVER_TIMEOUT}s ...", flush=True)
        transfer_recovered = _wait_until(lambda: sensor.isDataTransfering is True,
                                         TRANSFER_RECOVER_TIMEOUT, 0.5, "isDataTransfering 恢复为 True")
        print(f"[恢复起流] isDataTransfering = {sensor.isDataTransfering}", flush=True)
        record(results, "重连后数据流恢复（isDataTransfering==True）", transfer_recovered,
               "isDataTransfering == True", f"isDataTransfering == {sensor.isDataTransfering}")
    else:
        record(results, "重连后数据流恢复（isDataTransfering==True）", None,
               "isDataTransfering == True", "未恢复 Ready，跳过")

    # 诊断探针：Ready 只是链路恢复的起点，(sensor, False) 可能稍后才到，
    # 不能一看到 Ready 就立刻数回调（原生层收尾晚于 Ready 会误判）。
    false_delay = None
    if reconnected and not any(v is False for _, v in events):
        print(f"\n[诊断] Ready 后继续等待回调 (sensor, False)，最多 {AR_CLEAR_TIMEOUT}s ...", flush=True)
        ready_t = time.time()
        seen_state = len(state_events)
        while time.time() - ready_t < AR_CLEAR_TIMEOUT:
            # 观察窗内记录状态变化：再次掉线说明 Ready 只是暂时的，不是真正恢复
            if len(state_events) > seen_state:
                for ev_ts, ev_st in state_events[seen_state:]:
                    print(f"  [诊断] 等待 False 期间状态回调 → {ev_st}"
                          f"（Ready 后 {ev_ts - ready_t:.2f}s）", flush=True)
                seen_state = len(state_events)
            if any(v is False for _, v in events):
                false_delay = time.time() - ready_t
                print(f"  [诊断] Ready 后 {false_delay:.2f}s 收到 (sensor, False)", flush=True)
                break
            time.sleep(POLL_INTERVAL)
        if false_delay is None:
            print(f"  [诊断] {AR_CLEAR_TIMEOUT}s 内仍未收到 (sensor, False)"
                  f"（当前 state={sensor.deviceState}，isDataTransfering={sensor.isDataTransfering}）", flush=True)

    saw_true = any(v is True for _, v in events)
    saw_false = any(v is False for _, v in events)
    all_profile = all(isinstance(s, SensorProfile) for s, _ in events) if events else False
    print(f"  [诊断] 回调时间线 {[v for _, v in ar_events]!r}"
          f"  onError={[r for _, r in errors]!r}", flush=True)

    record(results, "回调收到 is_auto_reconnecting==True", saw_true,
           "重连开始时回调 (sensor, True)", f"events={[v for _, v in events]!r}")
    if saw_false:
        false_actual = f"events={[v for _, v in events]!r}"
        if false_delay is not None:
            false_actual += f"（Ready 后 {false_delay:.2f}s 收到 False）"
    else:
        false_actual = (f"events={[v for _, v in events]!r}"
                        f"（{AR_CLEAR_TIMEOUT}s 内未收到；onError={[r for _, r in errors]!r}）")
    record(results, "回调收到 is_auto_reconnecting==False", saw_false,
           "重连结束时回调 (sensor, False)", false_actual)
    record(results, "回调 sensor 参数为 SensorProfile 实例", all_profile,
           "sensor 参数为 SensorProfile 实例", f"events 数量={len(events)}")

    # 诊断取证：重连失败后确认设备是否仍可被发现（具备重连条件）
    if not reconnected or sensor.deviceState != DeviceStateEx.Ready:
        print(f"\n[诊断] 重连未恢复，取证：scan 确认设备是否仍可被发现（最多 {PROBE_SCAN_TIMEOUT}s）...", flush=True)
        probe_cost = None
        t_probe = time.time()
        while time.time() - t_probe < PROBE_SCAN_TIMEOUT:
            try:
                found, _devices = scan_and_match(ctrl, scan_ms=2000)
            except Exception as e:
                found = None
                print(f"  [诊断][scan] 抛异常 {type(e).__name__}: {e}", flush=True)
            if found is not None:
                probe_cost = time.time() - t_probe
                print(f"  [诊断] 设备仍可被发现 {getattr(found, 'Name', '?')} {getattr(found, 'Address', '?')}"
                      f"（{probe_cost:.1f}s）→ 设备具备重连条件，SDK 未再尝试重连", flush=True)
                break
            time.sleep(1)
        record(results, "重连失败后设备仍可被发现（具备重连条件）",
               True if probe_cost is not None else None,
               "scan 能发现目标设备（证明失败与设备可用性无关）",
               f"耗时 {probe_cost:.1f}s" if probe_cost is not None else f"{PROBE_SCAN_TIMEOUT}s 内未发现，无法取证")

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
