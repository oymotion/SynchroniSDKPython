# -*- coding: utf-8 -*-
"""DEV-SM-016：isAutoReconnecting 属性反映重连过程。

对应用例：02_连接与状态机.md -> DEV-SM-016
  （gForceUltra / gForceMax / OB6000C 为 DEV-SM-016；Cerelax Pro 同内容为 DEV-SM-021）
可自动化：semi-auto（需人工断电/移出范围，再恢复供电/移回范围）

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内

流程：
  1) 人工确认待测设备已开机 -> 按回车
  2) scan -> requireSensor -> autoReconnect=True
  3) connect 到 Ready -> init -> startDataNotification 起流
  4) 人工断电/移出范围 -> 观察断链（deviceState==Disconnected）
  5) 自动重连窗口内持续读 isAutoReconnecting -> 期望 True
  6) 人工恢复供电/移回范围 -> 等待恢复 Ready
  7) 恢复 Ready 后再读 isAutoReconnecting -> 期望 False

判定口径（严格按规格两条预期）：
  - 重连窗口内 isAutoReconnecting==True：只认属性读数。
    人工恢复供电的耗时不可控，故从断链时刻起用后台线程持续采样该属性，
    避免「用户按回车太晚、重连已完成」时漏采。
  - 恢复后 isAutoReconnecting==False：Ready 后继续读属性，允许 SDK 在
    Ready 后重放 init/setParam/startDataNotification 期间短暂仍为 True。
  - Ready 需稳定保持 READY_STABLE_SEC 秒才算「恢复」：重连中途可能先到 Ready，
    几秒后会话重放失败再次掉线，此时继续等下一次重连。
"""

import os
import sys
import threading
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
from common import record, scan_and_match

DISCONNECT_TIMEOUT = 60   # 断链检测超时（秒）
RECONNECT_TIMEOUT = 120   # 自动重连恢复超时（秒）
CONNECT_READY_TIMEOUT = 10  # connect 后等待 Ready 的超时（秒）
AR_CLEAR_TIMEOUT = 90     # Ready 后等待 isAutoReconnecting 清 False 的观察窗（秒）
READY_STABLE_SEC = 5      # Ready 需稳定保持的时长（秒），避免把重连中途的假 Ready 当恢复
POLL_INTERVAL = 0.2       # 轮询间隔（秒）
AR_SAMPLE_INTERVAL = 0.02  # 重连窗口内属性采样间隔（秒）


def _wait_until(cond, timeout, interval=0.5, what=""):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(interval)
    print(f"  [等待超时] {what}（{timeout}s）", flush=True)
    return False


def _ar_changes(samples):
    """把 [(相对秒, isAutoReconnecting)] 压成变化点列表，避免刷屏。"""
    out = []
    last_v = "<unset>"
    for rel, v in samples:
        if v is not last_v:
            out.append((round(rel, 2), v))
            last_v = v
    return out


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DEV-SM-016 isAutoReconnecting 属性反映重连过程", flush=True)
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

    # 调试日志：必须在 scan/connect/init 之前开启，早期日志才会落盘
    log_dir = os.path.join(BASE_DIR, "dev_sm_016_logs")
    os.makedirs(log_dir, exist_ok=True)
    try:
        ctrl.setLogPath(True, log_dir)
        print(f"\n[日志] setLogPath(True, {log_dir})", flush=True)
    except Exception as e:
        print(f"\n[日志] setLogPath 抛异常 {type(e).__name__}: {e}", flush=True)
    try:
        ctrl.setDebugEnabled(True)
        print("[日志] setDebugEnabled(True) 已开启", flush=True)
    except Exception as e:
        print(f"[日志] setDebugEnabled 抛异常 {type(e).__name__}: {e}", flush=True)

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

    # 关键：onStateChanged 回调抓状态转变瞬间（轮询可能跳过 Connected！）
    # 回调签名 (sensor, state)，state 是 DeviceStateEx 枚举值
    state_events = []    # [(绝对时间, DeviceStateEx值)]

    def _on_state(s, st):
        now = time.time()
        state_events.append((now, st))
        print(f"  [状态回调] {time.strftime('%H:%M:%S')} → {st}", flush=True)

    sensor.onStateChanged = _on_state

    # 诊断用：采集 onErrorCallback 错误字符串。
    # 自动重连在 SDK 内部线程执行，失败不会向用户线程抛异常，只会走错误回调
    errors = []

    def _on_error(s, reason):
        errors.append((time.time(), reason))
        print(f"  [错误回调] {time.strftime('%H:%M:%S')} onErrorCallback reason={reason!r}", flush=True)

    sensor.onErrorCallback = _on_error

    # 诊断用：采集 onAutoReconnectingStateChange 回调时间线。
    # 这是 1.4.4 新增接口，低版本 SDK 注册会抛异常，所以容错并在低版本自动跳过。
    ar_events = []   # [(绝对时间, is_auto_reconnecting)]

    def _on_ar(s, is_ar):
        ar_events.append((time.time(), is_ar))
        print(f"  [重连回调] {time.strftime('%H:%M:%S')} "
              f"onAutoReconnectingStateChange is_auto_reconnecting={is_ar}", flush=True)

    try:
        sensor.onAutoReconnectingStateChange = _on_ar
    except Exception as e:
        print(f"  [重连回调] 注册 onAutoReconnectingStateChange 失败"
              f"（SDK 无此接口）：{type(e).__name__}: {e}", flush=True)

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

    _wait_until(lambda: sensor.deviceState == DeviceStateEx.Ready,
                CONNECT_READY_TIMEOUT, 0.2, "connect 后等待 Ready")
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

    # 起流成功时刻：阶段 1 只认此后的 Disconnected，排除连接初期的历史状态
    t_stream_start = time.time()

    # 阶段 1：人工断电，观察断链
    input("\n>>> [人工操作] 请【关闭】待测设备电源（或移出蓝牙范围），完成后按回车继续 ...")
    print(f"\n[等待断链] 最多 {DISCONNECT_TIMEOUT}s ...", flush=True)
    t_disconnected = None  # Disconnected 回调或轮询到达的时刻 = 自动重连真正起点
    disconnected_observed = False
    poll_start = time.time()
    while time.time() - poll_start < DISCONNECT_TIMEOUT:
        # 回调优先：用户可能在按回车前就断电，Disconnected 回调早于 poll_start；
        # 0.5s 轮询也可能错过快速自动重连时极短的 Disconnected
        ev_ts = next((ts for ts, st in state_events
                      if st == DeviceStateEx.Disconnected and ts >= t_stream_start), None)
        if ev_ts is not None:
            t_disconnected = ev_ts
            disconnected_observed = True
            print(f"  [断链] 到达 Disconnected（回调，t+{round(ev_ts - poll_start, 2)}s）", flush=True)
            break
        if sensor.deviceState == DeviceStateEx.Disconnected:
            t_disconnected = time.time()
            disconnected_observed = True
            print(f"  [断链] 到达 Disconnected（轮询兜底，t+{round(t_disconnected - poll_start, 2)}s）", flush=True)
            break
        time.sleep(0.5)
    record(results, "断链后 deviceState==Disconnected", disconnected_observed,
           "deviceState==Disconnected", f"state={sensor.deviceState}")

    # 阶段 2：人工恢复，等待重连 Ready
    # 规格：断电触发自动重连 → 重连窗口内读 isAutoReconnecting → 恢复 Ready 后再读
    # 自动重连起点 = t_disconnected（断链那一刻），不是用户按回车
    t0 = t_disconnected if t_disconnected is not None else time.time()  # 重连起点

    # 规格要求「重连窗口内读 isAutoReconnecting」，且只认属性读数。
    # 人工恢复供电/移回范围的耗时不可控，若等用户按回车后再读会错过整个重连窗口，
    # 因此从断链时刻起用后台线程持续采样属性（线程只读属性，不参与任何判定逻辑）。
    ar_samples = []      # [(距 t0 秒, isAutoReconnecting 值)]
    sample_stop = threading.Event()

    def _sample_ar():
        while not sample_stop.is_set():
            try:
                v = sensor.isAutoReconnecting
            except Exception:
                v = None
            ar_samples.append((time.time() - t0, v))
            sample_stop.wait(AR_SAMPLE_INTERVAL)

    sampler = threading.Thread(target=_sample_ar, name="ar-sampler", daemon=True)
    sampler.start()

    input("\n>>> [人工操作] 请【重新开启】待测设备电源（或移回范围），完成后按回车继续 ...")
    print(f"\n[等待自动重连] 最多 {RECONNECT_TIMEOUT}s，计时基准=Disconnected 时刻 ...", flush=True)

    t_user_input = time.time()   # 用户按回车时刻（诊断用）
    print(f"  计时基准 Disconnected 时刻 t0 = {round(time.time() - t0, 2)}s 前", flush=True)
    print(f"  用户按回车（脚本开始等待 Ready）= t+{round(t_user_input - t0, 2)}s", flush=True)

    # 关键时间戳：首次 Ready（用回调抓，轮询可能跳过）
    t_ready_first = None
    t_ready_stable = None     # 当前这段 Ready 的起始时刻（掉线即重置）
    ready_drop_count = 0      # Ready 后又掉线的次数：>0 说明之前抓到的是「假 Ready」
    last_state_count = 0

    while time.time() - t0 < RECONNECT_TIMEOUT:
        elapsed = time.time() - t0

        # 回调抓状态转变（只处理 t0 之后的，过滤掉阶段 1 历史）
        if len(state_events) > last_state_count:
            for ev_ts, ev_st in state_events[last_state_count:]:
                if ev_ts < t0:
                    continue
                rel = round(ev_ts - t0, 2)
                print(f"  [t+{rel:6.2f}s] [状态回调] → {ev_st}", flush=True)
                if ev_st == DeviceStateEx.Ready and t_ready_first is None:
                    t_ready_first = ev_ts
                    print(f"  [捕获] ★ 首次 Ready = t+{rel:.2f}s", flush=True)
            last_state_count = len(state_events)

        # Ready 必须稳定保持 READY_STABLE_SEC 才算恢复：
        # 重连中途可能先到 Ready，2~3s 后会话重放失败再次掉线（假 Ready）
        if sensor.deviceState == DeviceStateEx.Ready:
            if t_ready_first is None:
                t_ready_first = time.time()
                print(f"  [轮询捕获] Ready = t+{round(elapsed, 2)}s（回调可能没触发）", flush=True)
            if t_ready_stable is None:
                t_ready_stable = time.time()
            elif time.time() - t_ready_stable >= READY_STABLE_SEC:
                print(f"\n[恢复] deviceState 保持 Ready {READY_STABLE_SEC}s（t+{round(elapsed, 2)}s）", flush=True)
                break
        elif t_ready_stable is not None:
            ready_drop_count += 1
            print(f"  [警告] Ready 仅保持 {time.time() - t_ready_stable:.2f}s 后再次掉线"
                  f"（第 {ready_drop_count} 次），继续等待下一次重连 ...", flush=True)
            t_ready_stable = None

        time.sleep(POLL_INTERVAL)
    else:
        print(f"\n[超时] {RECONNECT_TIMEOUT}s 内未稳定 Ready（state 仍为 {sensor.deviceState}）", flush=True)

    # 属性采样线程此处不停止：Ready 之后（含再次掉线）的读数同样是判定依据
    ready_now = (sensor.deviceState == DeviceStateEx.Ready)
    if ready_now and t_ready_first is None:
        t_ready_first = time.time()
    reconnected = ready_now and t_ready_stable is not None
    # ---- 属性采样结果（只打印变化点，避免刷屏） ----
    ar_timeline = _ar_changes(ar_samples)
    state_timeline_filtered = [(round(ts - t0, 2), st) for ts, st in state_events if ts >= t0]
    print(f"\n[状态回调时间线(t0之后)] {state_timeline_filtered!r}", flush=True)
    print(f"[isAutoReconnecting 属性采样] {len(ar_samples)} 次，变化点 {ar_timeline!r}", flush=True)
    print(f"  Ready 后又掉线次数 = {ready_drop_count}", flush=True)
    if t_ready_first is not None:
        print(f"  重连起点 → 首次 Ready : {t_ready_first - t0:.2f}s", flush=True)
    if t_ready_stable is not None:
        print(f"  重连起点 → 稳定 Ready : {t_ready_stable - t0:.2f}s（保持 {READY_STABLE_SEC}s）", flush=True)

    # ---- 规格预期 1：重连窗口内 isAutoReconnecting == True（只认属性读数） ----
    observed_true = any(v is True for _, v in ar_samples)
    record(results, "重连窗口内 isAutoReconnecting==True", observed_true,
           "重连进行中 isAutoReconnecting==True",
           f"属性采样 {len(ar_samples)} 次，变化点={ar_timeline!r}")
    first_ready_txt = f"t+{round(t_ready_first - t0, 2)}s" if t_ready_first is not None else "未出现"
    if reconnected:
        ready_actual = (f"t+{round(t_ready_stable - t0, 2)}s 起保持 Ready {READY_STABLE_SEC}s"
                        f"（首次 Ready {first_ready_txt}，Ready 后又掉线 {ready_drop_count} 次）")
    else:
        ready_actual = (f"未稳定 Ready，最终 state={sensor.deviceState}"
                        f"（首次 Ready {first_ready_txt}，Ready 后又掉线 {ready_drop_count} 次）")
    record(results, "自动重连后设备恢复 Ready", reconnected,
           f"deviceState==Ready 且保持 {READY_STABLE_SEC}s", ready_actual)

    # ---- 规格预期 2：恢复 Ready 后再读 isAutoReconnecting，期望 False ----
    # SDK 在 Ready 后自动重放 init/setParam/startDataNotification，收尾完才清 False，故给一个观察窗
    is_ar_after = None
    ar_clear_delay = None
    ar_drops_in_window = 0
    if reconnected:
        print(f"\n[恢复后读属性] 等待 isAutoReconnecting 变 False（最多 {AR_CLEAR_TIMEOUT}s）...", flush=True)
        ready_t = t_ready_stable
        seen_state = len(state_events)
        probe_start = time.time()
        while time.time() - probe_start < AR_CLEAR_TIMEOUT:
            # 观察窗内继续记录状态变化：再次掉线说明 Ready 只是暂时的
            if len(state_events) > seen_state:
                for ev_ts, ev_st in state_events[seen_state:]:
                    print(f"  [AR] 观察窗内状态回调 → {ev_st}（t+{round(ev_ts - t0, 2)}s）", flush=True)
                    if ev_st == DeviceStateEx.Disconnected:
                        ar_drops_in_window += 1
                seen_state = len(state_events)
            try:
                is_ar_after = sensor.isAutoReconnecting
            except Exception:
                is_ar_after = None
            if is_ar_after is False:
                ar_clear_delay = time.time() - ready_t
                print(f"  [AR]  Ready 后 {ar_clear_delay:.2f}s  isAutoReconnecting 变 False", flush=True)
                break
            time.sleep(POLL_INTERVAL)
        if ar_clear_delay is None:
            print(f"  [AR]  {AR_CLEAR_TIMEOUT}s 内未变 False（当前={is_ar_after}）", flush=True)

    # 属性采样到这里才停：保留 Ready 之后（含再次掉线）的读数
    sample_stop.set()
    sampler.join(timeout=1)
    ar_timeline_all = _ar_changes(ar_samples)
    print(f"[isAutoReconnecting 属性采样-全量] {len(ar_samples)} 次，变化点 {ar_timeline_all!r}", flush=True)
    print(f"  Ready 后观察窗内再次掉线次数 = {ar_drops_in_window}", flush=True)
    if ar_events:
        print(f"  重连回调时间线(t0之后) = "
              f"{[(round(ts - t0, 2), v) for ts, v in ar_events if ts >= t0]!r}", flush=True)

    print(f"\n[诊断汇总]", flush=True)
    try:
        final_ar = sensor.isAutoReconnecting
    except Exception:
        final_ar = "读取异常"
    print(f"  最终 isAutoReconnecting = {final_ar}", flush=True)
    print(f"  onError={[r for _, r in errors]!r}", flush=True)

    # ---- 规格预期 2：恢复后 isAutoReconnecting == False ----
    if reconnected:
        if is_ar_after is False:
            ar_actual = f"isAutoReconnecting == False（Ready 后 {ar_clear_delay:.2f}s 清除）"
        else:
            ar_actual = (f"isAutoReconnecting == {is_ar_after}"
                         f"（{AR_CLEAR_TIMEOUT}s 内未清除；属性变化点={ar_timeline_all!r}"
                         f"；观察窗内再次掉线 {ar_drops_in_window} 次"
                         f"；重连回调={[v for _, v in ar_events]!r}"
                         f"；onError={[r for _, r in errors]!r}）")
        record(results, "恢复后 isAutoReconnecting==False", is_ar_after is False,
               "isAutoReconnecting == False（恢复后重连结束）", ar_actual)
    else:
        record(results, "恢复后 isAutoReconnecting==False", None,
               "isAutoReconnecting == False", "未恢复 Ready，跳过")

    # 清理
    sample_stop.set()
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
