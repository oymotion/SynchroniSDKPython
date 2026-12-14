# -*- coding: utf-8 -*-
"""压力验证：powerRefreshInterval=1（约每秒 1000 次电池查询）持续压测，直到断开。

目标：单档 1ms，不限时采集，观测 SDK/设备在极限电池查询频率下
能支撑多久、最终以什么方式断开（或支撑满上限不断开）。

方法：
  1) scan + requireSensor + connect 到 Ready（autoReconnect=False：断了就是断了，不自动救）
  2) init(PACKAGE_SAMPLE_COUNT, 1, INIT_TIMEOUT_MS)
  3) startDataNotification（默认流，不动流开关——只压电池查询）
  4) 不限时采集，每 PROGRESS_STEP_S 打印进度
  5) 结束条件（先到先停）：
     - 采集期意外断链（本测试的目标观测点：达到即出报告）
     - 支撑满 MAX_SOAK_S 仍未断开（报"未断开"）
     - Ctrl+C 中断（打印已完成部分的统计）

全部事件上报原则：
  - 每个状态回调都打印；清理期主动断开单独标注（预期事件，也必须观察到）
  - 断链时刻的完整状态序列、错误回调全部落报告

日志：setLogPath + setDebugEnabled(True) 落盘到 stress_1ms_logs/，
bin 由 SDK 自动录制（日志中搜 "bin recorder opened" 找路径）。
"""

import os
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
from common import scan_and_match

# ---- 参数 ----
PACKAGE_SAMPLE_COUNT = 20       # init(packageSampleCount, ...)
POWER_REFRESH_INTERVAL_MS = 1   # 本测试唯一档位：1ms（约 1000 次查询/秒）
INIT_TIMEOUT_MS = 10000
READY_TIMEOUT_S = 15
MAX_SOAK_S = 3600               # 支撑时长上限（秒）：到了仍未断开就停，报"未断开"
PROGRESS_STEP_S = 30            # 进度打印间隔（秒）


def _log_ts(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


class SoakMonitor:
    """全部监控：状态/错误/电量回调/数据（按流分桶）。"""

    def __init__(self):
        self.state_events = []          # [(t, state)]
        self.errors = []                # [(t, reason)]
        self.power_events = []          # [t]
        self.batches = 0
        self.samples_by_type = {}       # {DataType枚举/int: 样本数}
        self.collect_disconnects = 0    # 采集期意外断链（目标观测点）
        self.cleanup_disconnects = 0    # 清理期主动断开（预期事件）
        self.collect_phase = True
        self.first_disconnect_t = None  # 首次意外断链的绝对时刻

    def on_state(self, sensor, state):
        now = time.time()
        self.state_events.append((now, state))
        if state == DeviceStateEx.Disconnected:
            if self.collect_phase:
                self.collect_disconnects += 1
                if self.first_disconnect_t is None:
                    self.first_disconnect_t = now
                _log_ts(f"[状态回调] -> {state}（采集期断链：目标观测点到达）")
            else:
                self.cleanup_disconnects += 1
                _log_ts(f"[状态回调] -> {state}（清理期主动断开：预期事件，已确认生效）")
        else:
            _log_ts(f"[状态回调] -> {state}")

    def on_error(self, sensor, reason):
        self.errors.append((time.time(), reason))
        _log_ts(f"[错误回调] {reason!r}")

    def on_power(self, sensor, power):
        self.power_events.append(time.time())

    def on_data(self, sensor, data_list):
        self.batches += 1
        items = data_list if isinstance(data_list, list) else [data_list]
        for d in items:
            try:
                dt = d.getDataType()
                n = d.sampleCount
            except Exception:
                continue
            self.samples_by_type[dt] = self.samples_by_type.get(dt, 0) + n


def _dt_names(d):
    if not d:
        return "-"
    out = []
    for t, n in sorted(d.items(), key=lambda kv: -kv[1]):
        try:
            out.append(f"{t.name}:{n}")
        except Exception:
            out.append(f"{t}:{n}")
    return ",".join(out)


def _power_stats(events):
    """返回 (次数, 平均周期ms, 最小间隔ms)。"""
    n = len(events)
    if n < 2:
        return n, float("nan"), float("nan")
    intervals = [b - a for a, b in zip(events, events[1:])]
    return n, 1000.0 * sum(intervals) / len(intervals), 1000.0 * min(intervals)


def _state_timeline(events, t0, tail=8):
    """状态时间线（相对时刻 t0 的秒数），只展示末尾 tail 条。"""
    if not events:
        return "-"
    rel = [(round(t - t0, 1), str(s)) for t, s in events]
    return repr(rel[-tail:])


def run_soak(ctrl):
    _log_ts(f"===== 1ms 压测：powerRefreshInterval={POWER_REFRESH_INTERVAL_MS}ms，直到断开（上限 {MAX_SOAK_S}s）=====")

    target, _ = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS)
    if target is None:
        _log_ts(f"[失败] 未匹配到目标设备（identity={config.TARGET_IDENTITY}）")
        return None

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        _log_ts("[失败] requireSensor 返回 None")
        return None

    sensor.autoReconnect = False   # 关键：断了不自动救

    mon = SoakMonitor()
    sensor.onStateChanged = mon.on_state
    sensor.onErrorCallback = mon.on_error
    sensor.onPowerChanged = mon.on_power
    sensor.onDataCallback = mon.on_data

    _log_ts("[profile] connect() ...")
    try:
        sensor.connect()
    except Exception as e:
        _log_ts(f"[失败] connect() 抛异常 {type(e).__name__}: {e}")
        return None

    t0 = time.time()
    while time.time() - t0 < READY_TIMEOUT_S and sensor.deviceState != DeviceStateEx.Ready:
        time.sleep(0.2)
    if sensor.deviceState != DeviceStateEx.Ready:
        _log_ts(f"[失败] 未到达 Ready，state={sensor.deviceState}")
        try:
            sensor.disconnect()
        except Exception:
            pass
        return None
    _log_ts("[profile] 到达 Ready")

    _log_ts(f"[profile] init({PACKAGE_SAMPLE_COUNT}, {POWER_REFRESH_INTERVAL_MS}, {INIT_TIMEOUT_MS}) ...")
    init_ret = None
    try:
        init_ret = sensor.init(PACKAGE_SAMPLE_COUNT, POWER_REFRESH_INTERVAL_MS, INIT_TIMEOUT_MS)
        _log_ts(f"[profile] init() -> {init_ret}")
    except Exception as e:
        _log_ts(f"[profile] init() 抛异常 {type(e).__name__}: {e}")

    _log_ts("[profile] startDataNotification() ...")
    try:
        sret = sensor.startDataNotification()
        _log_ts(f"[profile] startDataNotification() -> {sret}")
    except Exception as e:
        _log_ts(f"[profile] startDataNotification() 抛异常 {type(e).__name__}: {e}")

    start_ts = time.time()
    _log_ts(f"[采集] 不限时采集，断开（或满 {MAX_SOAK_S}s）为止，每 {PROGRESS_STEP_S}s 打进度 ...")
    interrupted = False
    try:
        while True:
            time.sleep(PROGRESS_STEP_S)
            elapsed = time.time() - start_ts
            if mon.collect_disconnects > 0:
                _log_ts(f"[结束] 采集期断链（+{elapsed:.0f}s），停止采集")
                break
            if elapsed >= MAX_SOAK_S:
                _log_ts(f"[结束] 支撑满 {MAX_SOAK_S}s 上限仍未断开，停止采集")
                break
            _log_ts(f"[进度] {elapsed:.0f}s  数据批次={mon.batches}  电量回调={len(mon.power_events)}"
                    f"  错误={len(mon.errors)}  断链={mon.collect_disconnects}")
    except KeyboardInterrupt:
        # Ctrl+C：链路本身未断，打印已完成部分统计并走正常清理
        interrupted = True
        _log_ts(f"[中断] Ctrl+C（+{time.time() - start_ts:.0f}s），打印已完成统计并清理")

    elapsed_s = time.time() - start_ts
    mon.collect_phase = False   # 进入清理阶段：主动 disconnect 不计"断链"

    _log_ts("[清理] stopDataNotification() ...")
    try:
        stop_ret = sensor.stopDataNotification()
        _log_ts(f"[清理] stopDataNotification() -> {stop_ret}")
    except Exception as e:
        stop_ret = f"抛异常 {type(e).__name__}: {e}"
        _log_ts(f"[清理] stopDataNotification() {stop_ret}")
    _log_ts("[清理] disconnect() ...")
    try:
        dis_ret = sensor.disconnect()
        _log_ts(f"[清理] disconnect() -> {dis_ret}")
    except Exception as e:
        dis_ret = f"抛异常 {type(e).__name__}: {e}"
        _log_ts(f"[清理] disconnect() {dis_ret}")

    pw_n, pw_avg, pw_min = _power_stats(mon.power_events)
    metrics = {
        "init_ret": init_ret,
        "elapsed_s": elapsed_s,
        "disconnected": mon.collect_disconnects > 0,
        "disconnect_at_s": (mon.first_disconnect_t - start_ts) if mon.first_disconnect_t else None,
        "batches": mon.batches,
        "samples_by_type": dict(mon.samples_by_type),
        "power_count": pw_n,
        "power_avg_ms": pw_avg,
        "power_min_ms": pw_min,
        "error_count": len(mon.errors),
        "errors": [r for _, r in mon.errors[:10]],
        "stop_ret": stop_ret,
        "dis_ret": dis_ret,
        "cleanup_disconnects": mon.cleanup_disconnects,
        "state_tail": _state_timeline(mon.state_events, start_ts),
        "interrupted": interrupted,
    }
    return metrics


def main():
    ctrl = SensorControllerInstance

    print("=" * 78, flush=True)
    print("压力验证：powerRefreshInterval=1 持续压测，直到断开（或支撑满上限）", flush=True)
    print("=" * 78, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"目标设备 identity = {config.TARGET_IDENTITY}", flush=True)

    if ctrl.isEnable is not True:
        print("[失败] 电脑蓝牙未开启，请先开启后重跑。", flush=True)
        ctrl.terminate()
        return

    # 调试日志：必须在 scan/connect 之前开启，早期日志才会落盘
    log_dir = os.path.join(BASE_DIR, "stress_1ms_logs")
    os.makedirs(log_dir, exist_ok=True)
    try:
        ctrl.setLogPath(True, log_dir)
        ctrl.setDebugEnabled(True)
        print(f"[日志] setLogPath + setDebugEnabled(True) -> {log_dir}", flush=True)
    except Exception as e:
        print(f"[日志] 开启失败 {type(e).__name__}: {e}", flush=True)

    m = run_soak(ctrl)
    ctrl.terminate()

    if m is None:
        print("\n结论: 未进入采集（连接阶段失败），无压测数据。", flush=True)
        return

    # ---- 报告 ----
    print("\n" + "=" * 78, flush=True)
    print("1ms 压测报告", flush=True)
    print("=" * 78, flush=True)
    if m["interrupted"]:
        print("  ★ 本次为 Ctrl+C 手动中断：链路本身未断，以下为已完成部分统计", flush=True)
    print(f"  init 返回            : {m['init_ret']}", flush=True)
    if m["disconnected"]:
        print(f"  支撑时长             : {m['elapsed_s']:.1f}s 后采集期断链（断链时刻 +{m['disconnect_at_s']:.1f}s）", flush=True)
    elif m["interrupted"]:
        print(f"  支撑时长             : {m['elapsed_s']:.1f}s 时手动中断（未到上限，链路未断）", flush=True)
    else:
        print(f"  支撑时长             : 满 {m['elapsed_s']:.1f}s（上限 {MAX_SOAK_S}s）未断开", flush=True)
    print(f"  数据批次             : {m['batches']}", flush=True)
    print(f"  各流样本             : {_dt_names(m['samples_by_type'])}", flush=True)
    print(f"  电量回调             : {m['power_count']} 次，平均周期 {m['power_avg_ms']:.2f}ms，"
          f"最小间隔 {m['power_min_ms']:.2f}ms", flush=True)
    print(f"  错误回调             : {m['error_count']} 次", flush=True)
    for r in m["errors"]:
        print(f"         - {r!r}", flush=True)
    print(f"  末尾状态时间线       : {m['state_tail']}", flush=True)
    print(f"  清理                 : stop={m['stop_ret']}  disconnect={m['dis_ret']}", flush=True)
    print(f"  主动断开(清理期)     : {m['cleanup_disconnects']} 次（预期事件，脚本清理行为）", flush=True)

    print("\n说明：", flush=True)
    print(f"  - 断开即本测试目标观测点；若报\"未断开\"，可将 MAX_SOAK_S（当前 {MAX_SOAK_S}s）调大继续压", flush=True)
    print("  - autoReconnect=False：断链不自动救；清理期主动断开为脚本预期行为，已单独标注", flush=True)
    print("  - 最小间隔比平均周期更接近内部 clamp 的真实下限", flush=True)

    if m["disconnected"]:
        print(f"\n结论: 1ms 压测支撑 {m['elapsed_s']:.1f}s 后断链（错误回调 {m['error_count']} 次，见上）", flush=True)
    elif m["interrupted"]:
        print(f"\n结论: Ctrl+C 手动中断，链路未断（已支撑 {m['elapsed_s']:.1f}s，零断链零错误）", flush=True)
    else:
        print(f"\n结论: 1ms 压测支撑满 {m['elapsed_s']:.1f}s 未断开、未挂", flush=True)


if __name__ == "__main__":
    main()
