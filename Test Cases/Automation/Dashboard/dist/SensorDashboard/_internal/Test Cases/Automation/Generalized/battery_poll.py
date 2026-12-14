# -*- coding: utf-8 -*-
"""电量查询压测：连上脑环后只反复读电量，不做任何其它操作。

和 ppg_battery_run.py 的区别：
  - 不起任何数据流（不 setParam、不 startDataNotification），完整保持"只查电量"
  - 紧循环：asyncGetBatteryLevel() 一返回就立刻发起下一次查询（POLL_GAP=0）
  - 记录查询次数、成功率、延迟分布、电量取值分布、真实往返/秒回占比
  - 全程开启 SDK 日志（setLogPath + setDebugEnabled）与 bin 录制
    （DEBUG_LOG_PATH / DEBUG_BLE_DATA_PATH），结束时报告 bin 是否存在及是否可解析
  - 退出条件（满足其一）：
      1) 运行时长达到 MAX_DURATION_SECONDS（默认 1800 秒 = 30 分钟），到点自动收尾
      2) 连续 FAIL_STOP_COUNT 次拿不到有效电量（-1 / 异常 / 非 0~100）
      3) Ctrl+C

电量取值语义（SDK 文档 + 源码确认）：
  - 0~100：有效电量；-1：本次查询失败
  - getBatteryLevel() 在 Python 侧 _power >= 0 时直接返回缓存值，不会下发命令
  - 因此本脚本用 asyncGetBatteryLevel()，保证每次调用都向原生层下发查询命令；
    但原生层若持有设备周期上报的电量（powerRefreshInterval），可能直接答复而不走
    完整 BLE 往返，这类单次耗时 < FAST_RETURN_MS 记作「秒回」，其余记作「真实往返」

用法：
  python battery_poll.py            # 使用 config.TARGET_IDENTITY（当前为 Cerelax-Pro 8517）
  python battery_poll.py 8517       # 指定 identity（须在 config.DEVICES 中定义）
  # 运行时长固定由文件内 MAX_DURATION_SECONDS 控制，默认 1800 秒
"""

import asyncio
import os
import sys
import time
import threading

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import scan_and_match

POLL_GAP = common.env_float("POLL_GAP", 0.0)            # 两次查询之间的间隔（秒）；0 = 收到返回立刻再查
FAIL_STOP_COUNT = common.env_int("FAIL_STOP_COUNT", 5)       # 连续拿不到有效电量的次数上限，达到即退出
MAX_DURATION_SECONDS = common.env_int("MAX_DURATION_SECONDS", 1800)   # 固定运行时长（秒），到点自动收尾；1800 = 30 分钟
PRINT_INTERVAL = 1.0      # 进度打印周期（秒）
FAST_RETURN_MS = 20.0     # 单次耗时低于该值记作「秒回」（原生层直接答复，未走完整 BLE 往返）
LOG_DIR = os.path.join(BASE_DIR, "BatteryPoll_logs")


def _list_bins(log_dir):
    """列出目录下的 .bin 文件，返回 {文件名: 完整路径}。"""
    if not log_dir or not os.path.isdir(log_dir):
        return {}
    out = {}
    try:
        for fn in os.listdir(log_dir):
            if fn.lower().endswith(".bin"):
                out[fn] = os.path.join(log_dir, fn)
    except OSError:
        pass
    return out


def _list_log_files(log_dir):
    """列出目录下的 .log/.txt 文件，返回 {文件名: 完整路径}。"""
    if not log_dir or not os.path.isdir(log_dir):
        return {}
    out = {}
    try:
        for fn in os.listdir(log_dir):
            if fn.lower().endswith((".log", ".txt")):
                out[fn] = os.path.join(log_dir, fn)
    except OSError:
        pass
    return out


class _Tee:
    """同时输出到终端与文件，便于事后统计查询次数。"""

    def __init__(self, path):
        self._fh = open(path, "a", encoding="utf-8")

    def __call__(self, msg=""):
        print(msg, flush=True)
        self._fh.write(msg + "\n")
        self._fh.flush()

    def close(self):
        try:
            self._fh.close()
        except Exception:
            pass


def _resolve_target_identity(log):
    """解析命令行 identity；未提供则返回 None，走 config 默认。"""
    if len(sys.argv) <= 1:
        return None
    tid = sys.argv[1].strip().upper()
    if not tid:
        log("[错误] 命令行参数 identity 为空")
        raise SystemExit(1)
    defined = {(c.get("identity") or "").strip().upper() for c in config.DEVICES}
    if tid not in defined:
        log(f"[错误] identity {tid} 未在 config.DEVICES 中定义，已定义: {sorted(defined)}")
        raise SystemExit(1)
    return tid


def _fmt_hms(sec):
    return f"{int(sec // 3600):02d}:{int((sec % 3600) // 60):02d}:{int(sec % 60):02d}"


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    log = _Tee(os.path.join(LOG_DIR, time.strftime("battery_poll_%Y%m%d_%H%M%S.log")))

    target_identity = _resolve_target_identity(log)
    ctrl = SensorController()

    log("=" * 64)
    log("电量查询压测：只反复读电量，不起流、不改参数")
    log("=" * 64)
    log(f"sdk version = {ctrl.getVersion()}")

    # ---------------- 打开 SDK 日志与 bin 录制 ----------------
    sdk_log_dir = os.path.join(LOG_DIR, time.strftime("sdklog_battery_poll_%Y%m%d_%H%M%S"))
    os.makedirs(sdk_log_dir, exist_ok=True)
    log(f"[日志目录] SDK log/bin 输出目录: {sdk_log_dir}")
    try:
        ctrl.setLogPath(True, sdk_log_dir)
        log("[日志] ctrl.setLogPath(True, ...) 已设置")
    except Exception as e:
        log(f"[日志] setLogPath 抛异常 {type(e).__name__}: {e}")
    try:
        ctrl.setDebugEnabled(True)
        log("[日志] ctrl.setDebugEnabled(True) 已开启")
    except Exception as e:
        log(f"[日志] setDebugEnabled 抛异常 {type(e).__name__}: {e}")
    log_files_before = _list_log_files(sdk_log_dir)
    bins_before = _list_bins(sdk_log_dir)
    try:
        dongle = ctrl.checkSetupDongle()
    except Exception as e:
        dongle = f"抛异常 {type(e).__name__}: {e}"
    log(f"[dongle] checkSetupDongle() -> {dongle!r}")
    if not (isinstance(dongle, str) and dongle.startswith("OK")):
        log("[警告] USB dongle 未就绪；若系统蓝牙可用也会走系统 BLE，否则扫描不到设备")

    log(f"[参数] 连续失败上限={FAIL_STOP_COUNT} 次  查询间隔={POLL_GAP}s（0 = 收到返回立刻再查）  "
        f"固定运行时长={MAX_DURATION_SECONDS}s（{MAX_DURATION_SECONDS / 60:.0f} 分钟）")

    src = "命令行指定" if target_identity else "config 默认"
    log(f"\n[扫描] 目标 identity: {target_identity or common.TARGET_IDENTITIES}（{src}）")
    target, _ = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS,
                               target_identity=target_identity)
    if target is None:
        log("[FAIL] 未匹配到目标设备，退出")
        ctrl.terminate()
        return
    log(f"[扫描] 目标设备: {getattr(target, 'Name', '?')} {getattr(target, 'Address', '?')}")

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        log("[FAIL] requireSensor 返回 None，退出")
        ctrl.terminate()
        return

    # 只记录回调到达，不参与任何逻辑
    power_events = [0]
    power_lock = threading.Lock()

    def on_power_changed(sensor, level):
        with power_lock:
            power_events[0] += 1

    sensor.onPowerChanged = on_power_changed

    err_events = [0]

    def on_error(sensor, reason):
        err_events[0] += 1
        log(f"[ERROR] 设备异常/断连 reason={reason}")

    sensor.onErrorCallback = on_error

    try:
        ok = sensor.connect()
    except Exception as e:
        ok = None
        log(f"[连接] connect 抛异常 {type(e).__name__}: {e}")
    log(f"[连接] connect() -> {ok}  state={sensor.deviceState}")
    if ok is not True:
        log("[FAIL] connect 失败，退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return

    t0 = time.time()
    while time.time() - t0 < 15 and sensor.deviceState != DeviceStateEx.Ready:
        time.sleep(0.2)
    if sensor.deviceState != DeviceStateEx.Ready:
        log(f"[FAIL] 未到达 Ready（state={sensor.deviceState}），退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return

    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
    except Exception as e:
        iret = None
        log(f"[init] init 抛异常 {type(e).__name__}: {e}")
    log(f"[init] init() -> {iret}  hasInited={sensor.hasInited}")
    if iret is not True:
        log("[FAIL] init 失败，退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return

    # ---------------- 打开 profile 日志与 bin 录制 ----------------
    try:
        log(f"[日志] setParam('DEBUG_LOG_PATH', 'True') -> "
            f"{sensor.setParam('DEBUG_LOG_PATH', 'True')!r}")
    except Exception as e:
        log(f"[日志] setParam('DEBUG_LOG_PATH') 抛异常 {type(e).__name__}: {e}")
    try:
        log(f"[bin] setParam('DEBUG_BLE_DATA_PATH', 'True') -> "
            f"{sensor.setParam('DEBUG_BLE_DATA_PATH', 'True')!r}")
    except Exception as e:
        log(f"[bin] setParam('DEBUG_BLE_DATA_PATH') 抛异常 {type(e).__name__}: {e}")
    time.sleep(1.0)
    log_files_after = _list_log_files(sdk_log_dir)
    new_logs = sorted(set(log_files_after) - set(log_files_before))
    log(f"[日志] 校验: 新增日志文件 {new_logs if new_logs else '无'}"
        f"（目录内共 {len(log_files_after)} 个）")

    # ---------------- 查询主循环 ----------------
    start_time = time.time()
    exit_reason = ""

    n_total = 0          # 查询总次数
    n_ok = 0             # 拿到有效电量（0~100）的次数
    n_fail = 0           # 拿不到（-1 / 异常 / 越界）的次数
    n_real = 0           # 真实 BLE 往返（耗时 >= FAST_RETURN_MS）
    n_fast = 0           # 原生层秒回（耗时 < FAST_RETURN_MS）
    fail_streak = 0      # 当前连续失败次数
    level_counts = {}    # 电量值 -> 出现次数
    last_level = None    # 上一次有效电量
    level_changes = 0    # 电量值发生变化的次数
    lat_sum = 0.0        # 有效查询累计耗时（秒）
    lat_min = None
    lat_max = 0.0
    last_print = 0.0
    window_count = 0     # 本次打印窗口内的查询次数

    log("\n列: #=累计查询次数  time=时间  level=电量  dt=单次耗时  qps=窗口内每秒查询数")
    loop = asyncio.new_event_loop()
    try:
        while True:
            # 退出条件：达到固定运行时长
            if time.time() - start_time >= MAX_DURATION_SECONDS:
                exit_reason = (f"达到固定运行时长 {MAX_DURATION_SECONDS}s"
                               f"（{MAX_DURATION_SECONDS / 60:.0f} 分钟）")
                log(f"\n[时长] 已运行 {_fmt_hms(time.time() - start_time)}，达到设定时长，开始收尾 ...")
                break

            tq = time.perf_counter()
            exc = None
            try:
                # asyncGetBatteryLevel 每次都向原生层下发查询命令；
                # 原生层是否走完整 BLE 往返由它自己决定（可能直接答复缓存值）
                level = loop.run_until_complete(sensor.asyncGetBatteryLevel())
            except Exception as e:
                level = None
                exc = f"{type(e).__name__}: {e}"
            dt = time.perf_counter() - tq

            n_total += 1
            window_count += 1
            ok = isinstance(level, int) and 0 <= level <= 100

            if ok:
                n_ok += 1
                fail_streak = 0
                lat_sum += dt
                lat_min = dt if lat_min is None else min(lat_min, dt)
                lat_max = max(lat_max, dt)
                if dt * 1000.0 >= FAST_RETURN_MS:
                    n_real += 1
                else:
                    n_fast += 1
                level_counts[level] = level_counts.get(level, 0) + 1
                if last_level is None:
                    last_level = level
                elif level != last_level:
                    level_changes += 1
                    last_level = level
                    log(f"    电量变化 -> {level}%（第 {n_total} 次查询，"
                        f"{time.strftime('%H:%M:%S')}）")
            else:
                n_fail += 1
                fail_streak += 1
                if exc:
                    reason = f"抛异常 {exc}"
                elif level is None:
                    reason = "返回 None"
                else:
                    reason = f"返回值 {level!r}"
                log(f"[失联] 第 {n_total} 次查询拿不到电量（连续 {fail_streak}/{FAIL_STOP_COUNT}）："
                    f"{reason}  deviceState={sensor.deviceState}")

            # 进度打印：按周期打印，电量无效时已在上面单独打印
            now = time.time()
            if now - last_print >= PRINT_INTERVAL:
                span = now - last_print if last_print else PRINT_INTERVAL
                qps = window_count / span if span > 0 else 0.0
                avg_ms = (lat_sum / n_ok * 1000) if n_ok else 0.0
                level_s = "N/A" if last_level is None else f"{last_level}%"
                log(f"#{n_total:<7d} {time.strftime('%H:%M:%S')}  "
                    f"level={level_s:>4s}  "
                    f"dt={dt * 1000:7.2f}ms  qps={qps:6.1f}  "
                    f"成功={n_ok} 失败={n_fail} 连续失败={fail_streak}")
                log(f"    累计运行 {_fmt_hms(now - start_time)}  平均延迟 {avg_ms:.2f}ms  "
                    f"最小/最大 {lat_min * 1000 if lat_min else 0:.2f}/{lat_max * 1000:.2f}ms  "
                    f"真实往返={n_real} 秒回={n_fast}")
                log(f"    电量取值 {dict(sorted(level_counts.items()))}")
                last_print = now
                window_count = 0

            # 退出条件：连续拿不到数据
            if fail_streak >= FAIL_STOP_COUNT:
                exit_reason = (f"连续 {FAIL_STOP_COUNT} 次拿不到电量"
                               f"（deviceState={sensor.deviceState}）")
                break

            if POLL_GAP > 0:
                time.sleep(POLL_GAP)

    except KeyboardInterrupt:
        exit_reason = "Ctrl+C 人工中断"
        log("\n[中断] 收到 Ctrl+C，开始收尾 ...")

    duration = time.time() - start_time

    # ---------------- 收尾 ----------------
    try:
        loop.close()
    except Exception:
        pass
    ble_path = None
    try:
        ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
    except Exception as e:
        log(f"[收尾] getParam('DEBUG_BLE_DATA_PATH') 抛异常 {type(e).__name__}: {e}")
    try:
        sensor.disconnect()
    except Exception as e:
        log(f"[收尾] disconnect 抛异常 {type(e).__name__}: {e}")
    # 断开后再取一次路径：bin 导出发生在断开之后
    if not (isinstance(ble_path, str) and ble_path.strip()):
        try:
            ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
        except Exception:
            pass

    time.sleep(0.5)
    bins_after = _list_bins(sdk_log_dir)
    new_bins = sorted(set(bins_after) - set(bins_before))
    bin_path = ble_path if (isinstance(ble_path, str) and ble_path.strip()) else None
    if not (bin_path and os.path.isfile(bin_path)):
        bin_path = bins_after[new_bins[0]] if new_bins else None
    have_bin = bool(bin_path) and os.path.isfile(bin_path)
    bin_valid = False
    bin_size = 0
    if have_bin:
        try:
            bin_size = os.path.getsize(bin_path)
        except OSError:
            pass
        try:
            bin_valid = ctrl.getBinFileInfo(bin_path) is not None
        except Exception as e:
            log(f"[收尾] getBinFileInfo 抛异常 {type(e).__name__}: {e}")

    log(f"[收尾] SDK 日志目录: {sdk_log_dir}")
    log(f"[收尾] getParam('DEBUG_BLE_DATA_PATH') = {ble_path!r}")
    log(f"[收尾] 新增 bin 文件: {new_bins if new_bins else '无'}")
    log(f"[收尾] bin 文件存在 = {have_bin}（{bin_path!r}，{bin_size} 字节）")
    log(f"[收尾] bin 有效性 = {'有效' if bin_valid else '无效/无法解析'}")

    try:
        sensor.setParam("DEBUG_BLE_DATA_PATH", "False")
    except Exception:
        pass
    try:
        sensor.setParam("DEBUG_LOG_PATH", "False")
    except Exception:
        pass
    try:
        ctrl.setDebugEnabled(False)
    except Exception:
        pass
    try:
        ctrl.terminate()
    except Exception:
        pass

    # ---------------- 汇总 ----------------
    avg_ms = (lat_sum / n_ok * 1000) if n_ok else 0.0
    last_level_s = "无" if last_level is None else f"{last_level}%"
    log("\n" + "=" * 64)
    log(f"[结束] 原因: {exit_reason}")
    log(f"[汇总] 运行 {_fmt_hms(duration)}，查询 {n_total} 次"
        f"（成功 {n_ok} 次 / 失败 {n_fail} 次），平均 {n_total / duration if duration else 0:.1f} 次/秒")
    log(f"[汇总] 延迟 平均 {avg_ms:.2f}ms  最小 {lat_min * 1000 if lat_min else 0:.2f}ms  "
        f"最大 {lat_max * 1000:.2f}ms")
    real_pct = n_real / n_ok * 100 if n_ok else 0.0
    log(f"[汇总] 真实往返 {n_real} 次（{real_pct:.1f}%），秒回 {n_fast} 次"
        f"（{100 - real_pct if n_ok else 0:.1f}%，耗时 < {FAST_RETURN_MS:.0f}ms）")
    log(f"[汇总] 末次电量 {last_level_s}，电量变化 {level_changes} 次")
    if level_counts:
        log("[汇总] 电量取值分布: "
            + ", ".join(f"{k}%×{v}" for k, v in sorted(level_counts.items())))
    log(f"[汇总] onPowerChanged 回调 {power_events[0]} 次，异常/断连回调 {err_events[0]} 次")
    log(f"[汇总] bin {'存在' if have_bin else '缺失'}（{bin_path!r}），"
        f"有效性 {'有效' if bin_valid else '无效'}；SDK 日志目录 {sdk_log_dir}")
    log("=" * 64)


if __name__ == "__main__":
    main()
