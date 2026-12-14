# -*- coding: utf-8 -*-
"""PPG 电量耗尽长跑（SDK 直连，不经上位机 App）：只起 PPG 流，每 10 秒打印电量，跑到没电为止。

与 longevity_ppg.py 的区别：
  - 不设最小时长，跑到设备电量耗尽（或断连）为止
  - 每 10 秒读一次电量并打印（不等 60 秒周期）
  - 全程开启 SDK 日志（setLogPath + setDebugEnabled）与 bin 录制
    （DEBUG_LOG_PATH / DEBUG_BLE_DATA_PATH），结束时导出并校验 bin 有效性与完整性
  - spec 不是硬依赖：未注册 spec 的型号（如 Opal 8103）也能跑，
    仅退化为「只开 PPG，不关其它流」（Cerelax-Pro 8517 已注册 spec，按 400Hz 正常配置）

PPG 数据有效性判定（每 10 秒窗口）：
  1) 有回调、有 PPG 批次数、样本数 > 0
  2) 样本数达期望值（采样率 × 窗口 × 通道数，容忍 5% 缺口）
  3) 波形非全零（非零占比 > 0）且非恒定（窗口内 min != max）
  连续 3 个窗口不满足即打印「PPG 数据无效」告警；连续 3 个窗口零样本即退出。

退出条件（满足其一）：
  1) 电量读数 <= 1%（视为耗尽）
  2) 连续 3 个窗口读不到电量且设备状态非 Ready（视为断电/掉线）
  3) 连续 3 个窗口 PPG 样本无增长（视为流停止）
  4) Ctrl+C

用法：
  python ppg_battery_run.py            # 使用 config.TARGET_IDENTITY（当前为 Cerelax-Pro 8517）
  python ppg_battery_run.py 8517       # 指定 identity（须在 config.DEVICES 中定义）
"""

import os
import re
import sys
import time
import unicodedata
import threading

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import scan_and_match

CHECK_INTERVAL = common.env_int("CHECK_INTERVAL", 10)          # 电量/PPG 检测周期（秒）
PPG_SAMPLE_RATE = common.env_str("PPG_SAMPLE_RATE", "100")      # 固定 PPG 采样率（上位机 App 只有 50/100 两档）
SETTLE_SECONDS = 2.0         # setParam 后静置等待设备异步生效
LOW_BATTERY_EXIT = 1         # 电量 <= 该值视为耗尽，退出
SAMPLES_SHORTFALL_TOLERANCE = 0.95   # 样本数达期望值的比例下界
INVALID_WARN_CYCLES = 3      # 连续多少个窗口数据无效后告警
STALL_EXIT_CYCLES = 3        # 连续多少个窗口零新增样本后退出
DISCONNECT_EXIT_CYCLES = 3   # 连续多少个窗口读不到电量且非 Ready 后退出

LOG_DIR = os.path.join(BASE_DIR, "PPG_PowerRun_logs")
BIN_COMPLETENESS_RATIO = 0.99    # bin 录制时长 / 实际起流时长 的下界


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


# ---------------------------------------------------------------- 日志
class _Tee:
    """同时输出到终端与文件，长时间无人值守跑时便于事后取证。"""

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


# ---------------------------------------------------------------- PPG 统计
class PpgStats:
    """按窗口统计 PPG：批次数、样本数、通道数、非零占比、值域。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.batches = 0
        self.samples = 0
        self.channels = 0
        self.nonzero = 0
        self.vmin = None
        self.vmax = None
        self.other = 0      # 非 PPG 批次数（诊断：流隔离是否生效）

    def __call__(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        with self.lock:
            for it in items:
                try:
                    dt = it.getDataType()
                except Exception:
                    continue
                if dt != DataType.NTF_PPG:
                    self.other += 1
                    continue
                self.batches += 1
                try:
                    n_ch = it.getChannelCount()
                    n_smp = it.getSampleCount()
                except Exception:
                    continue
                if n_ch <= 0 or n_smp <= 0:
                    continue
                self.channels = max(self.channels, n_ch)
                self.samples += n_ch * n_smp
                for ch in range(n_ch):
                    for si in range(n_smp):
                        try:
                            v = float(it.getData(ch, si))
                        except Exception:
                            continue
                        if v != 0.0:
                            self.nonzero += 1
                        self.vmin = v if self.vmin is None else min(self.vmin, v)
                        self.vmax = v if self.vmax is None else max(self.vmax, v)

    def take(self):
        """取走本窗口统计并清零。"""
        with self.lock:
            snap = {
                "batches": self.batches, "samples": self.samples,
                "channels": self.channels, "nonzero": self.nonzero,
                "vmin": self.vmin, "vmax": self.vmax, "other": self.other,
            }
            self.batches = self.samples = self.nonzero = self.other = 0
            self.vmin = self.vmax = None
        return snap


class LostSampleTracker:
    """解析 onError 的 LOST SAMPLE 通知，取最新丢样本率（PPG 为 TYPE=24）。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.ppg_percent = None

    def feed(self, reason):
        if not isinstance(reason, str):
            return False
        parts = [p.strip() for p in reason.split("|")]
        if len(parts) < 2 or parts[0].upper() != "MSG" or parts[1].upper() != "LOST SAMPLE":
            return False
        kv = {}
        i = 2
        while i + 1 < len(parts):
            kv[parts[i].upper()] = parts[i + 1]
            i += 2
        if kv.get("TYPE") == "24":       # 24 = PPG
            try:
                pct = float(kv.get("PERCENT", ""))
            except (TypeError, ValueError):
                return True
            with self.lock:
                self.ppg_percent = pct
        return True

    def get(self):
        with self.lock:
            return self.ppg_percent


# ---------------------------------------------------------------- 工具
def _resolve_target_identity(log):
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


def _try_load_spec(target, log):
    """尽力加载 spec；未注册型号返回 None（不阻断运行）。"""
    identity = common.identity_of_device(target)
    if identity:
        try:
            return common.spec_for_identity(identity)
        except Exception as e:
            log(f"[spec] spec_for_identity({identity!r}) 不可用: {type(e).__name__}: {e}")
    base = re.sub(r"\([0-9A-Fa-f]{4}\)\s*$", "", getattr(target, "Name", "") or "").strip()
    if base:
        try:
            return common.load_spec(base)
        except Exception as e:
            log(f"[spec] load_spec({base!r}) 不可用: {type(e).__name__}: {e}")
    return None


def _fmt_hms(sec):
    return f"{int(sec // 3600):02d}:{int((sec % 3600) // 60):02d}:{int(sec % 60):02d}"


def _dw(text):
    """显示宽度：中日韩全角字符按 2 列计，保证等宽字体下表格对齐。"""
    width = 0
    for ch in str(text):
        width += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return width


def _col(text, width, align="left"):
    """按显示宽度补齐到指定列宽。"""
    text = str(text)
    gap = max(0, width - _dw(text))
    return text + " " * gap if align == "left" else " " * gap + text


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    log = _Tee(os.path.join(LOG_DIR, time.strftime("ppg_power_%Y%m%d_%H%M%S.log")))

    target_identity = _resolve_target_identity(log)
    ctrl = SensorController()

    log("=" * 64)
    log("PPG 电量耗尽长跑：SDK 直连脑环，只起 PPG 流，每 10s 打印电量")
    log("=" * 64)
    log(f"sdk version = {ctrl.getVersion()}")

    # ---------------- 打开 SDK 日志与 bin 录制 ----------------
    sdk_log_dir = os.path.join(LOG_DIR, time.strftime("sdklog_ppg_power_%Y%m%d_%H%M%S"))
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

    log(f"[参数] 检测周期={CHECK_INTERVAL}s PPG采样率={PPG_SAMPLE_RATE}Hz "
        f"低电量退出阈值<={LOW_BATTERY_EXIT}%")

    target, _ = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS,
                               target_identity=target_identity)
    if target is None:
        log("[FAIL] 未匹配到目标设备，退出")
        ctrl.terminate()
        return
    log(f"[扫描] 目标设备: {getattr(target, 'Name', '?')} {getattr(target, 'Address', '?')}")

    spec = _try_load_spec(target, log)
    if spec is None:
        log("[spec] 未注册 spec，按通用流程运行（只开 PPG，不改动其它流）")
    else:
        log(f"[spec] 模型={spec.get('model')}")

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        log("[FAIL] requireSensor 返回 None，退出")
        ctrl.terminate()
        return

    def on_auto_reconnect(sensor, restore, *args):
        log(f"[重连] 自动重连触发 @{time.strftime('%H:%M:%S')} restore={restore}")
        if args:
            try:
                args[0](False)
            except Exception:
                pass
            return None
        return False

    sensor.autoReconnect = True
    sensor.onAutoReconnect = on_auto_reconnect

    try:
        ok = sensor.connect()
    except Exception as e:
        ok = None
        log(f"[连接] connect 抛异常 {type(e).__name__}: {e}")
    log(f"[连接] connect() -> {ok}  state={sensor.deviceState}")
    if ok is not True:
        log("[FAIL] connect 失败，退出")
        try:
            ctrl.terminate()
        except Exception:
            pass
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

    # 设备信息：确认 PPG 通道数
    try:
        dinfo = sensor.getDeviceInfo()
        ppg_ch = getattr(dinfo, "PpgChannelCount", None)
        log(f"[PPG] PpgChannelCount={ppg_ch} PpgSampleRate={getattr(dinfo, 'PpgSampleRate', None)}")
    except Exception as e:
        ppg_ch = None
        log(f"[PPG] getDeviceInfo 抛异常 {type(e).__name__}: {e}")
    if ppg_ch == 0:
        log("[FAIL] 该设备 PpgChannelCount=0，不支持 PPG，退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return

    # 采样率固定 100Hz（best-effort）
    try:
        log(f"[采样率] setParam('PPG_SAMPLE_RATE', '{PPG_SAMPLE_RATE}') -> "
            f"{sensor.setParam('PPG_SAMPLE_RATE', PPG_SAMPLE_RATE)!r}")
    except Exception as e:
        log(f"[采样率] setParam 抛异常 {type(e).__name__}: {e}")

    # 只保留 PPG：有 spec 时按 spec 关掉其它流
    if spec:
        for key, info in (spec.get("streams") or {}).items():
            if key == "NTF_PPG" or not info.get("supported"):
                continue
            try:
                log(f"[数据流] setParam('{key}', 'OFF') -> {sensor.setParam(key, 'OFF')!r}")
            except Exception as e:
                log(f"[数据流] setParam('{key}', 'OFF') 抛异常 {type(e).__name__}: {e}")
    try:
        log(f"[数据流] setParam('NTF_PPG', 'ON') -> {sensor.setParam('NTF_PPG', 'ON')!r}")
    except Exception as e:
        log(f"[数据流] setParam('NTF_PPG', 'ON') 抛异常 {type(e).__name__}: {e}")

    time.sleep(SETTLE_SECONDS)
    try:
        log(f"[PPG] getParam('PPG_SAMPLE_RATE') = {sensor.getParam('PPG_SAMPLE_RATE')!r}")
    except Exception as e:
        log(f"[PPG] getParam 抛异常 {type(e).__name__}: {e}")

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

    # 回调挂载
    power_lock = threading.Lock()
    latest_power = [None]

    def on_power_changed(sensor, level):
        with power_lock:
            latest_power[0] = level

    sensor.onPowerChanged = on_power_changed

    lost = LostSampleTracker()
    err_count = [0]

    def on_error(sensor, reason):
        if lost.feed(reason):
            return
        err_count[0] += 1
        log(f"[ERROR] 设备异常/断连 reason={reason}")

    sensor.onErrorCallback = on_error

    stats = PpgStats()
    sensor.onDataCallback = stats

    try:
        sret = sensor.startDataNotification()
    except Exception as e:
        sret = None
        log(f"[起流] startDataNotification 抛异常 {type(e).__name__}: {e}")
    log(f"[起流] startDataNotification() -> {sret}  isDataTransfering={sensor.isDataTransfering}")
    if sret is not True:
        log("[FAIL] 起流失败，退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return

    # ---------------- 主循环 ----------------
    start_time = time.time()
    exit_reason = ""
    stall_cycles = 0        # 连续零样本窗口
    invalid_cycles = 0      # 连续无效数据窗口
    batt_miss_cycles = 0    # 连续读不到电量且非 Ready 的窗口
    total_samples = 0
    valid_windows = 0
    windows = 0
    ppt_rate = int(PPG_SAMPLE_RATE)

    log("\n列: time=时间  batt=电量  elapsed=运行  batches=批次  samples=样本  "
        "hz=实测Hz  nz%=非零占比  lost%=丢样率  result=判定(OK/INVALID/NODATA)")
    log(_col("time", 10) + _col("batt", 7, "right") + _col("elapsed", 10, "right")
        + _col("batches", 9, "right") + _col("samples", 9, "right") + _col("hz", 9, "right")
        + _col("nz%", 8, "right") + _col("lost%", 8, "right") + _col("result", 10, "right"))

    try:
        while True:
            time.sleep(CHECK_INTERVAL)
            windows += 1
            elapsed = time.time() - start_time

            with power_lock:
                power = latest_power[0]
            if power is None:
                try:
                    power = sensor.getBatteryLevel()
                except Exception:
                    power = None

            snap = stats.take()
            samples = snap["samples"]
            total_samples += samples
            ch = snap["channels"] or (ppg_ch or 2)
            expected = ppt_rate * CHECK_INTERVAL * ch
            achieved = snap["samples"] / (CHECK_INTERVAL * ch) if snap["samples"] else 0.0
            nonzero_ratio = (snap["nonzero"] / snap["samples"] * 100.0) if snap["samples"] else 0.0
            spread = (snap["vmax"] - snap["vmin"]) if (snap["vmin"] is not None) else 0.0
            lost_pct = lost.get()

            # --- 有效性判定 ---
            valid = (samples > 0 and samples >= expected * SAMPLES_SHORTFALL_TOLERANCE
                     and nonzero_ratio > 0 and spread > 0)
            if valid:
                valid_windows += 1
                invalid_cycles = 0
            else:
                invalid_cycles += 1

            # --- 停滞判定 ---
            if samples == 0:
                stall_cycles += 1
            else:
                stall_cycles = 0

            # --- 掉电/掉线判定 ---
            ready = sensor.deviceState == DeviceStateEx.Ready
            if (power is None or power == -1) and not ready:
                batt_miss_cycles += 1
            else:
                batt_miss_cycles = 0

            verdict = "OK" if valid else ("INVALID" if samples else "NODATA")
            if invalid_cycles >= INVALID_WARN_CYCLES and valid is False:
                verdict = "INVALID!"

            log(_col(time.strftime('%H:%M:%S'), 10)
                + _col(f"{power}%" if power is not None else "N/A", 7, "right")
                + _col(_fmt_hms(elapsed), 10, "right")
                + _col(snap["batches"], 9, "right")
                + _col(samples, 9, "right")
                + _col(f"{achieved:.1f}", 9, "right")
                + _col(f"{nonzero_ratio:.1f}", 8, "right")
                + _col(f"{lost_pct:.2f}" if lost_pct is not None else "-", 8, "right")
                + _col(verdict, 10, "right"))

            # --- 退出条件 ---
            if isinstance(power, int) and power != -1 and power <= LOW_BATTERY_EXIT:
                exit_reason = f"电量耗尽（{power}%）"
                break
            if batt_miss_cycles >= DISCONNECT_EXIT_CYCLES:
                exit_reason = "电量读不到且设备非 Ready（判定已断电/掉线）"
                break
            if stall_cycles >= STALL_EXIT_CYCLES:
                exit_reason = f"连续 {STALL_EXIT_CYCLES} 个窗口无 PPG 数据（判定流已停止/断电）"
                break

    except KeyboardInterrupt:
        exit_reason = "Ctrl+C 人工中断"
        log("\n[中断] 收到 Ctrl+C，开始收尾 ...")

    # ---------------- 收尾 ----------------
    dur = time.time() - start_time
    try:
        sensor.stopDataNotification()
    except Exception as e:
        log(f"[收尾] stopDataNotification 抛异常 {type(e).__name__}: {e}")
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
    bin_complete = None
    if have_bin:
        try:
            bin_info = ctrl.getBinFileInfo(bin_path)
        except Exception as e:
            bin_info = None
            log(f"[收尾] getBinFileInfo 抛异常 {type(e).__name__}: {e}")
        bin_valid = bin_info is not None
        if bin_valid and dur > 0:
            try:
                replay_duration = float(bin_info.get("replay_duration"))
                ratio = replay_duration / dur
                bin_complete = ratio >= BIN_COMPLETENESS_RATIO
                log(f"[收尾] bin 完整性 = {'完整' if bin_complete else '不完整'}"
                    f"（replay_duration={replay_duration}s / 起流 {dur:.1f}s = {ratio:.1%}）")
            except (TypeError, ValueError, AttributeError):
                bin_complete = None
                log("[收尾] bin 完整性 = 无法判定（无 replay_duration）")

    log(f"[收尾] SDK 日志目录: {sdk_log_dir}")
    log(f"[收尾] 新增 bin 文件: {new_bins if new_bins else '无'}")
    log(f"[收尾] bin 文件存在 = {have_bin}（{bin_path!r}）")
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

    log("\n" + "=" * 64)
    log(f"[结束] 原因: {exit_reason}")
    log(f"[汇总] 运行 {_fmt_hms(dur)}，窗口 {windows} 个，有效 {valid_windows} 个"
        f"（{valid_windows / windows * 100 if windows else 0:.1f}%），"
        f"PPG 总样本 {total_samples}")
    log(f"[汇总] 中断/异常回调 {err_count[0]} 次，末次 PPG 丢样本率 "
        f"{lost.get() if lost.get() is not None else '无'}")
    log(f"[汇总] bin {'存在' if have_bin else '缺失'}（有效性 "
        f"{'有效' if bin_valid else '无效'}，完整性 "
        f"{'完整' if bin_complete else ('不完整' if bin_complete is False else '无法判定')}）")
    log(f"[汇总] SDK 日志目录: {sdk_log_dir}")
    log("=" * 64)
    log.close()


if __name__ == "__main__":
    main()
