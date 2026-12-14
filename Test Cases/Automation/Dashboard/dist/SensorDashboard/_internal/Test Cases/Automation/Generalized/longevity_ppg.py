# -*- coding: utf-8 -*-
"""Longevity PPG 长稳（USB dongle 后端）：长时间只起 PPG 流，确保 bin 落盘 + debug log 打开。

与 longevity.py 的区别（链路更少）：
  - 连接后不再设置 EMG/EEG 主数据流采样率，也不处理 GEST 手势流
  - 只保留 PPG 一条主数据流：按 spec 把其它 supported 流置 OFF，再 setParam("NTF_PPG","ON")
  - 若 spec 支持 NTF_SPO2，则同时开启：实测 ch0=SpO2(%)、ch1=心率(bpm)，1Hz；
    长稳期间按预热/范围/跳变/长时间不更新/每小时漂移做判定，见文末「SpO2/心率校验」
  - 数据统计只按 getDataType()==DataType.NTF_PPG 计数（其它流若仍下发只做诊断计数，不计入样本）
  - 采样率固定设 PPG_SAMPLE_RATE=100Hz（上位机 App 只有 50/100 两档，spec 中其它档位不使用）
  - 退出规则、bin/log 校验、丢样本统计沿用 longevity.py，仅去掉 EMG/EEG/GEST 相关链路

连接方式：使用 USB dongle（bumble 后端），不使用系统蓝牙（bleak）。
  - 提示用户关闭系统蓝牙，避免走系统蓝牙通道
  - 运行前用 checkSetupDongle() 校验 dongle 就绪（返回 "OK: N"）
  - 说明：Windows 上 getBLEBackendName() 恒返回 "bleak"（不可靠），
    故不以其作为后端判定，仅以 checkSetupDongle() 结果为准（与官方 demo 一致）

用法：
  python longevity_ppg.py            # 使用 config.TARGET_IDENTITY 指定的设备
  python longevity_ppg.py 854A       # 指定目标 identity（须在 config.DEVICES 中定义）

运行策略：
  - 连接后开启 setLogPath + setDebugEnabled(True) + DEBUG_LOG_PATH=True + DEBUG_BLE_DATA_PATH=True
  - 采样率：PPG_SAMPLE_RATE 固定设 100Hz（上位机 App 只有 50/100 两档）
  - startDataNotification 持续起流，周期打印电量/PPG 吞吐/运行时长
  - 退出条件（满足其一即停）：
      1) 运行时长 >= MIN_DURATION_SECONDS（默认 5 小时）
      2) 电量 < LOW_BATTERY_THRESHOLD（默认 5%）
      3) 数据流意外中断（isDataTransfering=False）或设备状态异常（未保持 Ready），
         期间 autoReconnect 自动重连并由 onAutoReconnect 记录事件；
         先进入 RECONNECT_GRACE_SECONDS 宽限期等待自动恢复，超时未恢复才退出
      4) 数据停滞：连续 STALL_CHECK_CYCLES 个周期 PPG batches 无增长
  - 数据质量告警（仅告警/计数，不触发退出）：
      * 样本增量波动>5% 且出现新的 LOST SAMPLE 事件（计入最终报告「严重丢样本」次数）
      * 丢样本以 SDK LOST SAMPLE 通知为权威来源（弃用 getLostPackageCount 求和）
      * 基准期（第3/4/5周期）样本增量波动 >2%
  - 结束时 stopDataNotification + disconnect，导出 bin，并校验 bin 文件存在
  - 支持 Ctrl+C 中断，同样走收尾流程

任何退出路径（包括连接/init/起流失败）都统一走 _teardown() 收尾，
保证 log 目录与 bin 是否存在被打印出来，便于事后定位。

前置条件：
  - 主机(电脑)：系统蓝牙已【关闭】、电源稳定（长时间运行建议插电）
  - USB dongle：已插入并绑定 WinUSB 驱动（可用 sensor/tools/setup_dongle_winusb.ps1）
  - 待测目标设备：上电、在范围内，且 spec 中 NTF_PPG.supported=True（PpgChannelCount>0）；
    该型号还须已在 config.MODEL_SPEC 注册，否则无法加载 spec
"""

import os
import re
import sys
import time
import tempfile
import threading

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import scan_and_match

MIN_DURATION_SECONDS = common.env_int("MIN_DURATION_SECONDS", 5 * 3600)  # 最小运行时长（秒），默认 5 小时
LOW_BATTERY_THRESHOLD = common.env_int("LOW_BATTERY_THRESHOLD", 5)        # 电量低于该百分比则退出
CHECK_INTERVAL = common.env_int("CHECK_INTERVAL", 60)                    # 每 60 秒输出一次状态
BIN_COMPLETENESS_RATIO = 0.99    # bin 录制时长/实际起流时长 的完整度下界
STALL_CHECK_CYCLES = 3           # 连续 N 个周期 batches 无增长即判数据停滞
SAMPLE_DELTA_TOLERANCE = 0.01    # 样本增量波动阈值（±1%），数据量视角的丢包交叉校验
BASELINE_CYCLES = [3, 4, 5]      # 取这几个周期的样本增量均值作为固定基准（跳过启动期前 2 个周期）
BASELINE_DISPERSION_TOLERANCE = 0.02  # 基准期（3/4/5 周期）样本增量之间的最大波动阈值（±2%），超过仅告警不退出
SAMPLE_DROP_TOLERANCE = 0.05     # 样本增量大幅波动阈值（±5%），与丢包叠加时判为数据质量劣化（仅告警统计）
RECONNECT_GRACE_SECONDS = common.env_int("RECONNECT_GRACE_SECONDS", 30)     # 数据流/设备状态异常后的宽限期（秒），等待自动重连恢复，超时未恢复才退出
GRACE_POLL_INTERVAL = 5          # 宽限期内的轮询间隔（秒），尽快感知数据流恢复
SETTLE_SECONDS = 2.0             # setParam 后静置等待设备异步生效
PPG_SAMPLE_RATE = common.env_str("PPG_SAMPLE_RATE", "100")          # 固定 PPG 采样率（上位机 App 只有 50/100 两档）

# ---- SpO2 / 心率校验口径（NTF_SPO2：ch0=SpO2%，ch1=心率 bpm，1Hz）----
SPO2_CH = 0
HR_CH = 1
WARMUP_SECONDS = 60             # 启动期（两通道输出 0 的预热阶段）不参与判定
SPO2_MIN, SPO2_MAX = 90.0, 100.0
HR_MIN, HR_MAX = 40.0, 200.0
HR_MAX_STEP = 30.0              # 相邻有效心率的允许跳变（bpm）
HR_STALE_SECONDS = 300          # PPG 持续但心率值超过该时长不更新，判异常
HR_DRIFT_TOLERANCE = 0.10       # 每小时心率均值相对首小时均值的允许偏移


def _load_spec(target):
    """由匹配到的设备解析其 spec（优先 identity，再按广播名前缀）。"""
    name = getattr(target, "Name", "") or ""
    identity = common.identity_of_device(target)
    if identity:
        try:
            return common.spec_for_identity(identity)
        except Exception as e:
            print(f"[spec] spec_for_identity({identity!r}) 失败: {type(e).__name__}: {e}", flush=True)
    base = re.sub(r"\([0-9A-Fa-f]{4}\)\s*$", "", name).strip()
    if base:
        try:
            return common.load_spec(base)
        except Exception as e:
            print(f"[spec] load_spec({base!r}) 失败: {type(e).__name__}: {e}", flush=True)
    print(f"[FAIL] 无法定位目标设备（name={name!r}）的 spec；"
          f"请确认该型号已在 config.MODEL_SPEC 中注册", flush=True)
    sys.exit(1)


def _list_bins(log_dir):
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
    """列出日志目录中所有 .log 和 .txt 文件，返回 {filename: fullpath}。"""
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


def _dump_ppg_info(sensor):
    """打印 PPG 相关设备信息与当前采样率，确认设置是否生效。"""
    try:
        dinfo = sensor.getDeviceInfo()
    except Exception as e:
        dinfo = None
        print(f"[PPG] getDeviceInfo 抛异常 {type(e).__name__}: {e}", flush=True)

    if dinfo is not None:
        fields = ["PpgChannelCount", "PpgSampleRate", "Spo2ChannelCount", "Spo2SampleRate"]
        info = []
        for f in fields:
            try:
                v = getattr(dinfo, f)
            except Exception:
                continue
            info.append(f"{f}={v}")
        print(f"[PPG] 设备信息: {', '.join(info) if info else '未读到 PPG 相关字段'}", flush=True)

    try:
        cur = sensor.getParam("PPG_SAMPLE_RATE")
    except Exception as e:
        cur = f"抛异常 {type(e).__name__}: {e}"
    print(f"[PPG] getParam('PPG_SAMPLE_RATE')={cur!r}", flush=True)


class PpgCounter:
    """只统计 PPG 流；其它流的下发单独计数，仅用于诊断流隔离是否生效。"""

    def __init__(self):
        self.batches = 0        # PPG 批次数
        self.samples = 0        # PPG 样本数（通道数 × 每批样本数）
        self.calls = 0          # onDataCallback 被调用的次数（诊断：区分"没回调"还是"空回调"）
        self.other_batches = 0  # 非 PPG 批次数（诊断：其它流是否真的关掉了）
        self.lock = threading.Lock()

    def __call__(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        with self.lock:
            self.calls += 1
            for it in items:
                try:
                    dt = it.getDataType()
                except Exception:
                    dt = None
                if dt != DataType.NTF_PPG:
                    self.other_batches += 1
                    continue
                self.batches += 1
                # SDK 1.3.0 移除了 channelSamples，改用 getSampleCount/getChannelCount
                try:
                    n_ch = it.getChannelCount()
                    n_smp = it.getSampleCount()
                except Exception:
                    continue
                if n_ch <= 0 or n_smp <= 0:
                    continue
                self.samples += n_ch * n_smp

    def snapshot(self):
        with self.lock:
            return self.batches, self.samples, self.calls, self.other_batches


class Spo2HrTracker:
    """从 NTF_SPO2 解析 SpO2/心率并做长稳口径校验（实测 ch0=SpO2%，ch1=心率 bpm，1Hz）。

    - 预热：起流后 WARMUP_SECONDS 内不判定（启动期两通道会先输出 0）。
    - 范围：SpO2 ∈ [90,100]%；心率 ∈ [40,200] bpm，0/255/负值记为「心率缺失」。
    - 跳变：相邻有效心率变化 > HR_MAX_STEP 计一次异常。
    - 不更新：由主循环检查 last_hr_ts，PPG 持续但超过 HR_STALE_SECONDS 无新心率计一次异常。
    - 漂移：结束时按小时分桶，各小时均值相对首小时均值偏移 > HR_DRIFT_TOLERANCE 记异常。
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.start_ts = None       # 起流时刻，由主循环设置
        self.series = []           # [(ts, spo2, hr)]
        self.spo2_bad = 0
        self.hr_bad = 0
        self.hr_step_bad = 0
        self.hr_missing = 0
        self.hr_valid = 0
        self.last_valid_hr = None
        self.last_hr_ts = None

    def __call__(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for it in items:
            try:
                if it.getDataType() != DataType.NTF_SPO2:
                    continue
                n_ch = it.getChannelCount()
                n_smp = it.getSampleCount()
            except Exception:
                continue
            if n_ch <= HR_CH or n_smp <= 0:
                continue
            ts = time.time()
            with self.lock:
                for si in range(n_smp):
                    try:
                        spo2 = float(it.getData(SPO2_CH, si))
                        hr = float(it.getData(HR_CH, si))
                    except Exception:
                        continue
                    self.series.append((ts, spo2, hr))
                    if self.start_ts is None or ts - self.start_ts < WARMUP_SECONDS:
                        continue
                    if not (SPO2_MIN <= spo2 <= SPO2_MAX):
                        self.spo2_bad += 1
                    if hr <= 0 or hr >= 255:
                        self.hr_missing += 1
                        continue
                    if not (HR_MIN <= hr <= HR_MAX):
                        self.hr_bad += 1
                        continue
                    if self.last_valid_hr is not None and abs(hr - self.last_valid_hr) > HR_MAX_STEP:
                        self.hr_step_bad += 1
                    self.hr_valid += 1
                    self.last_valid_hr = hr
                    self.last_hr_ts = ts

    def status(self):
        with self.lock:
            return {
                "spo2_bad": self.spo2_bad,
                "hr_bad": self.hr_bad,
                "hr_step_bad": self.hr_step_bad,
                "hr_missing": self.hr_missing,
                "hr_valid": self.hr_valid,
                "last_hr": self.last_valid_hr,
                "last_hr_ts": self.last_hr_ts,
                "samples": len(self.series),
            }

    def hourly_hr(self):
        """预热后有效心率按小时分桶求均值，返回 {hour_index: mean}。"""
        with self.lock:
            start, series = self.start_ts, list(self.series)
        buckets = {}
        if start is None:
            return {}
        for ts, _spo2, hr in series:
            if ts - start < WARMUP_SECONDS:
                continue
            if hr <= 0 or hr >= 255 or not (HR_MIN <= hr <= HR_MAX):
                continue
            idx = int((ts - start - WARMUP_SECONDS) // 3600)
            buckets.setdefault(idx, []).append(hr)
        return {i: sum(v) / len(v) for i, v in buckets.items() if v}


class LostSampleTracker:
    """以 SDK 的 LOST SAMPLE 通知为丢包权威来源（弃用 getLostPackageCount 求和）。

    SDK 在 BLE 包序号跳号时通过 onError 回调发 reason="MSG|LOST SAMPLE|MAC|...|TYPE|...|"。
    关键字段：
      TYPE      DataType 十进制值（24=PPG, 16=EEG, 8=EMG, ...）
      PERCENT   该流丢样本率（%），= TOTAL / COUNTER，是权威口径
      TOTAL     该流累计丢样本数（累计值，取最新即可，不能跨事件求和）
      COUNTER   该流累计收到样本数
    同一 TYPE 的 TOTAL 为累计值，本类只保存最新值，不做求和，避免重复累加。
    """
    _TYPE_NAMES = {
        1: "ACC", 2: "GYRO", 4: "EULER", 5: "QUAT", 7: "GEST",
        8: "EMG", 16: "EEG", 17: "ECG", 18: "IMPEDANCE", 19: "IMU",
        20: "ADS", 21: "BRTH", 22: "IMP_EXT", 23: "SPO2", 24: "PPG",
    }

    def __init__(self):
        self.lock = threading.Lock()
        self.events = 0            # LOST SAMPLE 事件总数
        self.by_type = {}          # TYPE(int) -> {"percent","total","counter","mac"}
        self.last_reason = None    # 最近一条原始 reason（诊断）

    @staticmethod
    def parse(reason):
        """解析 reason；非 LOST SAMPLE 返回 None，否则返回字段 dict（key 大写）。"""
        if not isinstance(reason, str):
            return None
        parts = [p.strip() for p in reason.split("|")]
        if len(parts) < 2 or parts[0].upper() != "MSG" or parts[1].upper() != "LOST SAMPLE":
            return None
        kv = {}
        i = 2
        while i + 1 < len(parts):
            kv[parts[i].upper()] = parts[i + 1]
            i += 2
        return kv

    def feed(self, reason):
        """喂入一条 onError 的 reason；若是 LOST SAMPLE 则解析并记录，返回 True。"""
        kv = self.parse(reason)
        if kv is None:
            return False
        with self.lock:
            self.events += 1
            self.last_reason = reason

            def _int(v):
                try:
                    return int(v)
                except (TypeError, ValueError):
                    return None

            def _float(v):
                try:
                    return float(v)
                except (TypeError, ValueError):
                    return None

            t = _int(kv.get("TYPE", ""))
            stat = {
                "percent": _float(kv.get("PERCENT", "")),
                "total": _int(kv.get("TOTAL", "")),
                "counter": _int(kv.get("COUNTER", "")),
                "mac": kv.get("MAC", "?"),
            }
            if t is not None:
                self.by_type[t] = stat
            return True

    def snapshot(self):
        with self.lock:
            return self.events, dict(self.by_type), self.last_reason

    def worst_percent(self):
        """返回所有流里最高的丢样本率(%)；无有效数据返回 None。"""
        with self.lock:
            percents = [s["percent"] for s in self.by_type.values()
                        if isinstance(s.get("percent"), (int, float))]
        return max(percents) if percents else None

    def type_name(self, t):
        return self._TYPE_NAMES.get(t, f"TYPE_{t}")


def _teardown(ctrl, sensor, log_dir, bins_before, stream_seconds=None):
    """统一收尾：尝试停流/断开、导出并校验 bin、打印 log 目录，并清理资源。

    任何退出路径都调用本函数，确保 log 目录和 bin 是否存在能被打印出来。
    stream_seconds 为实际起流时长（秒），用于校验 bin 录制完整性；None 表示未起流，跳过完整性校验。
    返回 (have_bin, bin_path, bin_valid, bin_complete)：
      bin_valid     : getBinFileInfo 返回非 None（bin 可回放/可解析）
      bin_complete  : replay_duration >= stream_seconds * BIN_COMPLETENESS_RATIO；无法判定时 None
    """
    ble_path = None
    if sensor is not None:
        try:
            sensor.stopDataNotification()
        except Exception as e:
            print(f"[收尾] stopDataNotification 抛异常 {type(e).__name__}: {e}", flush=True)
        try:
            ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
        except Exception as e:
            print(f"[收尾] getParam('DEBUG_BLE_DATA_PATH') 抛异常 {type(e).__name__}: {e}", flush=True)
        try:
            sensor.disconnect()
        except Exception as e:
            print(f"[收尾] disconnect 抛异常 {type(e).__name__}: {e}", flush=True)
        # 断开后再取一次路径，导出发生在断开之后
        if not (isinstance(ble_path, str) and ble_path.strip()):
            try:
                ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
            except Exception:
                pass

    time.sleep(0.5)

    bins_after = _list_bins(log_dir)
    new_bins = sorted(set(bins_after.keys()) - set(bins_before.keys()))
    # getParam 可能返回 'Error: xxx' 等错误字符串而非真实路径；
    # 只有指向真实存在的文件才可信，否则回退到目录扫描（bin 实际可能已落盘）
    bin_path = ble_path if (isinstance(ble_path, str) and ble_path.strip()) else None
    if not (bin_path and os.path.isfile(bin_path)):
        bin_path = bins_after[new_bins[0]] if new_bins else None
    have_bin = bool(bin_path) and os.path.isfile(bin_path)

    print(f"[收尾] log 目录: {log_dir}", flush=True)
    print(f"[收尾] getParam('DEBUG_BLE_DATA_PATH') = {ble_path!r}", flush=True)
    print(f"[收尾] 新增 bin 文件: {new_bins if new_bins else '无'}", flush=True)
    print(f"[收尾] bin 文件存在 = {have_bin}（{bin_path!r}）", flush=True)

    # ---- bin 数据质量判断：有效性（可解析）+ 完整性（录制时长达标）----
    bin_valid = False
    bin_complete = None
    if have_bin:
        try:
            bin_info = ctrl.getBinFileInfo(bin_path)
        except Exception as e:
            bin_info = None
            print(f"[收尾] getBinFileInfo 抛异常 {type(e).__name__}: {e}", flush=True)
        bin_valid = bin_info is not None
        print(f"[收尾] bin 有效性 = {'有效' if bin_valid else '无效'}"
              f"（getBinFileInfo 返回 {'dict' if bin_valid else 'None'}）", flush=True)

        if bin_valid and stream_seconds:
            try:
                replay_duration = bin_info.get("replay_duration")
            except Exception:
                replay_duration = None
            if replay_duration is not None:
                try:
                    ratio = float(replay_duration) / float(stream_seconds)
                    bin_complete = ratio >= BIN_COMPLETENESS_RATIO
                    print(f"[收尾] bin 完整性 = {'完整' if bin_complete else '不完整'}"
                          f"（replay_duration={replay_duration}s / 起流 {stream_seconds:.1f}s = {ratio:.1%}）", flush=True)
                except (TypeError, ValueError):
                    print(f"[收尾] bin 完整性 = 无法判定（replay_duration={replay_duration!r}）", flush=True)
            else:
                print("[收尾] bin 完整性 = 无法判定（无 replay_duration 字段）", flush=True)

    if sensor is not None:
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

    return have_bin, bin_path, bin_valid, bin_complete


def _resolve_target_identity():
    """解析命令行参数指定的目标 identity。

    用法：python longevity_ppg.py [identity]
      - 提供参数：作为目标 identity（覆盖 config.TARGET_IDENTITY）
      - 未提供：返回 None，走 config 默认（common.TARGET_IDENTITIES）

    参数 identity 必须在 config.DEVICES 中定义，否则报错退出。
    """
    if len(sys.argv) <= 1:
        return None
    tid = sys.argv[1].strip().upper()
    if not tid:
        print("[错误] 命令行参数 identity 为空", flush=True)
        raise SystemExit(1)
    defined = {(c.get("identity") or "").strip().upper() for c in config.DEVICES}
    if tid not in defined:
        print(f"[错误] 命令行指定的 identity {tid} 未在 config.DEVICES 中定义", flush=True)
        print(f"[错误] 已定义 identity: {sorted(defined)}", flush=True)
        raise SystemExit(1)
    return tid


def main():
    target_identity = _resolve_target_identity()
    ctrl = SensorController()

    print("=" * 60, flush=True)
    print("Longevity PPG 长稳（USB dongle 后端）：只起 PPG 流 + bin 落盘 + debug log", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    backend = ctrl.getBLEBackendName()
    print(f"ble backend = {backend}", flush=True)

    # dongle 就绪检查；dongle 已可用时返回 "OK: N"，不会触发提权
    try:
        dongle_ok = ctrl.checkSetupDongle()
    except Exception as e:
        dongle_ok = None
        print(f"[dongle] checkSetupDongle() 抛异常 {type(e).__name__}: {e}", flush=True)
    print(f"[dongle] checkSetupDongle() -> {dongle_ok!r}", flush=True)
    if not (isinstance(dongle_ok, str) and dongle_ok.startswith("OK")):
        print("[FAIL] USB dongle 未就绪（backend 非 dongle），稳定性测试不支持非 dongle 后端，已退出。", flush=True)
        ctrl.terminate()
        return
    print("[dongle] 提醒：已确认 backend 为 USB dongle（稳定性测试仅支持 dongle），继续执行。", flush=True)

    print(f"最小运行时长: {MIN_DURATION_SECONDS}s（{MIN_DURATION_SECONDS / 3600:.1f} 小时）", flush=True)
    print(f"低电量退出阈值: {LOW_BATTERY_THRESHOLD}%", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：系统蓝牙已【关闭】、建议插电", flush=True)
    print("  - USB dongle：已插入并绑定 WinUSB 驱动", flush=True)
    print("  - 待测目标设备：上电、在范围内，且支持 PPG", flush=True)

    input("\n>>> [人工操作] 请确认：1) 系统蓝牙已【关闭】；2) USB dongle 已插入；"
          "3) 目标设备已【开机】且在范围内。本脚本将长时间运行，完成后按回车开始 ...")

    # 受控日志目录（固定前缀，便于结束后定位）
    log_dir = tempfile.mkdtemp(prefix="sdklog_longevity_ppg_")
    print(f"\n[日志目录] 使用受控目录 {log_dir}", flush=True)
    log_files_before = _list_log_files(log_dir)
    try:
        ctrl.setLogPath(True, log_dir)
    except Exception as e:
        print(f"[日志目录] setLogPath 抛异常 {type(e).__name__}: {e}", flush=True)

    # log 打开校验：setDebugEnabled(True) 后应在日志目录创建 .log/.txt 文件
    log_opened = False
    try:
        ctrl.setDebugEnabled(True)
        print("[日志] SensorController.setDebugEnabled(True) 已开启", flush=True)
        time.sleep(2.0)
        log_files_after = _list_log_files(log_dir)
        new_logs = sorted(set(log_files_after.keys()) - set(log_files_before.keys()))
        log_opened = bool(new_logs) or (bool(log_files_after) and not log_files_before)
        if log_opened:
            print(f"[日志] 校验通过：已创建日志文件 {list(log_files_after.keys())}", flush=True)
        else:
            print("[日志] 校验失败：setDebugEnabled(True) 后日志目录中未发现 .log/.txt 文件", flush=True)
    except Exception as e:
        print(f"[日志] setDebugEnabled(True) 抛异常 {type(e).__name__}: {e}", flush=True)

    bins_before = _list_bins(log_dir)

    sensor = None

    # 扫描匹配
    if target_identity:
        print(f"\n[扫描] 目标 identity: {target_identity}（命令行指定）", flush=True)
    else:
        print(f"\n[扫描] 目标 identity: {common.TARGET_IDENTITIES}（config 默认）", flush=True)
    target, devices = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS, target_identity=target_identity)
    if target is None:
        print("[FAIL] 未匹配到目标设备，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return
    name = getattr(target, 'Name', '?')
    addr = getattr(target, 'Address', '?')
    print(f"[扫描] 目标设备: {name} {addr}", flush=True)

    # 加载 spec，确认该型号支持 PPG，并取 PPG 采样率档位
    spec = _load_spec(target)
    ppg_stream = (spec.get("streams") or {}).get("NTF_PPG") or {}
    if not ppg_stream.get("supported"):
        print(f"[FAIL] 模型 {spec.get('model')} 的 spec 标记不支持 PPG"
              f"（PpgChannelCount={ppg_stream.get('channels', 0)}），无法做 PPG 长稳，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    ppg_entry = (spec.get("sample_rates") or {}).get("PPG_SAMPLE_RATE") or {}
    ppg_rates = ppg_entry.get("rates") or []
    ppg_settable = bool(ppg_entry.get("settable", False))
    # NTF_SPO2（spec 支持时开启）：ch0=SpO2%，ch1=心率 bpm，1Hz，用于长稳期间的心率校验
    spo2_stream = (spec.get("streams") or {}).get("NTF_SPO2") or {}
    spo2_supported = bool(spo2_stream.get("supported")) and int(spo2_stream.get("channels") or 0) > HR_CH
    print(f"[spec] 模型={spec.get('model')} PPG 通道={ppg_stream.get('channels')} "
          f"spec 档位={ppg_rates or '无'} 本次固定使用={PPG_SAMPLE_RATE}Hz"
          f"（settable={ppg_settable}）  SPO2="
          f"{'开启（ch0=SpO2%, ch1=HR）' if spo2_supported else '不支持，跳过心率校验'}", flush=True)

    # requireSensor
    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    # 自动重连：异常断连后自动恢复数据流，并记录每次重连事件（终端 + SDK log）
    reconnect_lock = threading.Lock()
    reconnect_events = []

    def on_auto_reconnect(sensor, restore, *args):
        ts = time.time()
        name = getattr(getattr(sensor, 'BLEDevice', None), 'Name', '?')
        addr = getattr(getattr(sensor, 'BLEDevice', None), 'Address', '?')
        msg = (f"自动重连触发: {name} {addr} restore={restore} "
               f"@{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(ts))}")
        with reconnect_lock:
            reconnect_events.append(msg)
        print(f"\n[重连] {msg}", flush=True)
        try:
            ctrl.log(f"[LongevityPPG] {msg}", "W")
        except Exception as e:
            print(f"[重连] ctrl.log 写日志抛异常 {type(e).__name__}: {e}", flush=True)
        # 不接管恢复：让 SDK 走默认流程（重连 -> init(原参数) -> 重放 setParam -> startDataNotification）
        if args:
            try:
                args[0](False)
            except Exception:
                pass
            return None
        return False

    sensor.autoReconnect = True
    sensor.onAutoReconnect = on_auto_reconnect

    # connect
    try:
        ok = sensor.connect()
    except Exception as e:
        ok = None
        print(f"[连接] connect 抛异常 {type(e).__name__}: {e}", flush=True)
    print(f"[连接] SensorProfile.connect() -> {ok}  state={sensor.deviceState}", flush=True)
    if ok is not True:
        print("[FAIL] connect 失败，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    t0 = time.time()
    while time.time() - t0 < 15 and sensor.deviceState != DeviceStateEx.Ready:
        time.sleep(0.2)
    if sensor.deviceState != DeviceStateEx.Ready:
        print(f"[FAIL] 未到达 Ready（state={sensor.deviceState}），退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    # init
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
    except Exception as e:
        iret = None
        print(f"[init] init 抛异常 {type(e).__name__}: {e}", flush=True)
    print(f"[init] SensorProfile.init() -> {iret}  hasInited={sensor.hasInited}", flush=True)
    if iret is not True:
        print("[FAIL] init 失败，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    # 固定设置 PPG 采样率 100Hz（上位机软件只提供 50/100 两档）
    if ppg_settable:
        try:
            rate_ret = sensor.setParam("PPG_SAMPLE_RATE", PPG_SAMPLE_RATE)
            print(f"[采样率] setParam('PPG_SAMPLE_RATE', '{PPG_SAMPLE_RATE}') -> {rate_ret!r}", flush=True)
        except Exception as e:
            print(f"[采样率] setParam('PPG_SAMPLE_RATE', '{PPG_SAMPLE_RATE}') 抛异常 {type(e).__name__}: {e}", flush=True)
    else:
        print("[采样率] spec 标记 PPG_SAMPLE_RATE 不可设置，保持设备默认", flush=True)

    # 只保留 PPG（+SPO2）：按 spec 把其它 supported 流置 OFF（best-effort，失败不阻断）
    streams = spec.get("streams") or {}
    for key, info in streams.items():
        if key in ("NTF_PPG", "NTF_SPO2") or not info.get("supported"):
            continue
        try:
            r = sensor.setParam(key, "OFF")
            print(f"[数据流] setParam('{key}', 'OFF') -> {r!r}", flush=True)
        except Exception as e:
            print(f"[数据流] setParam('{key}', 'OFF') 抛异常 {type(e).__name__}: {e}", flush=True)
    try:
        ppg_ret = sensor.setParam("NTF_PPG", "ON")
        print(f"[数据流] setParam('NTF_PPG', 'ON') -> {ppg_ret!r}", flush=True)
    except Exception as e:
        print(f"[数据流] setParam('NTF_PPG', 'ON') 抛异常 {type(e).__name__}: {e}", flush=True)

    # 开启 SPO2 流（心率随该流 ch1 下发）
    if spo2_supported:
        try:
            spo2_ret = sensor.setParam("NTF_SPO2", "ON")
            print(f"[数据流] setParam('NTF_SPO2', 'ON') -> {spo2_ret!r}", flush=True)
        except Exception as e:
            print(f"[数据流] setParam('NTF_SPO2', 'ON') 抛异常 {type(e).__name__}: {e}", flush=True)

    # 静置等待采样率/流开关异步生效
    time.sleep(SETTLE_SECONDS)

    # 采样率信息：确认设置生效
    _dump_ppg_info(sensor)

    # 开启 profile 日志与 bin 导出
    try:
        sensor.setParam("DEBUG_LOG_PATH", "True")
        print("[日志] SensorProfile.setParam('DEBUG_LOG_PATH', 'True') 已开启", flush=True)
    except Exception as e:
        print(f"[日志] setParam('DEBUG_LOG_PATH') 抛异常 {type(e).__name__}: {e}", flush=True)
    try:
        bret = sensor.setParam("DEBUG_BLE_DATA_PATH", "True")
        print(f"[bin] SensorProfile.setParam('DEBUG_BLE_DATA_PATH', 'True') -> {bret!r}", flush=True)
    except Exception as e:
        print(f"[bin] setParam('DEBUG_BLE_DATA_PATH') 抛异常 {type(e).__name__}: {e}", flush=True)

    # 电量回调
    lock = threading.Lock()
    latest_power = [None]

    def on_power_changed(sensor, level):
        with lock:
            latest_power[0] = level

    sensor.onPowerChanged = on_power_changed

    # 丢样本追踪器：以 SDK LOST SAMPLE 通知为丢包权威来源
    lost_tracker = LostSampleTracker()

    # 错误回调：区分「丢样本通知」与「真正断连/异常」
    #   - LOST SAMPLE 只是 BLE 序号跳号的丢样本告警，交给 lost_tracker 统计，不按错误级刷屏
    #   - 其它 reason 才是设备断连/异常，立即打印 + 写 SDK 错误日志
    def on_error(sensor, reason):
        if lost_tracker.feed(reason):
            return
        name = getattr(getattr(sensor, 'BLEDevice', None), 'Name', '?')
        addr = getattr(getattr(sensor, 'BLEDevice', None), 'Address', '?')
        msg = f"设备异常/断连: {name} {addr} reason={reason}"
        print(f"\n[ERROR] {msg}", flush=True)
        try:
            ctrl.log(f"[LongevityPPG] {msg}", "E")
        except Exception as e:
            print(f"[ERROR] ctrl.log 写错误日志抛异常 {type(e).__name__}: {e}", flush=True)

    sensor.onErrorCallback = on_error

    # 数据回调：PPG 只统计吞吐；SPO2 解析 SpO2%/心率并做长稳校验
    counter = PpgCounter()
    spo2_hr = Spo2HrTracker()

    def on_data(sensor, data):
        counter(sensor, data)
        if spo2_supported:
            spo2_hr(sensor, data)

    sensor.onDataCallback = on_data

    # 起流
    try:
        sret = sensor.startDataNotification()
    except Exception as e:
        sret = None
        print(f"[起流] startDataNotification 抛异常 {type(e).__name__}: {e}", flush=True)
    print(f"[起流] SensorProfile.startDataNotification() -> {sret}  "
          f"isDataTransfering={sensor.isDataTransfering}", flush=True)
    if sret is not True:
        print("[FAIL] 起流失败，退出", flush=True)
        _teardown(ctrl, sensor, log_dir, bins_before)
        return

    # ---- 长稳循环 ----
    start_time = time.time()
    spo2_hr.start_ts = start_time
    exit_reason = ""
    last_batches = None      # 上一周期 PPG batches，用于数据停滞检测
    stall_cycles = 0         # 连续无增长的周期数
    power_unknown_warned = False  # 电量 -1 是否已写错误日志
    baseline_samples = None  # 样本增量基准（第 3/4/5 个周期均值确定）
    prev_samples = 0         # 上一周期累计样本数
    prev_lost_events = 0     # 上一周期累计 LOST SAMPLE 事件数
    cycle_index = 0          # 周期计数（第 1/2 周期为启动期跳过，第 3/4/5 周期定基准，第 6 周期起校验）
    baseline_window = []     # 用于计算基准的样本增量（第 3/4/5 个周期）
    drop_loss_cycles = 0     # 累计「样本增量波动>5% 且出现新的丢样本事件」的周期数（仅计数不退出）
    drop_started_at = None   # 数据流/设备状态异常的起始时刻（进入宽限期等待自动重连）
    hr_stale_count = 0       # 心率长时间不更新（>HR_STALE_SECONDS）的次数
    hr_stale_flag = False    # 当前是否处于「心率不更新」告警中（避免重复计数）

    def _fmt_hms(sec):
        h = int(sec // 3600)
        m = int((sec % 3600) // 60)
        s = int(sec % 60)
        return f"{h:02d}:{m:02d}:{s:02d}"

    try:
        while True:
            elapsed = time.time() - start_time
            with lock:
                power = latest_power[0]
            if power is None:
                try:
                    power = sensor.getBatteryLevel()
                except Exception:
                    power = None

            # 电量 -1 兜底：写入错误日志（仅首次，避免每周期刷屏）
            if power is None or power == -1:
                if not power_unknown_warned:
                    try:
                        ctrl.log(f"[LongevityPPG] 电量未知（power={power!r}），低电量退出条件将失效，仅依赖时长退出", "E")
                    except Exception as e:
                        print(f"[电量] ctrl.log 写错误日志抛异常 {type(e).__name__}: {e}", flush=True)
                    print(f"[电量] 未知（power={power!r}），已写入错误日志；低电量退出条件失效", flush=True)
                    power_unknown_warned = True

            # 退出条件 1：电量低于阈值
            if isinstance(power, int) and 0 <= power < LOW_BATTERY_THRESHOLD:
                exit_reason = f"电量 {power}% < {LOW_BATTERY_THRESHOLD}%"
                break

            # 退出条件 2：达到最小运行时长
            if elapsed >= MIN_DURATION_SECONDS:
                exit_reason = f"达到最小运行时长 {MIN_DURATION_SECONDS}s"
                break

            # 退出条件 3：数据流/设备状态异常（宽限期等待自动重连，超时未恢复才退出）
            transferring_ok = sensor.isDataTransfering is True
            ready_ok = sensor.deviceState == DeviceStateEx.Ready
            if not transferring_ok or not ready_ok:
                if drop_started_at is None:
                    drop_started_at = time.time()
                    drop_details = []
                    if not transferring_ok:
                        drop_details.append(f"isDataTransfering={sensor.isDataTransfering}")
                    if not ready_ok:
                        drop_details.append(f"deviceState={sensor.deviceState}")
                    print(f"[告警] 数据流/设备状态异常（{', '.join(drop_details)}），"
                          f"进入 {RECONNECT_GRACE_SECONDS}s 宽限期等待自动重连 ...", flush=True)
                    try:
                        ctrl.log(f"[LongevityPPG] 数据流/设备状态异常（{', '.join(drop_details)}），"
                                 f"进入 {RECONNECT_GRACE_SECONDS}s 宽限期等待自动重连", "W")
                    except Exception as e:
                        print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)
                grace_elapsed = time.time() - drop_started_at
                if transferring_ok and ready_ok:
                    print(f"[恢复] 数据流已自动恢复（isDataTransfering=True, deviceState=Ready），"
                          f"断连持续 {grace_elapsed:.1f}s", flush=True)
                    try:
                        ctrl.log(f"[LongevityPPG] 数据流已自动恢复（断连持续 {grace_elapsed:.1f}s）", "W")
                    except Exception as e:
                        print(f"[恢复] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)
                    drop_started_at = None
                elif grace_elapsed >= RECONNECT_GRACE_SECONDS:
                    exit_reason = (f"数据流中断且 {RECONNECT_GRACE_SECONDS}s 内未自动恢复"
                                   f"（isDataTransfering={sensor.isDataTransfering}, "
                                   f"deviceState={sensor.deviceState}）")
                    break
                else:
                    # 宽限期内短轮询，尽快感知恢复
                    time.sleep(GRACE_POLL_INTERVAL)
                    continue

            batches, samples, calls, other_batches = counter.snapshot()
            lost_events, lost_by_type, _ = lost_tracker.snapshot()
            lost_worst = lost_tracker.worst_percent()

            # ---- 样本增量 ±1% 校验（第 1/2 周期跳过，第 3/4/5 周期均值定基准，第 6 周期起校验）----
            delta_samples = samples - prev_samples
            prev_samples = samples
            cycle_index += 1

            sample_ratio = None  # 本周期样本增量相对固定基准的波动比例（未定基准时为 None）
            if cycle_index in BASELINE_CYCLES:
                baseline_window.append(delta_samples)
                if cycle_index == BASELINE_CYCLES[-1]:
                    baseline_samples = sum(baseline_window) / len(baseline_window)
                    print(f"[基准] PPG 样本增量基准 = {baseline_samples:.0f} 样本/周期"
                          f"（第{'/'.join(map(str, BASELINE_CYCLES))}个周期均值，{CHECK_INTERVAL}s/周期）", flush=True)
                    # 基准期一致性校验：第 3/4/5 周期样本增量波动超过 2% 仅告警（不退出，供最终报告）
                    if baseline_samples:
                        max_dev = max(abs(d - baseline_samples) for d in baseline_window) / baseline_samples
                        if max_dev > BASELINE_DISPERSION_TOLERANCE:
                            warn = (f"基准期 PPG 样本增量波动过大: 第{'/'.join(map(str, BASELINE_CYCLES))}个周期"
                                    f"样本增量={baseline_window}，最大偏差 {max_dev:.2%} > {BASELINE_DISPERSION_TOLERANCE:.1%}")
                            print(f"[告警] {warn}", flush=True)
                            try:
                                ctrl.log(f"[LongevityPPG] {warn}", "E")
                            except Exception as e:
                                print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)
            elif cycle_index > BASELINE_CYCLES[-1] and baseline_samples:
                sample_ratio = abs(delta_samples - baseline_samples) / baseline_samples
                if sample_ratio > SAMPLE_DELTA_TOLERANCE:
                    warn = (f"PPG 样本增量异常: 本周期 {delta_samples} vs 基准 {baseline_samples:.0f}"
                            f"（波动 {sample_ratio:.2%} > {SAMPLE_DELTA_TOLERANCE:.1%}）")
                    print(f"[告警] {warn}", flush=True)
                    try:
                        ctrl.log(f"[LongevityPPG] {warn}", "W")
                    except Exception as e:
                        print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)

            # ---- 丢样本检测（以 SDK LOST SAMPLE 事件为权威来源）----
            delta_lost_events = lost_events - prev_lost_events
            prev_lost_events = lost_events
            if delta_lost_events > 0:
                summaries = []
                for t, s in sorted(lost_by_type.items()):
                    pct = s.get("percent")
                    pct_s = f"{pct:.4f}%" if isinstance(pct, (int, float)) else "?"
                    summaries.append(f"{lost_tracker.type_name(t)}:{pct_s}(累计丢{s.get('total')})")
                warn = (f"检测到丢样本: 本周期新增 {delta_lost_events} 次 LOST SAMPLE 事件"
                        f"（累计 {lost_events} 次）; 各流丢样本率 -> "
                        + (", ".join(summaries) if summaries else "无"))
                print(f"[告警] {warn}", flush=True)
                try:
                    ctrl.log(f"[LongevityPPG] {warn}", "W")
                except Exception as e:
                    print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)

            # ---- 告警统计：样本大幅波动(>5%) 且出现新的丢样本事件（仅告警计数，不退出）----
            if sample_ratio is not None and sample_ratio > SAMPLE_DROP_TOLERANCE and delta_lost_events > 0:
                drop_loss_cycles += 1
                print(f"[告警] 样本大幅波动且出现丢样本: 波动 {sample_ratio:.2%}(>{SAMPLE_DROP_TOLERANCE:.0%})、"
                      f"本周期新增 LOST SAMPLE {delta_lost_events} 次，累计 {drop_loss_cycles} 次", flush=True)
                try:
                    ctrl.log(f"[LongevityPPG] 样本大幅波动且出现丢样本: 波动 {sample_ratio:.2%}、"
                             f"本周期新增 LOST SAMPLE {delta_lost_events} 次，累计 {drop_loss_cycles} 次", "W")
                except Exception as e:
                    print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)

            # 退出条件 4：数据停滞（连续 STALL_CHECK_CYCLES 个周期 PPG batches 无增长）
            if last_batches is not None and batches == last_batches:
                stall_cycles += 1
                if stall_cycles >= STALL_CHECK_CYCLES:
                    exit_reason = (f"PPG 数据停滞：连续 {STALL_CHECK_CYCLES} 个周期"
                                   f"（约 {STALL_CHECK_CYCLES * CHECK_INTERVAL}s）batches 无增长（batches={batches}）")
                    break
            else:
                stall_cycles = 0
            last_batches = batches

            lost_worst_s = f"{lost_worst:.4f}%" if isinstance(lost_worst, (int, float)) else "N/A"
            # SpO2/心率：PPG 仍在出数但心率长时间不更新 -> 记一次异常
            if spo2_supported:
                st = spo2_hr.status()
                last_hr_ts = st["last_hr_ts"]
                if (elapsed > WARMUP_SECONDS and last_hr_ts is not None
                        and time.time() - last_hr_ts > HR_STALE_SECONDS):
                    if not hr_stale_flag:
                        hr_stale_flag = True
                        hr_stale_count += 1
                        warn = (f"心率超过 {HR_STALE_SECONDS}s 未更新（最后更新 "
                                f"{time.strftime('%H:%M:%S', time.localtime(last_hr_ts))}）")
                        print(f"\n[告警] {warn}", flush=True)
                        try:
                            ctrl.log(f"[LongevityPPG] {warn}", "W")
                        except Exception as e:
                            print(f"[告警] ctrl.log 抛异常 {type(e).__name__}: {e}", flush=True)
                else:
                    hr_stale_flag = False
                hr_s = (f"SpO2={st['samples']}样本 SpO2异常={st['spo2_bad']} "
                        f"HR={st['last_hr']} 心率异常={st['hr_bad']}/跳变={st['hr_step_bad']}/"
                        f"缺失={st['hr_missing']}/有效={st['hr_valid']}")
            else:
                hr_s = "SpO2=不支持"
            print(f"[状态][pid={os.getpid()}] {_fmt_hms(elapsed)}  电量={power}%  "
                  f"PPG={batches}批/{samples}样本  回调={calls}次  其它流={other_batches}批  "
                  f"LOST_SAMPLE事件={lost_events}次  最差丢样本率={lost_worst_s}  {hr_s}", flush=True)
            time.sleep(CHECK_INTERVAL)
    except KeyboardInterrupt:
        exit_reason = "用户手动中断（Ctrl+C）"

    print(f"\n[退出] 原因: {exit_reason}  总运行时长 {_fmt_hms(time.time() - start_time)}", flush=True)

    stream_seconds = time.time() - start_time
    have_bin, bin_path, bin_valid, bin_complete = _teardown(
        ctrl, sensor, log_dir, bins_before, stream_seconds=stream_seconds)

    # SpO2/心率结束时汇总：状态计数 + 每小时均值 + 漂移超限的小时
    spo2_status = spo2_hr.status() if spo2_supported else None
    hourly_hr = spo2_hr.hourly_hr() if spo2_supported else {}
    drift_bad_hours = []
    if hourly_hr.get(0):
        base_mean = hourly_hr[0]
        drift_bad_hours = [(i, m) for i, m in sorted(hourly_hr.items())
                           if i > 0 and abs(m - base_mean) / base_mean > HR_DRIFT_TOLERANCE]

    print("\n" + "=" * 60, flush=True)
    print("Longevity PPG 结果", flush=True)
    print("=" * 60, flush=True)
    print(f"  退出原因: {exit_reason}", flush=True)
    print(f"  运行时长: {_fmt_hms(stream_seconds)}", flush=True)
    print(f"  日志目录: {log_dir}", flush=True)
    print(f"  debug 日志: {'已打开' if log_opened else '未打开'}", flush=True)
    print(f"  bin 文件: {'存在' if have_bin else '缺失'}（{bin_path!r}）", flush=True)
    if reconnect_events:
        print(f"  自动重连: 共 {len(reconnect_events)} 次", flush=True)
        for _ev in reconnect_events:
            print(f"    - {_ev}", flush=True)
    else:
        print(f"  自动重连: 0 次", flush=True)
    print(f"  严重丢样本: {drop_loss_cycles} 次（样本增量波动>5% 且本周期出现 LOST SAMPLE 事件）", flush=True)
    lost_events, lost_by_type, _ = lost_tracker.snapshot()
    lost_worst = lost_tracker.worst_percent()
    if lost_events:
        lost_worst_s = f"{lost_worst:.4f}%" if isinstance(lost_worst, (int, float)) else "N/A"
        print(f"  丢样本统计: 共 {lost_events} 次 LOST SAMPLE 事件，最差丢样本率 {lost_worst_s}", flush=True)
        for t, s in sorted(lost_by_type.items()):
            pct = s.get("percent")
            pct_s = f"{pct:.4f}%" if isinstance(pct, (int, float)) else "?"
            print(f"    - {lost_tracker.type_name(t)}: 丢样本率 {pct_s}，累计丢 {s.get('total')} 样本", flush=True)
    else:
        print(f"  丢样本统计: 0 次 LOST SAMPLE 事件（无丢样本）", flush=True)
    if have_bin:
        print(f"  bin 有效性: {'有效' if bin_valid else '无效'}", flush=True)
        if bin_complete is None:
            print("  bin 完整性: 无法判定（无 replay_duration 或数据不足）", flush=True)
        else:
            print(f"  bin 完整性: {'完整' if bin_complete else '不完整'}", flush=True)
    if spo2_supported:
        print(f"  SpO2/心率: 共 {spo2_status['samples']} 个样本（1Hz），有效心率 {spo2_status['hr_valid']} 个", flush=True)
        print(f"    SpO2 越界({SPO2_MIN:.0f}~{SPO2_MAX:.0f}%): {spo2_status['spo2_bad']} 次；"
              f"心率越界({HR_MIN:.0f}~{HR_MAX:.0f}bpm): {spo2_status['hr_bad']} 次；"
              f"跳变(>{HR_MAX_STEP:.0f}bpm): {spo2_status['hr_step_bad']} 次；"
              f"缺失(0/255): {spo2_status['hr_missing']} 次", flush=True)
        if hourly_hr:
            print("    每小时心率均值: " + ", ".join(
                f"第{i + 1}小时={m:.1f}bpm" for i, m in sorted(hourly_hr.items())), flush=True)
        if drift_bad_hours:
            print("    漂移超限: " + ", ".join(
                f"第{i + 1}小时={m:.1f}bpm(偏移>{HR_DRIFT_TOLERANCE:.0%})" for i, m in drift_bad_hours), flush=True)
        elif hourly_hr:
            print(f"    漂移: 各小时均值相对首小时偏移均 ≤{HR_DRIFT_TOLERANCE:.0%}", flush=True)
        print(f"    心率长时间不更新(>{HR_STALE_SECONDS}s): {hr_stale_count} 次", flush=True)

    fail_reasons = []
    if not have_bin:
        fail_reasons.append("未生成 bin")
    if not log_opened:
        fail_reasons.append("debug 日志未打开")
    if have_bin and not bin_valid:
        fail_reasons.append("bin 无效，无法回放/解析")
    if have_bin and bin_complete is False:
        fail_reasons.append("bin 录制不完整")
    if spo2_supported:
        if spo2_status["samples"] == 0:
            fail_reasons.append("未收到 SPO2 数据，无法校验心率")
        elif spo2_status["hr_valid"] == 0:
            fail_reasons.append("预热后无有效心率")
        if spo2_status["spo2_bad"]:
            fail_reasons.append(f"SpO2 越界 {spo2_status['spo2_bad']} 次")
        if spo2_status["hr_bad"]:
            fail_reasons.append(f"心率越界 {spo2_status['hr_bad']} 次")
        if spo2_status["hr_step_bad"]:
            fail_reasons.append(f"心率跳变 {spo2_status['hr_step_bad']} 次")
        if spo2_status["hr_missing"]:
            fail_reasons.append(f"心率缺失 {spo2_status['hr_missing']} 次")
        if hr_stale_count:
            fail_reasons.append(f"心率 {HR_STALE_SECONDS}s 未更新 {hr_stale_count} 次")
        if drift_bad_hours:
            fail_reasons.append(f"心率漂移超限 {len(drift_bad_hours)} 个小时")
    verdict = "PASS" if not fail_reasons else "FAIL（" + "；".join(fail_reasons) + "）"
    print("\n结论: " + verdict, flush=True)
    if have_bin:
        print(f"[复核] 丢样本可再用 bin 的 package index gap 独立复核: {bin_path}", flush=True)


if __name__ == "__main__":
    main()
