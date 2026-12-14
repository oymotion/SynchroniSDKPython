# -*- coding: utf-8 -*-
"""数据流 + 电量检查通用场景脚本（按测试点运行，设备由 config / 命令行指定，可复用）。

脚本流程：
  1) 打开 SDK 日志与 bin 录制
  2) 按 BLE_BACKEND 选择 BLE 后端（系统蓝牙 / USB 发射器 / SDK 自动）
  3) 扫描并连接目标设备 -> init -> 按测试点配置数据流
  4) startDataNotification 后按固定周期查询电量，同时统计各数据流的批次/样本数
  5) 到点 / 连续失败 / Ctrl+C 收尾：校验 bin 存在、有效与完整性，打印汇总

测试点（对应 CASES 的键）：
  1  真实场景：不改动任何数据流配置，startDataNotification，每 10 秒查一次电量
  3  关闭所有数据流：所有 supported 流全部 OFF，startDataNotification，电量周期 0.5s，
     断连自动重连关闭，运行 30 分钟（1800s）到点自动收尾
  4  仅开 PPG：PPG 400Hz、其它流 OFF，startDataNotification，电量周期 0.5s
  5  数据全开：EEG 1000Hz + IMU 200Hz + PPG 400Hz + 其它 supported 流 ON，
     startDataNotification，电量周期 1s，断连自动重连关闭，不限时长（跑到电量耗尽或 Ctrl+C）

BLE 后端怎么选（只改文件顶部「可调参数」里的 BLE_BACKEND 一处）：
  - "dongle"       USB 蓝牙发射器。脚本会自动调用 checkSetupDongle() 检查/安装驱动
                   （Windows 弹 UAC，Linux 需 sudo 密码）；电脑自带蓝牙可以不开。
  - "winrt"        Windows 电脑自带蓝牙（Linux 用 "bluez"，macOS 用 "darwin"），
                   需要先把系统蓝牙打开。
  - "" 或 None     不干预，由 SDK 自动选择（插了可用发射器时优先 dongle）。
  也可在启动前设置环境变量 SENSOR_SDK_BLE_BACKEND（dongle / winrt / bluez / darwin）强制指定。
  切换后端不需要改其它代码：扫描、连接、起流、电量查询流程完全一致，
  唯一差别是 dongle 模式下脚本会额外执行 checkSetupDongle()。

目标设备：
  默认取 config.TARGET_IDENTITY（支持逗号分隔多设备），也可用第二个命令行参数显式指定
  identity（必须已在 config.DEVICES 中定义）。

用法：
  python power_scenario.py <测试点> [identity]
    python power_scenario.py 1            # 测试点 1：真实场景，10s 查一次电量
    python power_scenario.py 3            # 测试点 3：全关流，0.5s 电量，30 分钟后结束
    python power_scenario.py 4            # 测试点 4：仅 PPG 400Hz，0.5s 电量
    python power_scenario.py 5            # 测试点 5：数据全开，1s 电量，跑到没电或 Ctrl+C
    python power_scenario.py 5 8517       # 显式指定目标 identity

退出条件（满足其一）：
  1) 运行时长达到该测试点的 max_duration（0 = 不限时长），到点自动收尾
  2) 连续 FAIL_STOP_COUNT 次拿不到有效电量
  3) Ctrl+C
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

# =========================== 可调参数 ===========================
# BLE 后端（切换后端只改这一行）：
#   "dongle" = USB 蓝牙发射器（脚本会自动 checkSetupDongle 检查/安装驱动；电脑蓝牙可不开）
#   "winrt"  = Windows 电脑自带蓝牙（Linux 用 "bluez"，macOS 用 "darwin"，需先打开系统蓝牙）
#   ""/None  = 不干预，由 SDK 自动选择（插了可用发射器时优先 dongle）
BLE_BACKEND = common.env_str("BLE_BACKEND", "dongle")
FAIL_STOP_COUNT = common.env_int("FAIL_STOP_COUNT", 20)         # 连续拿不到有效电量的次数上限（0.5s 周期约 10s，避免瞬时抖动误判）
FAST_RETURN_MS = 20.0        # 单次查询耗时 < 该值记作「秒回」（原生层直接答复，未走完整 BLE 往返）
MAX_DURATION_SECONDS = common.env_int("MAX_DURATION_SECONDS", 1800)  # 默认运行时长（秒），1800 = 30 分钟；各测试点可单独覆盖
SETTLE_SECONDS = 2.0         # setParam 后静置等待设备异步生效（避免立刻读到旧状态）
BIN_COMPLETENESS_RATIO = 0.99  # bin 完整性阈值：replay_duration / 实际运行时长 需 >= 该值
LOG_DIR = os.path.join(BASE_DIR, "Scenario_logs")  # 本脚本的日志/bin 输出目录

# ---- 底层硬件参数（从 config 读默认值，就地覆盖即可改本脚本行为，不影响其它脚本）----
# 注释里说明"在哪用、两层周期关系"，方便就地修改时理解后果
SCAN_TIMEOUT_MS = config.SCAN_TIMEOUT_MS                    # 扫描时长（毫秒）
PACKAGE_SAMPLE_COUNT = config.PACKAGE_SAMPLE_COUNT          # init(packageSampleCount, ...) — SDK 每包样本数
POWER_REFRESH_INTERVAL_MS = config.POWER_REFRESH_INTERVAL_MS
#   ^^^ 注意：这是 init(..., powerRefreshInterval)，告诉设备"自己多久刷新一次电量寄存器"
#   这是**设备侧底层硬件刷新周期**，跟下面 CASES[*]["batt_interval"]（脚本多久主动读一次）是两层周期
#   必须满足 POWER_REFRESH_INTERVAL_MS <= batt_interval*1000，否则读到的是缓存值
#   改这个只影响本脚本，不碰 config.py

# 测试点配置：key = 命令行第一个参数；mode 决定数据流开关策略
#   mode: default  = 不改数据流
#         all_off  = 全部关闭
#         ppg_only = 只开 NTF_PPG
#         all_on   = 打开 spec 中所有 supported 流
#   batt_interval: 电量查询周期（秒）—— 想改电量查询节奏，就在这里改下面每个 CASES 的数值
#   max_duration:  运行时长上限（秒），0 = 不限
#   rates:         采样率类 setParam（在开关数据流之前下发）
#   auto_reconnect: 断连是否自动重连（缺省 False，断连后不自动重连）
CASES = {
    # 测试点 1：真实场景，不改动任何数据流配置，startDataNotification，每 10 秒查一次电量
    "1": {"desc": "真实场景（不改数据流），电量 10s", "mode": "default", "batt_interval": 10.0,
          "max_duration": MAX_DURATION_SECONDS},

    # 测试点 3：关闭所有数据流 -> startDataNotification -> 0.5s 查电量；
    #           关闭断连自动重连（断连后不自动恢复）；运行 30 分钟到点收尾
    "3": {"desc": "关闭所有数据流，电量 0.5s", "mode": "all_off", "batt_interval": 0.5,
          "max_duration": 1800,
          "auto_reconnect": False},

    # 测试点 4：仅开 PPG 400Hz，其它流 OFF -> startDataNotification -> 0.5s 查电量
    "4": {"desc": "仅 PPG 400Hz，电量 0.5s", "mode": "ppg_only", "batt_interval": 0.5,
          "max_duration": MAX_DURATION_SECONDS,
          "rates": {"PPG_SAMPLE_RATE": "400"}},

    # 测试点 5：数据全开（EEG 1000Hz / IMU 200Hz / PPG 400Hz + 其它 supported 流）
    #           -> startDataNotification -> 1s 查电量；关闭断连自动重连；
    #           max_duration=0 表示不限时长，一直跑到电量耗尽或 Ctrl+C
    "5": {"desc": "数据全开 EEG1000/IMU200/PPG400，电量 1s", "mode": "all_on", "batt_interval": 1.0,
          "max_duration": 0,
          "auto_reconnect": False,
          "rates": {"EEG_SAMPLE_RATE": "1000", "IMU_SAMPLE_RATE": "200", "PPG_SAMPLE_RATE": "400"}},
}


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
    """同时输出到终端与文件。"""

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


class DataStats:
    """按 DataType 统计批次/样本数，支持按窗口取走。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.win = {}       # type_name -> [批次数, 采样点数]
        self.total = {}     # type_name -> [批次数, 采样点数]

    def __call__(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        with self.lock:
            for it in items:
                try:
                    name = getattr(it.getDataType(), "name", str(it.getDataType()))
                except Exception:
                    continue
                try:
                    n = it.getChannelCount() * it.getSampleCount()
                except Exception:
                    n = 0
                for bucket in (self.win, self.total):
                    cur = bucket.setdefault(name, [0, 0])
                    cur[0] += 1
                    cur[1] += n

    def take_window(self):
        with self.lock:
            snap = {k: list(v) for k, v in self.win.items()}
            self.win.clear()
        return snap

    def total_snapshot(self):
        with self.lock:
            return dict(self.total)


def _resolve_case_and_identity(log):
    """解析命令行：python power_scenario.py <case> [identity]。

    case 必须是 CASES 中的键；identity 必须在 config.DEVICES 中已定义。
    任一项非法都直接报错退出，避免连错设备。
    """
    # 测试点：Dashboard 通过 SYNC_CASE 注入；命令行仍用第一个参数。
    raw_case = common.env_str("CASE", "") or (sys.argv[1].strip() if len(sys.argv) > 1 else "")
    if not raw_case:
        log(f"[错误] 缺少测试点参数，可选: {sorted(CASES)}")
        raise SystemExit(1)
    case = raw_case
    if case not in CASES:
        log(f"[错误] 未知测试点 {case!r}，可选: {sorted(CASES)}")
        raise SystemExit(1)
    tid = None
    # 第二个参数可选：显式指定目标设备 identity，覆盖 config 默认值
    if len(sys.argv) >= 3:
        tid = sys.argv[2].strip().upper()
        defined = {(c.get("identity") or "").strip().upper() for c in config.DEVICES}
        if tid not in defined:
            log(f"[错误] identity {tid} 未在 config.DEVICES 中定义，已定义: {sorted(defined)}")
            raise SystemExit(1)
    return case, tid


def _try_load_spec(target, log):
    """尽力加载 spec；未注册型号返回 None。"""
    identity = common.identity_of_device(target)
    if identity:
        try:
            return common.spec_for_identity(identity)
        except Exception as e:
            log(f"[spec] spec_for_identity({identity!r}) 不可用: {type(e).__name__}: {e}")
    return None


def _apply_case(sensor, spec, case_cfg, log):
    """按测试点配置数据流与采样率。

    顺序：先下发采样率（rates），再按 mode 开关数据流。
    spec 来自 device_specs，streams 中标 supported=True 的流才是设备真正支持的。
    """
    streams = (spec or {}).get("streams") or {}
    supported = [k for k, v in streams.items() if v.get("supported")]
    mode = case_cfg["mode"]

    # 1) 先设采样率（EEG/IMU/PPG 等），设备可能在设完采样率后重建流
    for key, val in (case_cfg.get("rates") or {}).items():
        try:
            log(f"[参数] setParam('{key}', '{val}') -> {sensor.setParam(key, val)!r}")
        except Exception as e:
            log(f"[参数] setParam('{key}', '{val}') 抛异常 {type(e).__name__}: {e}")

    # 2) 测试点 1：真实场景，保持设备当前数据流配置不动
    if mode == "default":
        log("[数据流] 测试点 1：不改动任何数据流配置")
        return

    if not supported:
        log("[数据流] 警告：spec 缺失或没有 supported 流，跳过开关配置")
        return

    # 3) 先全部关闭（含 spec 中标记不支持的流，确保「关闭所有数据流」无遗漏）
    all_keys = sorted(streams.keys())
    n_ok = 0
    for key in all_keys:
        try:
            r = sensor.setParam(key, "OFF")
            log(f"[数据流] setParam('{key}', 'OFF') -> {r!r}")
            if r is True or str(r).upper().startswith("OK"):
                n_ok += 1
        except Exception as e:
            log(f"[数据流] setParam('{key}', 'OFF') 抛异常 {type(e).__name__}: {e}")
    log(f"[数据流] 关闭完成：共 {len(all_keys)} 条流，成功 {n_ok} 条"
        f"（其中 supported {len(supported)} 条）")

    # 测试点 3：全关到此结束
    if mode == "all_off":
        return

    # 测试点 4：只打开 PPG（采样率已在上方 rates 中设为 400Hz）
    if mode == "ppg_only":
        try:
            log(f"[数据流] setParam('NTF_PPG', 'ON') -> {sensor.setParam('NTF_PPG', 'ON')!r}")
        except Exception as e:
            log(f"[数据流] setParam('NTF_PPG', 'ON') 抛异常 {type(e).__name__}: {e}")
        return

    # 测试点 5：打开 spec 中所有 supported 流
    if mode == "all_on":
        for key in supported:
            try:
                log(f"[数据流] setParam('{key}', 'ON') -> {sensor.setParam(key, 'ON')!r}")
            except Exception as e:
                log(f"[数据流] setParam('{key}', 'ON') 抛异常 {type(e).__name__}: {e}")


def _fmt_hms(sec):
    """秒 -> HH:MM:SS，用于日志里的运行时长。"""
    return f"{int(sec // 3600):02d}:{int((sec % 3600) // 60):02d}:{int(sec % 60):02d}"


def _fmt_win(win):
    """把 {流名: [批次数, 样本数]} 格式化成一行可读文本。"""
    if not win:
        return "无数据"
    parts = []
    for name, v in sorted(win.items()):
        parts.append(f"{name}={v[0]}批/{v[1]}点")
    return "  ".join(parts)


def main():
    # ---------------- 0. 解析参数、准备日志 ----------------
    os.makedirs(LOG_DIR, exist_ok=True)
    case, target_identity = _resolve_case_and_identity(lambda m: print(m, flush=True))
    case_cfg = CASES[case]

    # 本脚本自己的场景日志（终端输出同时落盘到 Scenario_logs/）
    log = _Tee(os.path.join(LOG_DIR, time.strftime(f"scenario{case}_%Y%m%d_%H%M%S.log")))

    ctrl = SensorController()
    log("=" * 72)
    log(f"测试点 {case}：{case_cfg['desc']}")
    log("=" * 72)
    log(f"sdk version = {ctrl.getVersion()}")

    # ---------------- 打开 SDK 日志与 bin 录制 ----------------
    sdk_log_dir = os.path.join(LOG_DIR, time.strftime(f"sdklog_case{case}_%Y%m%d_%H%M%S"))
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

    # ---------------- 选择 BLE 后端 ----------------
    # 切换后端只改文件顶部「可调参数」里的 BLE_BACKEND：
    #   "dongle" -> USB 发射器；"winrt"/"bluez"/"darwin" -> 系统自带蓝牙；"" -> SDK 自动
    # 也可在启动前用环境变量 SENSOR_SDK_BLE_BACKEND 强制指定。
    try:
        backend_before = ctrl.getParam("BACK_END")
    except Exception as e:
        backend_before = f"查询失败 {type(e).__name__}: {e}"
    if BLE_BACKEND:
        # 只能在 BLE 空闲时（未扫描、无已注册设备）切换后端，本处正处于该时机
        try:
            r = ctrl.setParam("BACK_END", BLE_BACKEND)
            log(f"[BLE] setParam('BACK_END', {BLE_BACKEND!r}) -> {r!r}")
        except Exception as e:
            log(f"[BLE] setParam('BACK_END', {BLE_BACKEND!r}) 抛异常 {type(e).__name__}: {e}")
    try:
        backend_now = ctrl.getBLEBackendName()
    except Exception as e:
        backend_now = f"查询失败 {type(e).__name__}: {e}"
    log(f"[BLE] 后端: {backend_before!r} -> {backend_now!r}")

    # 只有真正走 dongle 才需要检查/安装驱动；系统蓝牙分支要求电脑蓝牙已打开
    if backend_now == "dongle":
        try:
            dongle = ctrl.checkSetupDongle()
        except Exception as e:
            dongle = f"抛异常 {type(e).__name__}: {e}"
        log(f"[dongle] checkSetupDongle() -> {dongle!r}")
    else:
        log("[BLE] 使用系统蓝牙（非 dongle），跳过 checkSetupDongle；请确认电脑蓝牙已打开")

    # ---------------- 扫描 / 匹配目标设备 ----------------
    # scan_and_match 按 identity（MAC 后 4 位）匹配，未指定则用 config.TARGET_IDENTITY
    log(f"[扫描] 目标 identity: {target_identity or common.TARGET_IDENTITIES}")
    target, _ = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS, target_identity=target_identity)
    if target is None:
        log("[FAIL] 未匹配到目标设备，退出")
        ctrl.terminate()
        return
    log(f"[扫描] 目标设备: {getattr(target, 'Name', '?')} {getattr(target, 'Address', '?')}")

    spec = _try_load_spec(target, log)
    log(f"[spec] {'已加载: ' + str(spec.get('model')) if spec else '未注册，按无 spec 处理'}")

    sensor = ctrl.requireSensor(target)
    if sensor is None:
        log("[FAIL] requireSensor 返回 None，退出")
        ctrl.terminate()
        return

    # 断连自动重连开关（SDK 默认 True，测试点 5 / 3 要求关闭）。
    # 注意：autoReconnect 读到的本地缓存初值是 False，不代表 SDK 实际状态，必须显式赋值。
    auto_reconnect = bool(case_cfg.get("auto_reconnect", False))
    try:
        sensor.autoReconnect = auto_reconnect
        log(f"[重连] autoReconnect 已显式设为 {auto_reconnect}"
            f"（{'断连后自动重连并恢复数据流' if auto_reconnect else '断连后不自动重连'}）")
    except Exception as e:
        log(f"[重连] 设置 autoReconnect 抛异常 {type(e).__name__}: {e}")

    err_events = [0]

    def on_error(sensor, reason):
        err_events[0] += 1
        log(f"[ERROR] 设备异常/断连 reason={reason}")

    sensor.onErrorCallback = on_error

    # SDK 主动刷新电量的回调（周期由 init 的 powerRefreshInterval 决定）
    power_events = [0]
    power_lock = threading.Lock()

    def on_power_changed(sensor, level):
        with power_lock:
            power_events[0] += 1

    sensor.onPowerChanged = on_power_changed

    # ---------------- 连接设备 ----------------
    # connect() 阻塞到设备进入 Ready（Connected -> Ready）后返回 True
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

    # ---------------- init ----------------
    # PACKAGE_SAMPLE_COUNT：每批每通道样本数；POWER_REFRESH_INTERVAL_MS：onPowerChanged 刷新周期
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
    except Exception as e:
        iret = None
        log(f"[init] init 抛异常 {type(e).__name__}: {e}")
    log(f"[init] init() -> {iret}  hasInited={sensor.hasInited}")
    log(f"[init] powerRefreshInterval={config.POWER_REFRESH_INTERVAL_MS}ms"
        f"（文档语义：onPowerChanged 回调周期，即 SDK 侧主动刷新电量的节奏）")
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
    log(f"[日志] 校验: 新增日志文件 {new_logs if new_logs else '无'}（目录内共 {len(log_files_after)} 个）")

    # ---------------- 按测试点配置数据流 ----------------
    _apply_case(sensor, spec, case_cfg, log)
    time.sleep(SETTLE_SECONDS)

    # ---------------- 起流 ----------------
    # 测试点 3 已关闭全部数据流，起流可能返回 False，属预期结果，不算失败
    stats = DataStats()
    sensor.onDataCallback = stats

    try:
        sret = sensor.startDataNotification()
    except Exception as e:
        sret = None
        log(f"[起流] startDataNotification 抛异常 {type(e).__name__}: {e}")
    log(f"[起流] startDataNotification() -> {sret}  isDataTransfering={sensor.isDataTransfering}")
    if sret is not True and case_cfg["mode"] != "all_off":
        log("[FAIL] 起流失败，退出")
        try:
            sensor.disconnect()
        except Exception:
            pass
        ctrl.terminate()
        return
    if sret is not True:
        # 测试点 3 已关闭全部数据流，起流返回失败属预期可能结果，
        # 记录下来（作为测试结论的一部分），继续跑电量观测不受影响
        log("[起流] 注意：所有流已关闭，startDataNotification 未返回成功，"
            "按测试点 3 要求继续观测电量")

    # ---------------- 主循环：按周期查电量 ----------------
    start_time = time.time()
    exit_reason = ""
    interval = float(case_cfg["batt_interval"])
    max_duration = int(case_cfg.get("max_duration", 0) or 0)
    dur_s = (f"{max_duration}s（{max_duration / 60:.0f} 分钟）" if max_duration else "不限（跑到耗尽或 Ctrl+C）")
    log(f"\n[参数] 电量检查周期={interval}s 连续失败上限={FAIL_STOP_COUNT} 次  固定运行时长={dur_s}")
    log("列: time=时间  batt=电量  elapsed=运行  queries=累计查询  fail=连续失败  [窗口内数据流统计]")
    log(f"    每次电量检查后打印一条窗口统计（各流 批/点），结束打印全程累计")

    # 统计计数：查询总数 / 成功数 / 真实往返 / 秒回 / 电量取值分布 / 末次电量
    loop = asyncio.new_event_loop()
    n_total = 0
    n_ok = 0
    n_real = 0
    n_fast = 0
    fail_streak = 0
    level_counts = {}
    level_changes = 0
    last_level = None
    next_tick = time.time()

    try:
        while True:
            # 退出条件：达到固定运行时长（max_duration=0 表示不限）
            if max_duration and time.time() - start_time >= max_duration:
                exit_reason = f"达到固定运行时长 {max_duration}s（{max_duration / 60:.0f} 分钟）"
                log(f"\n[时长] 已运行 {_fmt_hms(time.time() - start_time)}，达到设定时长，开始收尾 ...")
                break

            now = time.time()
            if now >= next_tick:
                # 每次查询都下发命令走真实 BLE 往返；耗时很短则说明走了原生缓存（秒回）
                tq = time.perf_counter()
                try:
                    level = loop.run_until_complete(sensor.asyncGetBatteryLevel())
                except Exception as e:
                    level = None
                    log(f"[失联] asyncGetBatteryLevel 抛异常 {type(e).__name__}: {e}")
                dt_ms = (time.perf_counter() - tq) * 1000
                n_total += 1
                ok = isinstance(level, int) and 0 <= level <= 100
                if ok:
                    n_ok += 1
                    fail_streak = 0
                    if dt_ms >= FAST_RETURN_MS:
                        n_real += 1
                    else:
                        n_fast += 1
                    level_counts[level] = level_counts.get(level, 0) + 1
                    if last_level is None:
                        last_level = level
                    elif level != last_level:
                        level_changes += 1
                        last_level = level
                        log(f"    电量变化 -> {level}%（第 {n_total} 次查询，{time.strftime('%H:%M:%S')}）")
                    batt_s = f"{level}%"
                else:
                    fail_streak += 1
                    batt_s = "N/A"
                    log(f"[失联] 第 {n_total} 次查询拿不到电量（连续 {fail_streak}/{FAIL_STOP_COUNT}）："
                        f"{level!r}  deviceState={sensor.deviceState}")

                # 取走本窗口内各数据流的批次/样本统计，与电量一起打印成一行
                win = stats.take_window()
                src = "缓存" if dt_ms < FAST_RETURN_MS else "往返"
                log(f"[{time.strftime('%H:%M:%S')}] batt={batt_s:>4s} "
                    f"elapsed={_fmt_hms(now - start_time)} dt={dt_ms:6.2f}ms({src}) "
                    f"queries={n_total} fail={fail_streak} "
                    f"powerEvt={power_events[0]} | {_fmt_win(win)}")

                if fail_streak >= FAIL_STOP_COUNT:
                    exit_reason = f"连续 {FAIL_STOP_COUNT} 次拿不到电量（deviceState={sensor.deviceState}）"
                    break

                next_tick += interval
                if next_tick < time.time():
                    next_tick = time.time() + interval

            time.sleep(0.02)

    except KeyboardInterrupt:
        exit_reason = "Ctrl+C 人工中断"
        log("\n[中断] 收到 Ctrl+C，开始收尾 ...")

    dur = time.time() - start_time

    # ---------------- 收尾 ----------------
    try:
        loop.close()
    except Exception:
        pass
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
    bin_comp_note = ""
    bin_size = 0
    if have_bin:
        try:
            bin_size = os.path.getsize(bin_path)
        except OSError:
            pass
        try:
            bin_info = ctrl.getBinFileInfo(bin_path)
        except Exception as e:
            bin_info = None
            log(f"[收尾] getBinFileInfo 抛异常 {type(e).__name__}: {e}")
        bin_valid = bin_info is not None
        if case_cfg["mode"] == "all_off":
            bin_comp_note = "不适用"
            log("[收尾] bin 完整性 = 不适用（测试点 3 已关闭全部数据流）")
        elif bin_valid and dur > 0:
            try:
                replay_duration = float(bin_info.get("replay_duration"))
                ratio = replay_duration / dur
                bin_complete = ratio >= BIN_COMPLETENESS_RATIO
                log(f"[收尾] bin 完整性 = {'完整' if bin_complete else '不完整'}"
                    f"（replay_duration={replay_duration}s / 运行 {dur:.1f}s = {ratio:.1%}）")
            except (TypeError, ValueError, AttributeError):
                log("[收尾] bin 完整性 = 无法判定（无 replay_duration）")

    log(f"[收尾] SDK 日志目录: {sdk_log_dir}")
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
    log("\n" + "=" * 72)
    log(f"[结束] 测试点 {case}，原因: {exit_reason}")
    log(f"[汇总] 运行 {_fmt_hms(dur)}，电量查询 {n_total} 次（成功 {n_ok} / 失败 {n_total - n_ok}，"
        f"真实往返 {n_real} / 秒回 {n_fast}），电量变化 {level_changes} 次，"
        f"末次电量 {last_level if last_level is not None else '无'}")
    log(f"[汇总] onPowerChanged 回调 {power_events[0]} 次"
        f"（init 的 powerRefreshInterval={config.POWER_REFRESH_INTERVAL_MS}ms）")
    if level_counts:
        log("[汇总] 电量取值分布: " + ", ".join(f"{k}%×{v}" for k, v in sorted(level_counts.items())))
    totals = stats.total_snapshot()
    if totals:
        log("[汇总] 各数据流累计: " + _fmt_win(totals))
    else:
        log("[汇总] 各数据流累计: 无数据")
    log(f"[汇总] 异常/断连回调 {err_events[0]} 次（autoReconnect={auto_reconnect}）")
    bin_comp_s = bin_comp_note or ("完整" if bin_complete else ("不完整" if bin_complete is False else "无法判定"))
    log(f"[汇总] bin {'存在' if have_bin else '缺失'}（有效性 {'有效' if bin_valid else '无效'}，"
        f"完整性 {bin_comp_s}）")
    log(f"[汇总] SDK 日志目录: {sdk_log_dir}")
    log("=" * 72)
    log.close()


if __name__ == "__main__":
    main()
