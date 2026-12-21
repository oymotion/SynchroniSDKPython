
# -*- coding: utf-8 -*-
"""E2E 冒烟：一次走通「连接 → 起流 → 查看 bin」主链路，尽量非交互。

覆盖的主要接口（均为 auto，无需人工动作，前提是设备已上电且在范围内）：
  1) 环境：SensorController.isEnable / getVersion / getBLEBackendName
  2) 扫描：scan_and_match（带重试）
  3) 连接：requireSensor / connect → Ready / init / hasInited
  4) 设备信息：getDeviceInfo（型号、固件、通道数等）
  5) 参数：setParam / getParam（FILTER 聚合查询）
  6) 数据流：startDataNotification / onDataCallback 计数 / isDataTransfering / stopDataNotification
  7) 电量：getBatteryLevel
  8) bin：DEBUG_BLE_DATA_PATH=True 导出 → getParam 取路径 → 文件存在
  9) bin 解析：getBinFileInfo（元数据）→ parseBinToCsv（转 CSV）
 10) bin 回放：replayBinFile(realtime=False) 快速回放并确认有数据回调

说明：
  不设 input() 人工暂停；若设备未上电/未匹配到，直接判 FAIL 并给出原因。
"""

import os
import re
import subprocess
import sys
import time
import threading

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, _identity_of, scan_and_match, resolve_target_identity

COLLECT_SECONDS = 60  # 起流采集时长（秒），录制足够长便于后续 debug bin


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

def _get_ble_path(sensor):
    try:
        return sensor.getParam("DEBUG_BLE_DATA_PATH")
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"

def _safe(fn, default=None):
    """安全调用无参函数，异常时返回 default（读 SensorData 字段不崩）。"""
    try:
        return fn()
    except Exception:
        return default

class DataCounter:
    def __init__(self, primary_stream):
        self.primary_stream = primary_stream
        self.batches = 0
        self.samples = 0
        self.dt_samples = {}      # DataType 名字 -> 累计样本数（n_ch * n_smp）
        self.first_primary_ts = None  # 首次收到主数据流数据的时刻（time.monotonic 秒）
        self.meta = None          # 首个有效样本的元数据（sample_rate/start_ts/delay/... 一次记录）
        self.lock = threading.Lock()

    def __call__(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        with self.lock:
            self.batches += len(items)
            for it in items:
                # SDK 1.3.0 移除了 channelSamples，改用 getSampleCount/getChannelCount
                try:
                    n_ch = it.getChannelCount()
                    n_smp = it.getSampleCount()
                    if n_ch > 0 and n_smp > 0:
                        n = n_ch * n_smp
                        self.samples += n
                        dt = it.getDataType()
                        name = dt.name if isinstance(dt, DataType) else "?"
                        self.dt_samples[name] = self.dt_samples.get(name, 0) + n
                        if name == self.primary_stream and self.first_primary_ts is None:
                            self.first_primary_ts = time.monotonic()
                        # 首个有效样本记录元数据（覆盖采样率/时序锚点/丢包等 API 可调用性）
                        if self.meta is None:
                            self.meta = {
                                'sample_rate': _safe(it.getSampleRate),
                                'start_ts': _safe(it.getStartTimeStamp),
                                'delay': _safe(it.getDelay),
                                'start_sec': _safe(it.getStartTimeSec),
                                'device_mac': _safe(it.getDeviceMac),
                                'channel_mask': _safe(it.getChannelMask),
                                'is_valid': _safe(it.isDataValid),
                                'raw0': _safe(lambda: it.getRawData(0, 0)),
                                'data0': _safe(lambda: it.getData(0, 0)),
                                'lost': _safe(it.getLostPackageCount),
                            }
                except Exception:
                    continue

    def snapshot(self):
        with self.lock:
            return self.batches, self.samples

    def primary_samples(self):
        with self.lock:
            return self.dt_samples.get(self.primary_stream, 0)

    def primary_first_ts(self):
        with self.lock:
            return self.first_primary_ts

    def stats(self):
        with self.lock:
            return dict(self.dt_samples)

def main():
    ctrl = SensorControllerInstance
    target_identity = resolve_target_identity()

    print("=" * 60, flush=True)
    print("E2E 冒烟：连接 → 起流 → 查看 bin", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测目标设备：上电、在范围内", flush=True)

    results = []

    # 受控日志目录（固定路径，便于事后定位 bin/log）
    log_dir = os.path.join(BASE_DIR, "e2e_logs")
    os.makedirs(log_dir, exist_ok=True)
    print(f"\n[日志目录] 使用固定目录 {log_dir}", flush=True)
    try:
        ctrl.setLogPath(True, log_dir)
        log_ok = True
        log_txt = f"setLogPath(True, {log_dir}) 无异常"
    except Exception as e:
        log_ok = False
        log_txt = f"setLogPath 抛异常 {type(e).__name__}: {e}"
    print(f"[日志目录] {log_txt}", flush=True)
    record(results, "SensorController.setLogPath 设置日志目录", log_ok,
           "setLogPath(True, dir) 无异常", log_txt)

    try:
        ctrl.setDebugEnabled(True)
        debug_ok = True
    except Exception as e:
        debug_ok = False
        print(f"[日志] SensorController.setDebugEnabled(True) 抛异常 {type(e).__name__}: {e}", flush=True)
    record(results, "SensorController.setDebugEnabled(True) 开启 debug 日志", debug_ok,
           "setDebugEnabled(True) 无异常", "无异常" if debug_ok else "抛异常")

    bins_before = _list_bins(log_dir)

    # 环境检查
    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        record(results, "SensorController.isEnable 为 True", False, "isEnable == True", f"isEnable == {is_enable}")
        ctrl.terminate()
        return
    record(results, "SensorController.isEnable 为 True", True, "isEnable == True", f"isEnable == {is_enable}")

    # controller 级日志（写应用日志，验证 log 接口不抛异常）
    try:
        ctrl.log("e2e smoke: controller log", "I")
        ctrl_log_ok = True
    except Exception as e:
        ctrl_log_ok = False
        print(f"[log] SensorController.log 抛异常 {type(e).__name__}: {e}", flush=True)
    record(results, "SensorController.log 写日志", ctrl_log_ok,
           "ctrl.log(msg, 'I') 无异常", "无异常" if ctrl_log_ok else "抛异常")

    # 扫描回调链路：startScan + onDeviceFoundCallback + hasDeviceFoundCallback + stopScan
    found_names = []
    def _on_found(device_list):
        found_names.append([getattr(d, 'Name', '?') for d in (device_list or [])])
    ctrl.onDeviceFoundCallback = _on_found
    has_cb = ctrl.hasDeviceFoundCallback
    print(f"\n[扫描回调] 注册后 hasDeviceFoundCallback = {has_cb}", flush=True)
    record(results, "注册后 hasDeviceFoundCallback==True", has_cb is True,
           "hasDeviceFoundCallback == True", f"hasDeviceFoundCallback == {has_cb}")
    try:
        sscan_ret = ctrl.startScan(3000)
    except Exception as e:
        sscan_ret = f"抛异常 {type(e).__name__}: {e}"
    print(f"[扫描回调] startScan(3000) -> {sscan_ret!r}", flush=True)
    record(results, "SensorController.startScan 返回 True", sscan_ret is True,
           "startScan 返回 True", f"startScan -> {sscan_ret!r}")
    time.sleep(3.5)  # 等至少一个扫描周期触发回调
    try:
        ctrl.stopScan()
        sscan_stop_ok = True
    except Exception as e:
        sscan_stop_ok = False
        print(f"[扫描回调] stopScan 抛异常 {type(e).__name__}: {e}", flush=True)
    record(results, "SensorController.stopScan 不抛异常", sscan_stop_ok,
           "stopScan 不抛异常", "无异常" if sscan_stop_ok else "抛异常")
    record(results, "onDeviceFoundCallback 触发（informational）", None,
           "扫描周期内回调可选触发（已连接设备可能不重复推送）",
           f"触发 {len(found_names)} 次 names={found_names}")

    # 扫描匹配
    if target_identity:
        print(f"\n[扫描] 目标 identity: {', '.join(target_identity)}（命令行指定）", flush=True)
    else:
        print(f"\n[扫描] 目标 identity: {', '.join(common.TARGET_IDENTITIES)}（config 默认）", flush=True)
    target, devices = scan_and_match(ctrl, scan_ms=config.SCAN_TIMEOUT_MS, target_identity=target_identity)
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

    # 加载 spec，确定主数据流（sample_rates 中第一个 settable=True 的条目）
    spec = _load_spec(target)
    sample_rates = spec.get("sample_rates") or {}
    primary_key = None
    primary_stream = None
    for key, entry in sample_rates.items():
        if entry.get("settable", True):
            primary_key = key
            primary_stream = entry.get("stream")
            break
    if not primary_key or not primary_stream:
        print("[FAIL] spec 的 sample_rates 中无 settable 主数据流，无法确定主数据流", flush=True)
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    print(f"[spec] 模型={spec.get('model')} 主数据流={primary_stream}（采样率参数={primary_key}）", flush=True)

    # requireSensor
    sensor = ctrl.requireSensor(target)
    if sensor is None:
        print("[FAIL] SensorController.requireSensor 返回 None", flush=True)
        record(results, "requireSensor 返回 SensorProfile", False, "返回 SensorProfile", "返回 None")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "SensorController.requireSensor 返回 SensorProfile", isinstance(sensor, SensorProfile),
           "返回 SensorProfile", f"返回 {type(sensor).__name__}")

    # getSensor(mac) 按 MAC 取 profile（与 requireSensor 交叉验证）
    try:
        sensor_by_mac = ctrl.getSensor(addr)
    except Exception as e:
        sensor_by_mac = None
        print(f"[getSensor] SensorController.getSensor({addr}) 抛异常 {type(e).__name__}: {e}", flush=True)
    record(results, "SensorController.getSensor(mac) 返回 SensorProfile", sensor_by_mac is not None,
           "getSensor(mac) 返回非 None",
           f"getSensor({addr}) -> {type(sensor_by_mac).__name__ if sensor_by_mac else 'None'}")

    # profile 级日志
    try:
        sensor.log("e2e smoke: profile log", "W")
        prof_log_ok = True
    except Exception as e:
        prof_log_ok = False
        print(f"[log] SensorProfile.log 抛异常 {type(e).__name__}: {e}", flush=True)
    record(results, "SensorProfile.log 写日志", prof_log_ok,
           "sensor.log(msg, 'W') 无异常", "无异常" if prof_log_ok else "抛异常")

    # autoReconnect 属性读写（不触发断链，仅验证读写一致）
    try:
        sensor.autoReconnect = True
        ar_read = sensor.autoReconnect
        ar_ok = (ar_read is True)
    except Exception as e:
        ar_read = f"抛异常 {type(e).__name__}: {e}"
        ar_ok = False
    print(f"[autoReconnect] 赋值 True 后读回 = {ar_read!r}", flush=True)
    record(results, "autoReconnect 设为 True 后读回 True", ar_ok,
           "autoReconnect == True", f"autoReconnect == {ar_read!r}")

    # 注册回调：状态机 / 电量 / 设备信息更新（均 auto 触发，无需人工动作）
    states = []
    powers = []
    info_updates = []

    def _on_state(s, st):
        states.append(str(st))

    def _on_power(s, pct):
        powers.append(pct)

    def _on_info_update(s, info):
        info_updates.append(getattr(info, 'ModelName', '?'))

    sensor.onStateChanged = _on_state
    sensor.onPowerChanged = _on_power
    sensor.onDeviceInfoUpdate = _on_info_update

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
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, {config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}  hasInited={sensor.hasInited}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")
    record(results, "SensorProfile.hasInited 为 True", sensor.hasInited is True,
           "hasInited == True", f"hasInited == {sensor.hasInited}")

    # 设备信息
    try:
        info = sensor.getDeviceInfo()
    except Exception as e:
        info = None
        print(f"[设备信息] getDeviceInfo 抛异常 {type(e).__name__}: {e}", flush=True)
    info_ok = info is not None
    if info_ok:
        # 基础字段 + 各 modality 的 ChannelCount/SampleRate（getattr 安全读，不存在的为 None）
        info_fields = {}
        for f in ("DeviceName", "ModelName", "HardwareVersion", "FirmwareVersion", "MTUSize",
                  "EegChannelCount", "EegSampleRate", "EmgChannelCount", "EmgSampleRate",
                  "AccChannelCount", "AccSampleRate", "GyroChannelCount", "GyroSampleRate",
                  "ImuChannelCount", "ImuSampleRate", "PpgChannelCount", "PpgSampleRate",
                  "EcgChannelCount", "EcgSampleRate", "ImpedanceChannelCount", "ImpedanceSampleRate",
                  "MagChannelCount", "MagSampleRate", "EmgMaxSampleRate", "EegMaxSampleRate", "EcgMaxSampleRate"):
            info_fields[f] = getattr(info, f, None)
        print(f"[设备信息] {info_fields}", flush=True)
    record(results, "SensorProfile.getDeviceInfo 返回 DeviceInfo", info_ok,
           "init 后 getDeviceInfo() 返回非 None", f"返回 {type(info).__name__}" if info_ok else "返回 None")

    # 实际当前采样率以 getParam 为准（DeviceInfo 采样率字段是设备信息里的声明值，可能≠实际起流采样率）
    try:
        primary_rate_actual = sensor.getParam(primary_key)
    except Exception as e:
        primary_rate_actual = f"抛异常 {type(e).__name__}: {e}"
    print(f"[采样率] getParam('{primary_key}') -> {primary_rate_actual!r}", flush=True)

    # 参数（FILTER 聚合查询）
    try:
        flt = sensor.getParam("FILTER")
    except Exception as e:
        flt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[参数] SensorProfile.getParam('FILTER') -> {flt!r}", flush=True)
    flt_ok = isinstance(flt, str) and (not flt.startswith("Error"))
    record(results, "SensorProfile.getParam('FILTER') 返回有效值", flt_ok,
           "getParam('FILTER') 不以 'Error' 开头", f"getParam -> {flt!r}")

    # 开启 bin 导出
    print("\n[bin] SensorProfile.setParam('DEBUG_BLE_DATA_PATH', 'True') ...", flush=True)
    try:
        bret = sensor.setParam("DEBUG_BLE_DATA_PATH", "True")
    except Exception as e:
        bret = f"抛异常 {type(e).__name__}: {e}"
    print(f"[bin] setParam('DEBUG_BLE_DATA_PATH', 'True') -> {bret!r}", flush=True)
    record(results, "setParam('DEBUG_BLE_DATA_PATH', 'True') 返回 OK", bret == "OK",
           "setParam 返回 'OK'", f"setParam -> {bret!r}")

    # 起流
    counter = DataCounter(primary_stream)
    sensor.onDataCallback = counter
    print("\n[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}  isDataTransfering={sensor.isDataTransfering}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")
    record(results, "SensorProfile.isDataTransfering 为 True", sensor.isDataTransfering is True,
           "isDataTransfering == True", f"isDataTransfering == {sensor.isDataTransfering}")

    # 复现「connect 后主数据流无数据」：起流后短窗口内观察主数据流是否已有数据。
    # 现象：pyqt_demo 里 connect 后波形区不立即出数据，需重启设备；其他设备 connect 后立即有数据。
    # 这里用 SDK 起流后 5s 内是否收到主数据流样本来量化判定。
    primary_window = 5
    print(f"\n[主数据流早期检查] 起流后等待 {primary_window}s，观察 {primary_stream} 流是否已有数据 ...", flush=True)
    primary_start_ts = time.monotonic()
    time.sleep(primary_window)
    primary_early = counter.primary_samples()
    primary_first = counter.primary_first_ts()
    primary_latency = (primary_first - primary_start_ts) if primary_first is not None else None
    print(f"[主数据流早期检查] {primary_window}s 内 {primary_stream} 样本数 = {primary_early}"
          + (f"，首包延迟 = {primary_latency:.2f}s" if primary_latency is not None else f"，未收到 {primary_stream}")
          + f"；各族统计 = {counter.stats()}", flush=True)
    record(results, f"startDataNotification 后 {primary_stream} 流立即有数据", primary_early > 0,
           f"起流后 {primary_window}s 内 {primary_stream} 样本数 > 0",
           f"{primary_stream}样本={primary_early}" + (f" 首包延迟={primary_latency:.2f}s" if primary_latency is not None else "") + f" 各族={counter.stats()}")

    remaining = COLLECT_SECONDS - primary_window
    if remaining > 0:
        print(f"\n[采集] 继续等待剩余 {remaining}s ...", flush=True)
        time.sleep(remaining)
    batches, samples = counter.snapshot()
    print(f"[采集] 累计收到 {batches} 批 / {samples} 样本", flush=True)
    record(results, "onDataCallback 收到数据", samples > 0,
           "起流后样本数 > 0", f"批数={batches} 样本数={samples}")

    # 电量
    try:
        battery = sensor.getBatteryLevel()
    except Exception as e:
        battery = None
        print(f"[电量] getBatteryLevel 抛异常 {type(e).__name__}: {e}", flush=True)
    print(f"[电量] SensorProfile.getBatteryLevel() -> {battery}", flush=True)
    record(results, "SensorProfile.getBatteryLevel 返回有效值", isinstance(battery, int) and battery != -1,
           "getBatteryLevel() 返回 0~100 且不为 -1", f"getBatteryLevel -> {battery}")

    # 采样字段（DataCounter 记录的元数据，验证 SensorData 各 API 可调用）
    meta = counter.meta or {}
    print(f"\n[采样字段] {meta}", flush=True)
    record(results, "SensorData.getSampleRate 返回有效值",
           isinstance(meta.get('sample_rate'), (int, float)) and (meta.get('sample_rate') or 0) > 0,
           "getSampleRate() 返回 >0", f"sample_rate={meta.get('sample_rate')}")
    record(results, "SensorData.getStartTimeStamp 返回有效值",
           isinstance(meta.get('start_ts'), int) and (meta.get('start_ts') or 0) != 0,
           "getStartTimeStamp() 返回非 0", f"start_ts={meta.get('start_ts')}")
    record(results, "SensorData.isDataValid 返回 True", meta.get('is_valid') is True,
           "isDataValid() == True", f"is_valid={meta.get('is_valid')}")
    record(results, "SensorData.getRawData/getData 可调用",
           meta.get('raw0') is not None and meta.get('data0') is not None,
           "getRawData(0,0)/getData(0,0) 返回非 None", f"raw0={meta.get('raw0')} data0={meta.get('data0')}")

    # 回调触发汇总（auto 触发；onStateChanged 硬断言，其余 informational）
    print(f"\n[回调] onStateChanged 状态序列 = {states}", flush=True)
    print(f"[回调] onPowerChanged 触发 {len(powers)} 次 values={powers}", flush=True)
    print(f"[回调] onDeviceInfoUpdate 触发 {len(info_updates)} 次", flush=True)
    record(results, "onStateChanged 触发（连接状态机）", len(states) > 0,
           "连接过程触发 >=1 次 onStateChanged", f"状态序列={states}")
    record(results, "onPowerChanged 触发（informational）", None,
           "init powerRefreshInterval 周期内可选触发", f"触发 {len(powers)} 次 values={powers}")
    record(results, "onDeviceInfoUpdate 触发（informational）", None,
           "init 后 DeviceInfo 更新时可选触发", f"触发 {len(info_updates)} 次")

    # 停流
    try:
        sensor.stopDataNotification()
    except Exception as e:
        print(f"[停流] stopDataNotification 抛异常 {type(e).__name__}: {e}", flush=True)

    ble_path = _get_ble_path(sensor)
    print(f"[bin] stop 后 getParam('DEBUG_BLE_DATA_PATH') = {ble_path!r}", flush=True)

    # 断开：释放 BLE、让 bin 落盘。离线回放必须在「全新、从未连接」的 profile 上跑
    # （本进程的 sensor 已连接/起流过，直接回放会拿到 0 批，且随后 disconnect 会访问越界），
    # 所以回放放到后面的独立子进程里（fresh controller + fresh profile）。
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)

    if not isinstance(ble_path, str) or not ble_path.strip():
        ble_path = _get_ble_path(sensor)
        print(f"[bin] disconnect 后 getParam('DEBUG_BLE_DATA_PATH') = {ble_path!r}", flush=True)

    time.sleep(0.5)

    bins_after = _list_bins(log_dir)
    new_bins = sorted(set(bins_after.keys()) - set(bins_before.keys()))
    bin_path = ble_path if (isinstance(ble_path, str) and ble_path.strip()) else None
    if bin_path is None and new_bins:
        bin_path = bins_after[new_bins[0]]
    have_bin = bool(bin_path) and os.path.isfile(bin_path)
    print(f"[bin] 新增 bin 文件: {new_bins if new_bins else '无'}", flush=True)
    print(f"[bin] bin 路径: {bin_path!r}，文件存在={have_bin}", flush=True)
    record(results, "起流后生成 .bin 文件", have_bin,
           "DEBUG_BLE_DATA_PATH=True 且文件存在", f"{bin_path!r}（存在={have_bin}）")

    # 查看 bin：元数据 + CSV（进程内、纯文件操作）
    if have_bin:
        try:
            info = ctrl.getBinFileInfo(bin_path)
        except Exception as e:
            info = None
            print(f"[bin] getBinFileInfo 抛异常 {type(e).__name__}: {e}", flush=True)
        info_ok = bool(isinstance(info, dict) and info)
        if info_ok:
            print(f"[bin] getBinFileInfo -> device_name={info.get('device_name')}, "
                  f"replay_duration={info.get('replay_duration')}", flush=True)
        record(results, "SensorController.getBinFileInfo 返回元数据", info_ok,
               "返回非空 dict", f"返回 {type(info).__name__}" if info else "返回 None/空")

        try:
            csv_path = ctrl.parseBinToCsv(bin_path)
        except Exception as e:
            csv_path = None
            print(f"[bin] parseBinToCsv 抛异常 {type(e).__name__}: {e}", flush=True)
        csv_ok = bool(csv_path) and os.path.isfile(csv_path)
        print(f"[bin] parseBinToCsv -> {csv_path!r}（存在={csv_ok}）", flush=True)
        record(results, "SensorController.parseBinToCsv 生成 CSV", csv_ok,
               "返回 CSV 路径且文件存在", f"{csv_path!r}（存在={csv_ok}）")
    else:
        record(results, "SensorController.getBinFileInfo 返回元数据", None, "返回非空 dict", "无有效 bin")
        record(results, "SensorController.parseBinToCsv 生成 CSV", None, "返回 CSV 路径且文件存在", "无有效 bin")

    # 清理并终止本进程的 SDK（释放 dongle，避免与下面的回放子进程冲突）
    try:
        sensor.setParam("DEBUG_BLE_DATA_PATH", "False")
    except Exception:
        pass
    try:
        ctrl.setDebugEnabled(False)
    except Exception:
        pass

    ctrl.terminate()

    # 回放：独立子进程里跑（fresh controller + fresh profile，复用官方 console.py --replay 的离线回放逻辑）
    if have_bin:
        print(f"[回放] 子进程离线回放 console.py --replay ...", flush=True)
        rb = 0
        rerr = None
        try:
            console_path = os.path.normpath(
                os.path.join(AUTOMATION_DIR, "..", "..", "examples", "console.py"))
            proc = subprocess.run(
                [sys.executable, console_path, "--replay", bin_path],
                capture_output=True, text=True, encoding="utf-8", errors="replace", env=dict(os.environ, PYTHONIOENCODING="utf-8"), timeout=180)
            stdout = proc.stdout or ""
            m = re.search(r"received\s+(\d+)\s+data batches", stdout)
            rb = int(m.group(1)) if m else 0
            if proc.returncode != 0:
                rerr = f"console.py --replay 退出码 {proc.returncode}"
            elif rb <= 0:
                rerr = "回放解析到 0 批数据"
            print(f"[回放] 子进程 stdout: {stdout.strip()}", flush=True)
            if (proc.stderr or "").strip():
                print(f"[回放] 子进程 stderr: {proc.stderr.strip()}", flush=True)
        except Exception as e:
            rerr = f"{type(e).__name__}: {e}"
            print(f"[回放] 抛异常 {rerr}", flush=True)
        print(f"[回放] 收到 {rb} 批", flush=True)
        record(results, "replayBinFile 回放产生数据", rerr is None and rb > 0,
               "回放后批数 > 0", f"批数={rb}" + (f" err={rerr}" if rerr else ""))
    else:
        record(results, "replayBinFile 回放产生数据", None, "回放后批数 > 0", "无有效 bin")

    # 汇总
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

    print(f"\n[提示] 本次日志/bin 落盘目录: {log_dir}", flush=True)
    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)

if __name__ == "__main__":
    main()
