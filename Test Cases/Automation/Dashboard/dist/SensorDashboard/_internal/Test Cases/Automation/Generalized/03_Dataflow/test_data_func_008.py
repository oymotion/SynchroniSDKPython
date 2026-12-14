# -*- coding: utf-8 -*-
"""DATA-FUNC-008 丢包标记可读性（isLost 样本级 / lostPackageCount 包级）。

对应用例：03_数据流.md -> DATA-FUNC-008
可自动化：semi-auto（需人工制造轻微信号干扰以触发丢包）

流程：
  1) scan -> requireSensor -> connect -> 到达 Ready -> init
  2) 从 spec 选择一条受支持的主数据流起流
  3) startDataNotification 后，人工轻微遮挡/移远设备制造干扰（保持连接不断链）
  4) 采集 15s 收集所有批次，统计每批的 getLostPackageCount() 与 sample.isLost 置位样本数：
     - getLostPackageCount() 可调用且非负
     - isLost(ci, si) 在所有通道/样本上可调用
     - 每批 isLost=True 的样本数不超过该批样本总数

说明：
  isLost 是「样本级」丢包标记，lostPackageCount 是「包级」丢包计数；
  一包中包含多个样本，两者粒度不同，**不要求数量一一对应**，
  因此不再断言「计数为 0 就无 isLost」「计数 >0 就必有 isLost」。
  本用例通过人工制造轻微干扰触发丢包，确认两类丢包信息都能被正常读取即可。
  起流数据源从 spec 动态选取，不写死具体设备/流。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内
"""

import os
import re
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


def _supported_streams(spec):
    streams = spec.get("streams") or {}
    return [s for s, c in streams.items()
            if isinstance(c, dict) and c.get("supported") is True and (c.get("channels") or 0) > 0]


def _stream_default_hz(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name:
            try:
                return float(e.get("default") or 0)
            except Exception:
                return 0.0
    return 0.0


def _has_sub_streams(spec, stream_name):
    for e in (spec.get("sample_rates") or {}).values():
        if e.get("stream") == stream_name and e.get("sub_streams"):
            return True
    return False


def _primary_stream(spec):
    supported = _supported_streams(spec)
    if not supported:
        return None
    direct = [s for s in supported if not _has_sub_streams(spec, s)]
    pool = direct or supported
    return max(pool, key=lambda s: _stream_default_hz(spec, s))


LOST_OBSERVE_SECONDS = 15  # 采集观察时长（秒），留足人工制造干扰的时间
EVIDENCE_DIR = os.path.join(BASE_DIR, "evidence")  # bin/log 取证输出目录


def _list_bins(d):
    """列出目录下所有 .bin 文件（文件名 -> 绝对路径）。"""
    if not d or not os.path.isdir(d):
        return {}
    out = {}
    for fn in os.listdir(d):
        if fn.lower().endswith(".bin"):
            out[fn] = os.path.join(d, fn)
    return out


class LostCollector:
    """收集所有批次，记录每批的 lostPackageCount、isLost 置位样本数与 isLost 调用异常数。"""

    def __init__(self):
        self.batches = []  # 每项 (lost_count, lost_samples, batch_samples, islost_errors)
        self.total_samples = 0

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                n_ch = d.getChannelCount()
                n_smp = d.getSampleCount()
            except Exception:
                n_ch = 0
                n_smp = 0
            lost_samples = 0
            batch_samples = 0
            islost_errors = 0
            for ci in range(n_ch):
                for si in range(n_smp):
                    batch_samples += 1
                    try:
                        if d.isLost(ci, si):
                            lost_samples += 1
                    except Exception:
                        islost_errors += 1
            try:
                lost_count = d.getLostPackageCount()
            except Exception:
                lost_count = None  # 标记为调用异常
            self.batches.append((lost_count, lost_samples, batch_samples, islost_errors))
            self.total_samples += batch_samples


def check_lost_consistency(batches, results):
    """校验丢包相关接口可用性。

    isLost 是「样本级」丢包标记，lostPackageCount 是「包级」丢包计数；
    一包包含多个样本，两者粒度不同、不要求数量一一对应，这里只校验各自合法可读。
    """

    def add(name, ok, expect, actual):
        record(results, name, ok, expect, actual)

    # getLostPackageCount 可调用且非负
    err = next((f"批次{i} 抛异常" for i, (lc, _, _, _) in enumerate(batches) if lc is None), None)
    add("getLostPackageCount 可调用（所有批次）", err is None,
        "getLostPackageCount() 返回合法值", err if err else "全部可调用")
    neg = next((f"批次{i} lostPackageCount={lc}"
                for i, (lc, _, _, _) in enumerate(batches)
                if isinstance(lc, int) and lc < 0), None)
    add("lostPackageCount 非负", neg is None, "lostPackageCount >= 0", neg if neg else "全部非负")

    # isLost 在所有通道/样本上可调用
    islost_errs = sum(e for _, _, _, e in batches)
    add("isLost 可调用（所有通道/样本）", islost_errs == 0,
        "isLost(ci, si) 均无异常",
        f"调用异常 {islost_errs} 次" if islost_errs else "全部可调用")

    # 样本级标记的合法性自检：置位数不超过样本总数
    over = next((f"批次{i} isLost样本={ls} > 批样本数={bs}"
                 for i, (_, ls, bs, _) in enumerate(batches) if ls > bs), None)
    add("isLost 标记数不超过批样本数", over is None,
        "每批 isLost=True 样本数 <= 批样本数", over if over else "全部合法")


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-008 丢包标记可读性（isLost 样本级 / lostPackageCount 包级）", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试过程无需额外动作，完成后按回车继续 ...")

    results = []

    # ---- 取证：开启 log（必须在 scan/connect 之前开启，否则早期日志不落盘）----
    out_dir = EVIDENCE_DIR
    os.makedirs(out_dir, exist_ok=True)
    print(f"\n[取证] bin/log 输出目录: {out_dir}", flush=True)
    try:
        ctrl.setLogPath(True, out_dir)
    except Exception as e:
        print(f"[取证] setLogPath 抛异常 {type(e).__name__}: {e}", flush=True)
    try:
        ctrl.setDebugEnabled(True)
    except Exception as e:
        print(f"[取证] setDebugEnabled 抛异常 {type(e).__name__}: {e}", flush=True)
    bins_before = _list_bins(out_dir)

    # 环境检查
    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        ctrl.terminate()
        return

    # 扫描匹配（未匹配到时自动重试，最多 3 次，间隔 10s）
    print(f"\n[扫描] SensorController.scan({config.SCAN_TIMEOUT_MS})，未匹配时最多重试 3 次（间隔 10s）...", flush=True)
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

    stream_key = _primary_stream(spec)
    if stream_key is None:
        record(results, "存在受支持的数据流（spec.streams）", None,
               "spec.streams 中至少一条 supported 且 channels>0",
               "spec 未声明任何受支持的数据流")
        print("[SKIP] spec 未声明任何受支持的数据流，无法起流测试，跳过", flush=True)
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return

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

    # init
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, {config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True", f"init() -> {init_txt}")

    # 开启 BLE 层调试日志（记录底层收发，用于报 bug 取证）
    try:
        sensor.setParam("DEBUG_LOG_PATH", "True")
    except Exception as e:
        print(f"[取证] setParam('DEBUG_LOG_PATH','True') 抛异常 {type(e).__name__}: {e}", flush=True)

    # 起主数据流
    print(f"\n[起流] SensorProfile.setParam({stream_key!r}, 'ON') ...", flush=True)
    try:
        p_ret = sensor.setParam(stream_key, "ON")
        p_txt = f"返回 {p_ret!r}"
    except Exception as e:
        p_ret = None
        p_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] setParam({stream_key!r}, 'ON') -> {p_txt}", flush=True)

    collector = LostCollector()
    sensor.onDataCallback = collector.on_data

    print("[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    # 开始录 bin（起流后即录，覆盖整个观察窗口，落盘丢包数据用于报 bug 取证）
    try:
        bret = sensor.setParam("DEBUG_BLE_DATA_PATH", "True")
        print(f"[取证] setParam('DEBUG_BLE_DATA_PATH','True') -> {bret!r}", flush=True)
    except Exception as e:
        print(f"[取证] setParam('DEBUG_BLE_DATA_PATH','True') 抛异常 {type(e).__name__}: {e}", flush=True)

    # 采集窗口（semi-auto：人工制造轻微干扰触发丢包）
    input("\n>>> [人工操作] 请轻微遮挡/移远待测设备制造信号干扰（保持 deviceState==Ready，勿导致断链），"
          "用于触发丢包，完成后按回车开始采集 ...")

    print(f"\n[采集] 观察 {LOST_OBSERVE_SECONDS}s ...", flush=True)
    time.sleep(LOST_OBSERVE_SECONDS)
    print(f"[采集] 收到批数={len(collector.batches)} 样本数={collector.total_samples}", flush=True)

    # 统计本次是否真的发生丢包（包级与样本级分别统计，二者不一定相等）
    total_lost_count = sum(lc for lc, _, _, _ in collector.batches if isinstance(lc, int))
    total_lost_samples = sum(ls for _, ls, _, _ in collector.batches)
    if total_lost_count > 0 or total_lost_samples > 0:
        print(f"[丢包] 本次发生丢包：包级 lostPackageCount={total_lost_count}，"
              f"样本级 isLost 样本={total_lost_samples}", flush=True)
    else:
        print("[丢包] 本次未发生丢包（lostPackageCount 恒 0，isLost 全 False）。"
              "若需验证丢包可观测性，请加强干扰后重试。", flush=True)

    if not collector.batches:
        record(results, "采集窗口内收到至少一批 SensorData", False,
               "onDataCallback 收到 >=1 批数据", f"批数={len(collector.batches)}")
        print("[FAIL] 未收到任何 SensorData 批次，无法校验丢包一致性", flush=True)
    else:
        record(results, "采集窗口内收到至少一批 SensorData", True,
               "onDataCallback 收到 >=1 批数据",
               f"批数={len(collector.batches)} 样本数={collector.total_samples}")
        print("\n[校验] 丢包接口可读性（包级 / 样本级独立统计）...", flush=True)
        for i, (lc, ls, bs, le) in enumerate(collector.batches):
            print(f"  批次{i}: lostPackageCount={lc} isLost样本={ls} 批样本数={bs} isLost异常={le}", flush=True)
        check_lost_consistency(collector.batches, results)

    # 清理
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    try:
        sensor.setParam("DEBUG_BLE_DATA_PATH", "False")
    except Exception:
        pass
    try:
        sensor.setParam(stream_key, "OFF")
    except Exception:
        pass
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)

    # ---- 取证：定位新增 bin + 转 CSV ----
    print("\n" + "=" * 60, flush=True)
    print("取证结果（bin/log）", flush=True)
    print("=" * 60, flush=True)

    # 优先用 SDK 返回的 BLE 数据路径，其次用目录内新增 .bin 兜底
    ble_path = None
    try:
        ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
    except Exception:
        pass
    if not (isinstance(ble_path, str) and ble_path.strip()):
        try:
            ble_path = sensor.getParam("DEBUG_BLE_DATA_PATH")
        except Exception:
            pass

    time.sleep(0.5)
    bins_after = _list_bins(out_dir)
    new_bins = sorted(set(bins_after.keys()) - set(bins_before.keys()))
    bin_path = ble_path if (isinstance(ble_path, str) and ble_path.strip()) else None
    if not (bin_path and os.path.isfile(bin_path)):
        bin_path = bins_after[new_bins[0]] if new_bins else None
    have_bin = bool(bin_path) and os.path.isfile(bin_path)

    print(f"[bin] 新增 bin: {new_bins if new_bins else '无'}", flush=True)
    print(f"[bin] 路径: {bin_path!r}  存在={have_bin}", flush=True)

    if have_bin:
        try:
            info = ctrl.getBinFileInfo(bin_path)
        except Exception as e:
            info = None
            print(f"[bin] getBinFileInfo 抛异常 {type(e).__name__}: {e}", flush=True)
        if isinstance(info, dict) and info:
            print(f"[bin] device_name={info.get('device_name')}  replay_duration={info.get('replay_duration')}", flush=True)
        try:
            csv_path = ctrl.parseBinToCsv(bin_path)
        except Exception as e:
            csv_path = None
            print(f"[CSV] parseBinToCsv 抛异常 {type(e).__name__}: {e}", flush=True)
        csv_ok = isinstance(csv_path, str) and os.path.isfile(csv_path)
        print(f"[CSV] parseBinToCsv -> {csv_path!r}  存在={csv_ok}", flush=True)
    print(f"[log] 目录: {out_dir}（sdk 调试日志 + BLE 调试日志已写入）", flush=True)

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    all_pass = True
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        else:
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
        if status != "PASS":
            all_pass = False

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
