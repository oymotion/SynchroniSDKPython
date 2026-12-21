# -*- coding: utf-8 -*-
"""DATA-FUNC-015：EEG 数据真实性：样本非全零、幅值合理（佩戴后）。

对应用例：03_数据流.md -> DATA-FUNC-015
可自动化：semi-auto（需人工确认头环已正确佩戴、电极接触良好）

流程：
  1) 载入 spec 判定 NTF_EEG 能力（supported=True 且 channels>0），不支持则记录
     「不支持，跳过」并给出结论 SKIP
  2) 人工分步确认：
     第一步：确认已正确佩戴头环、电极接触良好
     第二步：起流前确认佩戴未松动、测试期间保持静止
  3) scan -> requireSensor -> connect -> 到达 Ready -> init
  4) setParam("NTF_EEG","ON") -> startDataNotification -> 采集 COLLECT_SECONDS=10s
     onDataCallback 只处理 getDataType()==NTF_EEG，按通道收集 getData(ch, si)
     （通道数取数据包 getChannelCount()，通道索引 0..N-1）
  5) 独立断言（每条独立 record）：
     ① 所有通道样本非全零（排除"收到数据但内容为空"的假流）
     ② 至少一个通道方差 > 0（std > 1e-9）
     ③ 每通道幅值 (max-min)/2 > 0 且 < 1e6（uV 量级上限；超界判 FAIL"幅值异常/疑似未佩戴"）
     ④ 多通道时任意两通道波形不完全相同（单通道记 SKIP，不适用）
  6) 结束：停流、关 EEG、断开

说明：
  覆盖"收到数据但内容为空/恒定"的失效模式；若 10s 内未收到任何 EEG 数据，
  所有数据断言判 FAIL 并打印 spec / 设备信息诊断（区分"不支持"与"未佩戴"）。
  统计一律按 getDataType() 隔离后再按通道遍历，不跨流混加通道索引。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内、头环已正确佩戴（电极接触良好）
"""

import os
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
AUTOMATION_DIR = os.path.dirname(os.path.dirname(BASE_DIR))
sys.path.insert(0, AUTOMATION_DIR)

from sensor import *
import config
import common
from common import record, scan_and_match

COLLECT_SECONDS = 10      # EEG 采集时长（秒）
STD_EPS = 1e-9            # 判定"方差非零"的标准差阈值
AMPLITUDE_MAX_UV = 1e6    # 幅值上限（uV 量级），超界视为异常/疑似未佩戴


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


class EegCollector:
    """只收集 NTF_EEG：按通道累积 getData(ch, si) 样本（通道索引 0 起始）。"""

    def __init__(self):
        self.batches = 0
        self.channels = 0
        self.per_ch = []        # 每通道样本列表
        self.sample_rate = None

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
            except Exception:
                continue
            if dt != DataType.NTF_EEG:
                continue
            self.batches += 1
            if self.sample_rate is None:
                try:
                    self.sample_rate = float(d.getSampleRate())
                except Exception:
                    self.sample_rate = None
            try:
                n_ch = d.getChannelCount()
                n_smp = d.getSampleCount()
            except Exception:
                continue
            if n_ch > self.channels:
                self.channels = n_ch
                while len(self.per_ch) < n_ch:
                    self.per_ch.append([])
            for ch in range(min(n_ch, len(self.per_ch))):
                bucket = self.per_ch[ch]
                for si in range(n_smp):
                    try:
                        v = d.getData(ch, si)
                    except Exception:
                        continue
                    if v is None:
                        continue
                    bucket.append(v)


def _stats(values):
    """返回 (mean, std, min, max)；空列表返回 None。"""
    if not values:
        return None
    n = len(values)
    mean = sum(values) / n
    var = sum((v - mean) ** 2 for v in values) / n
    std = var ** 0.5
    return mean, std, min(values), max(values)


def _diagnose(spec, info):
    """打印 spec 与设备信息诊断（无数据时定位原因用）。"""
    print("\n[诊断] spec 与设备信息 ...", flush=True)
    print(f"[诊断] spec.model = {spec.get('model')}", flush=True)
    print(f"[诊断] spec.streams.NTF_EEG = {(spec.get('streams') or {}).get('NTF_EEG')}", flush=True)
    for k, v in (spec.get("sample_rates") or {}).items():
        if isinstance(v, dict) and v.get("stream") == "NTF_EEG":
            print(f"[诊断] spec.sample_rates.{k} = {v}", flush=True)
    if info is None:
        print("[诊断] DeviceInfo 不可用（getDeviceInfo 返回 None）", flush=True)
        return
    for field in ("ModelName", "FirmwareVersion", "EegChannelCount", "EegSampleRate"):
        try:
            print(f"[诊断] DeviceInfo.{field} = {getattr(info, field, None)}", flush=True)
        except Exception:
            pass


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-015 EEG 数据真实性（佩戴后）", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)
    print("  - 待测设备：头环已正确佩戴、电极接触良好（本用例 semi-auto）", flush=True)

    # 人工分步确认：第一步 —— 佩戴
    input("\n>>> [人工操作 第一步] 请确认已正确佩戴头环、电极接触良好，"
          "完成后按回车继续 ...")

    results = []

    # 环境检查
    is_enable = ctrl.isEnable
    print(f"\n[环境检查] SensorController.isEnable = {is_enable}", flush=True)
    if is_enable is not True:
        print("[跳过] 前置条件不满足：电脑蓝牙未开启。请先开启【电脑】蓝牙后重跑。", flush=True)
        ctrl.terminate()
        return

    # 扫描匹配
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

    spec = _load_spec(target)
    if spec is None:
        record(results, "载入设备 spec", False, "能从广播名提取 identity 并载入对应 spec", "spec 载入失败")
        print("\n结论: FAIL", flush=True)
        ctrl.terminate()
        return
    record(results, "载入设备 spec", True, "能从广播名提取 identity 并载入对应 spec", f"model={spec.get('model')}")

    # 能力判定：NTF_EEG 是否受支持
    eeg_cap = (spec.get("streams") or {}).get("NTF_EEG") or {}
    eeg_channels = int(eeg_cap.get("channels") or 0)
    eeg_supported = bool(eeg_cap.get("supported") is True and eeg_channels > 0)
    print(f"\n[能力] spec.streams.NTF_EEG：supported={eeg_cap.get('supported')} "
          f"channels={eeg_channels}", flush=True)

    if not eeg_supported:
        record(results, "NTF_EEG 数据真实性（spec 能力判定）", None,
               "spec 声明 NTF_EEG（supported 且 channels>0）时校验数据真实性",
               "spec 未声明 NTF_EEG 能力（不支持，跳过）")
        print("[SKIP] spec 未声明 NTF_EEG 能力，本用例不适用，跳过", flush=True)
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
    print(f"\n[init] SensorProfile.init({config.PACKAGE_SAMPLE_COUNT}, "
          f"{config.POWER_REFRESH_INTERVAL_MS}) ...", flush=True)
    try:
        iret = sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
        init_txt = f"返回 {iret}"
    except Exception as e:
        iret = None
        init_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[init] SensorProfile.init() -> {init_txt}  hasInited={sensor.hasInited}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True, "init() 返回 True",
           f"init() -> {init_txt}")

    info = None
    try:
        info = sensor.getDeviceInfo()
    except Exception as e:
        print(f"[info] getDeviceInfo 抛异常 {type(e).__name__}: {e}", flush=True)

    # 开 EEG 流
    print("\n[起流] setParam('NTF_EEG', 'ON') ...", flush=True)
    try:
        p_ret = sensor.setParam("NTF_EEG", "ON")
        p_txt = f"返回 {p_ret!r}"
    except Exception as e:
        p_ret = None
        p_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] setParam('NTF_EEG', 'ON') -> {p_txt}", flush=True)
    record(results, "setParam('NTF_EEG', 'ON') 返回 OK", p_ret == "OK",
           "setParam 返回 OK", f"setParam('NTF_EEG', 'ON') -> {p_ret!r}")

    # 人工分步确认：第二步 —— 起流前确认佩戴状态
    input("\n>>> [人工操作 第二步] 请确认头环佩戴未松动，"
          f"测试期间请保持静止（即将采集 {COLLECT_SECONDS}s EEG 数据），完成后按回车继续 ...")

    collector = EegCollector()
    sensor.onDataCallback = collector.on_data

    print("[起流] SensorProfile.startDataNotification() ...", flush=True)
    try:
        sret = sensor.startDataNotification()
        start_txt = f"返回 {sret}"
    except Exception as e:
        sret = None
        start_txt = f"抛异常 {type(e).__name__}: {e}"
    print(f"[起流] SensorProfile.startDataNotification() -> {start_txt}  "
          f"isDataTransfering={sensor.isDataTransfering}", flush=True)
    record(results, "SensorProfile.startDataNotification 返回 True", sret is True,
           "startDataNotification() 返回 True", f"startDataNotification() -> {start_txt}")

    # 采集窗口
    print(f"\n[采集] 采集 {COLLECT_SECONDS}s EEG 数据 ...", flush=True)
    time.sleep(COLLECT_SECONDS)

    # 停流
    try:
        sensor.stopDataNotification()
    except Exception:
        pass

    # ---- 数据分析与断言 ----
    print(f"\n[分析] EEG 批数={collector.batches} 通道数={collector.channels} "
          f"getSampleRate()={collector.sample_rate}", flush=True)

    if collector.batches == 0 or not collector.per_ch or collector.channels <= 0:
        print(f"[FAIL] {COLLECT_SECONDS}s 内未收到任何 EEG 数据，无法校验数据真实性", flush=True)
        detail = (f"批数={collector.batches} 通道数={collector.channels} "
                  f"每通道样本数={[len(b) for b in collector.per_ch]}")
        record(results, "采集窗口内收到 NTF_EEG 数据", False,
               f"{COLLECT_SECONDS}s 内收到 NTF_EEG 回调批数 > 0", detail)
        record(results, "EEG 样本非全零", False, "各通道样本存在非零值",
               "未收到 EEG 数据，无法校验")
        record(results, "EEG 至少一个通道方差 > 0", False, "至少一个通道 std > 1e-9",
               "未收到 EEG 数据，无法校验")
        record(results, "EEG 幅值在生理合理范围", False,
               f"每通道 (max-min)/2 > 0 且 < {AMPLITUDE_MAX_UV:g} uV",
               "未收到 EEG 数据，无法校验")
        record(results, "多通道 EEG 波形不完全相同", None,
               "通道数 >= 2 时任意两通道波形不完全相同",
               "未收到 EEG 数据，无法校验")
        _diagnose(spec, info)
    else:
        record(results, "采集窗口内收到 NTF_EEG 数据", collector.batches > 0,
               f"{COLLECT_SECONDS}s 内收到 NTF_EEG 回调批数 > 0",
               f"批数={collector.batches} 通道数={collector.channels} "
               f"每通道样本数={[len(b) for b in collector.per_ch]}")

        # ① 所有通道样本非全零
        empty_chs = []
        all_zero_chs = []
        for ch, bucket in enumerate(collector.per_ch):
            if not bucket:
                empty_chs.append(ch)
                continue
            if all(v == 0 for v in bucket):
                all_zero_chs.append(ch)
        record(results, "EEG 样本非全零", not all_zero_chs and not empty_chs,
               "每个通道都收到样本且存在非零值",
               f"全零通道={all_zero_chs} 无样本通道={empty_chs}")

        # ② 至少一个通道方差 > 0
        stds = []
        for bucket in collector.per_ch:
            st = _stats(bucket)
            stds.append(None if st is None else st[1])
        nonzero_std = [i for i, sd in enumerate(stds) if sd is not None and sd > STD_EPS]
        record(results, "EEG 至少一个通道方差 > 0", bool(nonzero_std),
               f"至少一个通道 std > {STD_EPS:g}",
               f"各通道 std={[('N/A' if sd is None else f'{sd:.4g}') for sd in stds]}")

        perfail_chs = []      # 幅值越界/为零的通道
        amp_details = []
        for ch, bucket in enumerate(collector.per_ch):
            st = _stats(bucket)
            if st is None:
                amp_details.append(f"ch{ch}:无样本")
                perfail_chs.append(ch)
                continue
            _, _, vmin, vmax = st
            half = (vmax - vmin) / 2.0
            amp_details.append(f"ch{ch}:{half:.4g}")
            if not (half > 0 and half < AMPLITUDE_MAX_UV):
                perfail_chs.append(ch)
        # ③ 每通道幅值在生理合理范围
        if perfail_chs:
            print(f"[分析] 幅值异常通道={perfail_chs}（详情 {amp_details}）", flush=True)
            record(results, "EEG 幅值在生理合理范围（未过零且未超上限）", False,
                   f"每通道 (max-min)/2 位于 (0, {AMPLITUDE_MAX_UV:g}) uV",
                   f"越界通道={perfail_chs} 各通道幅值={amp_details}（幅值异常/疑似未佩戴）")
        else:
            record(results, "EEG 幅值在生理合理范围（未过零且未超上限）", True,
                   f"每通道 (max-min)/2 位于 (0, {AMPLITUDE_MAX_UV:g}) uV",
                   f"各通道幅值(uV)={amp_details}")

        # ④ 多通道时任意两通道波形不完全相同
        valid_buckets = [(ch, b) for ch, b in enumerate(collector.per_ch) if b]
        if len(valid_buckets) < 2:
            record(results, "多通道 EEG 波形不完全相同", None,
                   "通道数 >= 2 时任意两通道波形不完全相同",
                   f"有效通道数={len(valid_buckets)}（单通道，不适用）")
        else:
            identical_pairs = []
            for i in range(len(valid_buckets)):
                for j in range(i + 1, len(valid_buckets)):
                    ch_i, b_i = valid_buckets[i]
                    ch_j, b_j = valid_buckets[j]
                    n = min(len(b_i), len(b_j))
                    if n == 0:
                        continue
                    if all(b_i[k] == b_j[k] for k in range(n)):
                        identical_pairs.append((ch_i, ch_j))
            record(results, "多通道 EEG 波形不完全相同", not identical_pairs,
                   "任意两通道波形不完全相同（不恒等）",
                   f"完全相同的通道对={identical_pairs}" if identical_pairs
                   else f"比较通道数={len(valid_buckets)}，无完全相同通道对")

    # 清理：停流、关 EEG、断开
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    try:
        sensor.setParam("NTF_EEG", "OFF")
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
    skip_count = 0
    fail_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            skip_count += 1
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            fail_count += 1
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)
            all_pass = False

    if skip_count:
        print(f"\n注意：{skip_count} 项不适用（未参与 PASS/FAIL 判定）。", flush=True)
    if fail_count:
        print(f"\n注意：{fail_count} 项 FAIL。若为「未佩戴/接触不良」导致，"
              f"请确认佩戴状态后重跑；若佩戴正常仍失败，需按数据真实性问题上报。", flush=True)

    print("\n结论: " + ("PASS" if all_pass else "FAIL"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
