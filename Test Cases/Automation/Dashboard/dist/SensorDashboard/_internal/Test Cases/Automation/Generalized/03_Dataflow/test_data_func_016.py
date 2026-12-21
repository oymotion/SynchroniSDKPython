# -*- coding: utf-8 -*-
"""DATA-FUNC-016：NTF_IMU 聚合模式（TRANSLATE_IMU=False）聚合批布局符合 spec。

对应用例：03_数据流.md -> DATA-FUNC-016
可自动化：auto（能力判定后执行/跳过；设备上电、在范围内为运行前置）

流程：
  1) scan -> 载入 spec，判定 NTF_IMU 能力（supported=True 且 channels>0），
     不支持则记录「不支持，跳过」并给出结论 SKIP
  2) requireSensor -> connect -> 到达 Ready -> init
  3) 记录测前 getParam("TRANSLATE_IMU") 原值；
     setParam("TRANSLATE_IMU","False") 切到聚合模式（返回 OK 且回读 False；
     若被拒绝则记录「设备/SDK 不支持该开关」并跳过）
  4) 起 NTF_IMU（及 spec 声明的伴随流 co_stream），采集 COLLECT_SECONDS，
     onDataCallback 按 getDataType() 分别统计
  5) 独立断言（每条独立 record）：
     ① 收到 NTF_IMU 聚合批（批数>0、样本数>0）
     ② 聚合批通道数 == spec["streams"]["NTF_IMU"]["channels"]
     ③ 各子流（spec sample_rates.sub_streams）均未投递
     ④ 聚合批元数据合法：各批 getSampleCount()>0、采样率>0 且各批一致
     ⑤ 聚合批 startSampleIndex 单调非递减
  6) 结束：停流、关流、还原 TRANSLATE_IMU 原值、断开

说明：
  本用例验证 TRANSLATE_IMU=False 的聚合形态；拆分形态（四路子流）由
  DATA-FUNC-010 覆盖，控制器开关自身的 get/set/非法值由 PARAM-FUNC-015 覆盖。
  统计一律按 getDataType() 隔离后再按通道遍历，不跨流混加通道索引。

前置条件：
  - 主机(电脑)：蓝牙已开启
  - 待测设备：已上电、在范围内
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

TRANSLATE_KEY = "TRANSLATE_IMU"


def _dt_name(dt):
    try:
        if isinstance(dt, DataType):
            return dt.name
        return DataType(dt).name
    except Exception:
        return str(dt)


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


def _is_error(txt):
    """返回是否表示被拒绝/出错：Error 开头 / 抛异常开头 / '<' 开头。"""
    if not isinstance(txt, str):
        return False
    return txt.startswith("Error") or txt.startswith("抛异常") or txt.startswith("<")


def _imu_capability(spec):
    """从 spec 读取 NTF_IMU 能力：返回 (supported, channels)。"""
    cap = (spec.get("streams") or {}).get("NTF_IMU") or {}
    channels = int(cap.get("channels") or 0)
    return bool(cap.get("supported") is True and channels > 0), channels


def _imu_sub_streams(spec):
    """从 spec 读取 NTF_IMU 拆分的子流 DataType 列表：[(名字, DataType), ...]。"""
    for e in (spec.get("sample_rates") or {}).values():
        if isinstance(e, dict) and e.get("stream") == "NTF_IMU" and e.get("sub_streams"):
            out = []
            for s in e.get("sub_streams"):
                dt = getattr(DataType, s, None)
                if dt is not None:
                    out.append((s, dt))
            return out
    return []


def _imu_co_stream(spec):
    """从 spec 读取 NTF_IMU 的伴随流开关 key（无则 None）。"""
    for e in (spec.get("sample_rates") or {}).values():
        if isinstance(e, dict) and e.get("stream") == "NTF_IMU":
            return e.get("co_stream")
    return None


def _set_ctrl_param(ctrl, key, value):
    """控制器 setParam，异常转成三态可判定的字符串。"""
    try:
        return ctrl.setParam(key, value)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


def _get_ctrl_param(ctrl, key):
    try:
        return ctrl.getParam(key)
    except Exception as e:
        return f"抛异常 {type(e).__name__}: {e}"


class AggregateCollector:
    """统计收到的各 DataType 批数，并记录 NTF_IMU 聚合批的元数据。"""

    def __init__(self):
        self.by_type = {}          # {DataType: 批数}
        self.imu_batches = 0
        self.imu_samples = 0
        self.channel_set = set()
        self.min_sample_count = None
        self.sample_rates = set()
        self.start_indexes = []
        self.index_missing = 0

    def on_data(self, sensor, data):
        items = data if isinstance(data, list) else [data]
        for d in items:
            try:
                dt = d.getDataType()
            except Exception:
                continue
            self.by_type[dt] = self.by_type.get(dt, 0) + 1
            if dt != DataType.NTF_IMU:
                continue
            self.imu_batches += 1
            try:
                ch = int(d.getChannelCount())
                smp = int(d.getSampleCount())
            except Exception:
                ch, smp = 0, 0
            self.channel_set.add(ch)
            self.imu_samples += ch * smp
            if self.min_sample_count is None or smp < self.min_sample_count:
                self.min_sample_count = smp
            try:
                self.sample_rates.add(round(float(d.getSampleRate()), 3))
            except Exception:
                pass
            try:
                self.start_indexes.append(int(d.startSampleIndex))
            except Exception:
                self.index_missing += 1


def _restore_translate(ctrl, restore):
    """还原 TRANSLATE_IMU 原值并打印回读结果。"""
    if not restore:
        return
    ret = _set_ctrl_param(ctrl, TRANSLATE_KEY, restore)
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[还原] setParam({TRANSLATE_KEY!r}, {restore!r}) -> {ret!r}，"
          f"getParam -> {rb!r}", flush=True)


def _cleanup(ctrl, sensor, co_stream, restore):
    try:
        sensor.stopDataNotification()
    except Exception:
        pass
    try:
        sensor.setParam("NTF_IMU", "OFF")
    except Exception:
        pass
    if co_stream:
        try:
            sensor.setParam(co_stream, "OFF")
        except Exception:
            pass
    _restore_translate(ctrl, restore)
    try:
        sensor.disconnect()
    except Exception as e:
        print(f"[断开] SensorProfile.disconnect 抛异常 {type(e).__name__}: {e}", flush=True)


def main():
    ctrl = SensorControllerInstance

    print("=" * 60, flush=True)
    print("DATA-FUNC-016 NTF_IMU 聚合模式（TRANSLATE_IMU=False）聚合批布局符合 spec", flush=True)
    print("=" * 60, flush=True)
    print(f"sdk version = {ctrl.getVersion()}", flush=True)
    print(f"ble backend = {ctrl.getBLEBackendName()}", flush=True)

    print("\n[前置条件]", flush=True)
    print("  - 主机(电脑)：蓝牙已开启", flush=True)
    print("  - 待测设备：已上电、在范围内", flush=True)

    input("\n>>> [人工操作] 请确认待测设备已【开机】且在范围内，"
          "测试过程无需额外动作，完成后按回车继续 ...")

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

    # 能力判定
    imu_supported, imu_channels = _imu_capability(spec)
    sub_streams = _imu_sub_streams(spec)
    co_stream = _imu_co_stream(spec)
    print(f"\n[能力] spec.streams.NTF_IMU：supported={imu_supported} channels={imu_channels} "
          f"sub_streams={[n for n, _ in sub_streams]} co_stream={co_stream!r}", flush=True)

    if not imu_supported:
        record(results, "NTF_IMU 聚合模式布局（spec 能力判定）", None,
               "spec 声明 NTF_IMU（supported 且 channels>0）时校验聚合批布局",
               "spec 未声明 NTF_IMU 能力（不支持，跳过）")
        print("[SKIP] spec 未声明 NTF_IMU 能力，本用例不适用，跳过", flush=True)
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
    print(f"[init] SensorProfile.init() -> {init_txt}", flush=True)
    record(results, "SensorProfile.init 返回 True", iret is True,
           "init() 返回 True", f"init() -> {init_txt}")

    # 测前 TRANSLATE_IMU 原值（用于测后还原）
    original = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"\n[测前] getParam({TRANSLATE_KEY!r}) = {original!r}", flush=True)
    restore = original if original in ("True", "False") else "True"

    # 切聚合模式
    print(f"\n[模式] setParam({TRANSLATE_KEY!r}, 'False')（聚合） ...", flush=True)
    set_txt = _set_ctrl_param(ctrl, TRANSLATE_KEY, "False")
    print(f"[模式] setParam({TRANSLATE_KEY!r}, 'False') -> {set_txt!r}", flush=True)
    if _is_error(set_txt):
        record(results, f"设置 {TRANSLATE_KEY}=False（聚合模式）", None,
               f'ctrl.setParam("{TRANSLATE_KEY}", "False") 返回 "OK"',
               f"被拒绝：{set_txt}（设备/SDK 不支持该开关，跳过）")
        print("[SKIP] 设备/SDK 不支持 TRANSLATE_IMU 开关，跳过聚合模式校验", flush=True)
        _restore_translate(ctrl, restore if original in ("True", "False") else None)
        try:
            sensor.disconnect()
        except Exception:
            pass
        print("\n结论: SKIP", flush=True)
        ctrl.terminate()
        return
    record(results, f"设置 {TRANSLATE_KEY}=False（聚合模式）", set_txt == "OK",
           f'setParam("{TRANSLATE_KEY}", "False") 返回 "OK"', f"返回 {set_txt!r}")
    rb = _get_ctrl_param(ctrl, TRANSLATE_KEY)
    print(f"[模式] getParam({TRANSLATE_KEY!r}) -> {rb!r}", flush=True)
    record(results, f"{TRANSLATE_KEY}=False 回读一致", str(rb) == "False",
           f'getParam("{TRANSLATE_KEY}") == "False"', f"getParam={rb!r}")

    # 起流
    stream_keys = ["NTF_IMU"] + ([co_stream] if co_stream else [])
    for key in stream_keys:
        try:
            p_ret = sensor.setParam(key, "ON")
        except Exception as e:
            p_ret = f"抛异常 {type(e).__name__}: {e}"
        print(f"[起流] setParam({key!r}, 'ON') -> {p_ret!r}", flush=True)
        record(results, f"setParam({key!r}, 'ON') 返回 OK", p_ret == "OK",
               f'setParam("{key}", "ON") 返回 "OK"', f"返回 {p_ret!r}")

    collector = AggregateCollector()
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

    # 采集窗口
    print(f"\n[采集] 采集 {config.COLLECT_SECONDS}s，观察 NTF_IMU 聚合批 ...", flush=True)
    time.sleep(config.COLLECT_SECONDS)
    got_types = {_dt_name(k): v for k, v in collector.by_type.items()}
    print(f"[采集] 收到类型批数={got_types}", flush=True)

    # 停流 + 还原模式 + 断开
    _cleanup(ctrl, sensor, co_stream, restore)

    # ---- 断言 ----
    print(f"\n[分析] NTF_IMU 聚合批数={collector.imu_batches} 样本数={collector.imu_samples} "
          f"通道集合={sorted(collector.channel_set)} 采样率集合={sorted(collector.sample_rates)} "
          f"起始样本索引数={len(collector.start_indexes)}", flush=True)

    # ① 收到 NTF_IMU 聚合批
    got_imu = collector.imu_batches > 0 and collector.imu_samples > 0
    record(results, "收到 NTF_IMU 聚合批", got_imu,
           "采集窗口内收到 NTF_IMU(0x13) 聚合批（批数>0、样本数>0）",
           f"批数={collector.imu_batches} 样本数={collector.imu_samples} 收到类型={got_types}")

    # ② 通道数 == spec
    ch_ok = got_imu and collector.channel_set == {imu_channels}
    record(results, f"聚合批通道数==spec 通道数 {imu_channels}", ch_ok,
           f"各 NTF_IMU 聚合批 getChannelCount()=={imu_channels}",
           f"通道集合={sorted(collector.channel_set)}" if got_imu else "未收到 NTF_IMU 聚合批，无法校验")

    # ③ 无独立子流投递
    leaked = []
    for disp, dt in sub_streams:
        n = collector.by_type.get(dt, 0)
        if n > 0:
            leaked.append(f"{disp}={n}批")
    sub_ok = not leaked
    record(results, "聚合模式下无独立子流投递", sub_ok,
           f"spec 子流 {[n for n, _ in sub_streams]} 均不投递",
           f"收到子流={leaked}" if leaked else "各子流批数均为 0")

    # ④ 聚合批元数据合法
    sr_list = sorted(collector.sample_rates)
    meta_ok = (got_imu
               and collector.min_sample_count is not None
               and collector.min_sample_count > 0
               and len(sr_list) == 1
               and sr_list[0] > 0)
    record(results, "聚合批元数据合法（每批样本数>0、采样率>0且一致）", meta_ok,
           "各批 getSampleCount()>0，各批 getSampleRate() 相同且 >0",
           (f"最小每通道样本数={collector.min_sample_count} 采样率集合={sr_list}"
            if got_imu else "未收到 NTF_IMU 聚合批，无法校验"))

    # ⑤ startSampleIndex 单调非递减
    violations = 0
    for i in range(1, len(collector.start_indexes)):
        if collector.start_indexes[i] < collector.start_indexes[i - 1]:
            violations += 1
    idx_ok = (got_imu and collector.index_missing == 0 and violations == 0)
    record(results, "聚合批 startSampleIndex 单调非递减", idx_ok,
           "各批 startSampleIndex 可读取且后一批 >= 前一批",
           (f"批数={len(collector.start_indexes)} 逆序次数={violations} 读取失败={collector.index_missing}"
            if got_imu else "未收到 NTF_IMU 聚合批，无法校验"))

    # ---- 汇总 ----
    print("\n" + "=" * 60, flush=True)
    print("测试结果汇总", flush=True)
    print("=" * 60, flush=True)
    fail_count = 0
    for rname, status, expect, actual in results:
        if status == "PASS":
            print(f"  [PASS] {rname}（实际: {actual}）", flush=True)
        elif status == "SKIP":
            print(f"  [SKIP] {rname}（{actual}）", flush=True)
        else:
            fail_count += 1
            print(f"  [FAIL] {rname}", flush=True)
            print(f"         期待: {expect}", flush=True)
            print(f"         实际: {actual}", flush=True)

    print("\n结论: " + ("FAIL" if fail_count else "PASS"), flush=True)
    ctrl.terminate()


if __name__ == "__main__":
    main()
