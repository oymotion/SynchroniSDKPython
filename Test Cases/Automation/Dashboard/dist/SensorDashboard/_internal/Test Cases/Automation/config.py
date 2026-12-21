# -*- coding: utf-8 -*-
"""测试设备配置（支持多台设备）。

DEVICES 为设备列表，每台字段：
    name_prefix : 型号标识（如 "OB6000A"/"OB6000C"/"gForceUltra-E"/"gForceMax-E"/"Cerelax-Pro"），
                  用作 spec 加载键（common.load_spec），不参与蓝牙扫描匹配
    mac         : 精确 MAC 地址（大写、含冒号）；非空时优先按 MAC 精确匹配
    identity    : 蓝牙地址后四位（如 "6C6B"，对应广播名 "OB6000C(6C6B)" 括号内部分）；
                  非空时按广播名后四位精确匹配

匹配优先级：mac > identity（不再按 name_prefix 前缀匹配，设备广播名经常变化、不可靠）。

当前目标设备：
    TARGET_IDENTITY 指定本轮要测的设备 identity（逗号分隔，可多个），
    各脚本统一从 common.py 读，不要在脚本里硬编码 identity 字符串。
    例：TARGET_IDENTITY = "80F9" 或 "80F9,6C6B"。
"""

import os

# ---- 通用测试参数 ----
SCAN_TIMEOUT_MS = 5000              # 扫描时长（毫秒）
COLLECT_SECONDS = 5                 # 起流后采集时长（秒）
PACKAGE_SAMPLE_COUNT = 20           # init(packageSampleCount, ...)
POWER_REFRESH_INTERVAL_MS = 1000    # init(..., powerRefreshInterval)
MIN_SAMPLES = 1                     # 判定"收到数据"的最小样本数

# ---- 当前目标设备（逗号分隔，脚本统一从 common.py 读）----
#TARGET_IDENTITY = "B383"            # 多设备如 "80F9,6C6B"（当前探测 OB6000A 206F）
#TARGET_IDENTITY = "6C6B,206F"            # 多设备如 "80F9,6C6B"（当前探测 OB6000A 206F）
#TARGET_IDENTITY = "80AF"    #gForceOct+
#TARGET_IDENTITY = "9FE1"   #gForceUltra
#TARGET_IDENTITY = "E4F2"   #OB5000
#TARGET_IDENTITY = "EB2F"  #OBM5000
#TARGET_IDENTITY = "1D0E"  #rehArm
#TARGET_IDENTITY = "854A"  #Cerelax Pro
#TARGET_IDENTITY = "851C"  #Cerelax Pro
# TARGET_IDENTITY = "8517"  #Cerelax Pro
# TARGET_IDENTITY = "9746"  #Cerelax Pro
TARGET_IDENTITY = "6C6B"  #OB6000C
# TARGET_IDENTITY = "A2A3"  #gForceUltra
# TARGET_IDENTITY = "9AA7"  #gForceMax-E
# TARGET_IDENTITY = "9A9B"  #gForceMax-E
# TARGET_IDENTITY = "9A99"  #gForceMax-E

# ---- 设备列表（支持多台）----
# 注意：所有目标设备 identity 必须在此列表中，否则 common.py 启动时报错。
DEVICES = [
    {
        "name_prefix": "OB3000",
        "mac": "",
        "identity": "C2D5",
    },
    
    {
        "name_prefix": "OB6000C",
        "mac": "78:1C:9D:E4:6C:6B",
        "identity": "6C6B",
    },

    # OB6000A（EEG 采样率支持 250/500 两档，区别于 OB6000C 固定 250）
    {
        "name_prefix": "OB6000A",
        "mac": "",              # TODO: 填入 OB6000A 实际 MAC（可选，用于精确匹配）
        "identity": "XXXX",     # TODO: 填入 OB6000A 广播名后四位 identity（如 "1234"）
    },

    {
        "name_prefix": "OB",
        "mac": "",
        "identity": "2046",
    },

    {
        "name_prefix": "OB6000A",
        "mac": "F0:44:D3:EC:20:6F",
        "identity": "206F",
    },
    {
        "name_prefix": "OB",
        "mac": "78:1C:9D:E4:5B:82",
        "identity": "5B82",
    },
    {
        "name_prefix": "gForceUltra-E",
        "mac": "BC:93:2A:3F:9F:E1",
        "identity": "9FE1",
    },
    {
        "name_prefix": "gForceUltra-E",   # A2A3，规格同 gForceUltra-E
        "mac": "BC:93:2A:3F:A2:A3",
        "identity": "A2A3",
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:85:0B",
        "identity": "850B",
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:85:1C",
        "identity": "851C"
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:85:17",
        "identity": "8517"
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:85:4A",
        "identity": "854A"
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:84:F9",
        "identity": "84F9"
    },
    {
        "name_prefix": "Cerelax-Pro",
        "mac": "BC:93:2A:3F:97:46",
        "identity": "9746"
    },
    {
        "name_prefix": "gForceMax-E",
        "mac": "BC:93:2A:3F:9A:91",           
        "identity": "9A91",
    },
    {
        "name_prefix": "gForceMax-E",
        "mac": "BC:93:2A:3F:9A:99",
        "identity": "9A99",
    },
    {
        "name_prefix": "gForceMax-E",
        "mac": "BC:93:2A:3F:9A:9B",
        "identity": "9A9B",
    },
    {
        "name_prefix": "gForceMax-E",
        "mac": "BC:93:2A:3F:9A:A7",
        "identity": "9AA7",
    },
    {
        "name_prefix": "gForceMax-E",
        "mac": "BC:93:2A:3F:9A:A0",
        "identity": "9AA0",
    },
    {
        "name_prefix": "OYFM7020",
        "mac": "BC:93:2A:3F:80:CE", 
        "identity": "80CE",
    },
    {
        "name_prefix": "ORehabArm",
        "mac": "A0:E6:F8:4C:1D:0E",              # TODO: 待探测后回填精确 MAC
        "identity": "1D0E",
    },
    {
        "name_prefix": "OBM5000",
        "mac": "C4:64:E3:DB:EB:2F",
        "identity": "EB2F",
    },
    {
        "name_prefix": "OB5000",
        "mac": "D8:71:4D:8D:6D:EF",
        "identity": "6DEF",
    },
    {
        "name_prefix": "OB5000",
        "mac": "C4:64:E3:D8:E4:F2",
        "identity": "E4F2",
    },
    {
        "name_prefix": "gForceOct+",
        "mac": "BC:93:2A:3F:80:AF",
        "identity": "80AF",
    },
]

# ---- 运行时目标覆盖（Dashboard 设备选择 / 环境变量 SYNC_TARGET_IDENTITY）----
# 支持逗号分隔的多台（多设备用例联合扫描）；只有登记在 DEVICES 里的 identity 才会生效，
# 未登记的被忽略，避免误连未登记设备。全部无效时沿用上面的默认值。
_env_target = os.environ.get("SYNC_TARGET_IDENTITY", "").strip().upper()
if _env_target:
    _defined_identities = {(d.get("identity") or "").strip().upper() for d in DEVICES}
    _defined_identities.discard("XXXX")  # 占位 identity 不参与运行时覆盖
    _env_ids, _seen_ids = [], set()
    for _ident in (s.strip() for s in _env_target.split(",")):
        if _ident and _ident in _defined_identities and _ident not in _seen_ids:
            _seen_ids.add(_ident)
            _env_ids.append(_ident)
    if _env_ids:
        TARGET_IDENTITY = ",".join(_env_ids)

# ---- 设备规格映射（name_prefix -> device_specs 下的文件名，不含 .py 后缀）----
# 每个设备型号一份 spec（期望基线），测试脚本用 common.load_spec(name_prefix) 读取。
# 同型号多台设备共用同一份 spec，避免逐次确认。新增型号：复制规格文件 + 在此注册映射。
# 注意：OB 系列已按广播名型号细化（OB6000A/OB6000C 各自 spec）。
#       2046/5B82 型号待探测确认，暂兜底到 ob6000c；OB3000 等其它型号待补。
MODEL_SPEC = {
    "gForceUltra-E": "gforce_ultra_e",
    "OB6000A": "ob6000a",
    "OB6000C": "ob6000c",
    "OB": "ob6000c",   # 兜底：未知 OB 型号暂按 OB6000C
    "Cerelax-Pro": "cerelax_pro",
    "gForceMax-E": "gforce_max_e",
    "ORehabArm": "rehab_arm",
    "OB3000": "ob3000",
    "OB5000": "ob5000",
    "gForceOct+": "gforce_oct_plus",
}