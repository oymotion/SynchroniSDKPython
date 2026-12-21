# -*- coding: utf-8 -*-
"""用例目录扫描：把「脚本文件」和「手工用例 md」合成 章节 → 用例 清单。

数据来源
  1) 脚本：Generalized/**/ 与各设备专项目录下的可执行 .py（含 main() 或 __main__）
  2) 手工用例：Test Cases/Manual Cases/<型号>/NN_xxx.md 里的 ### 用例块
两者按用例 ID 关联：脚本决定「能不能跑」，标题以脚本 docstring 为准；手工用例只补
「优先级 / 手册状态」，不参与标题渲染（各型号手册编号不一致，套用会张冠李戴）。
"""

from __future__ import annotations

import ast
import importlib
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

from runtime import (AUTOMATION_DIR, GENERALIZED_DIR, MANUAL_DIR, REPO_ROOT,
                     TEST_CASES_DIR)

if str(AUTOMATION_DIR) not in sys.path:
    sys.path.insert(0, str(AUTOMATION_DIR))

# 非用例目录（不当作章节）
_SKIP_DIRS = {
    "__pycache__",
    "device_specs",
    "Bug Verification",
    "Dashboard",
}

CHAPTER_TITLES = {
    "01_Control_Scan": "01 控制器与扫描",
    "02_Connection_State": "02 连接与状态机",
    "03_Dataflow": "03 数据流",
    "04_Parameters": "04 参数",
    "05_MultiDevice": "05 多设备同步",
    "06_Bin_Record_Replay": "06 Bin 录制回放",
    "07_Battery_Log": "07 电量日志调试",
    "09_Async_Interface": "09 异步接口",
    "10_Base_Interface_and_Boundary": "10 底层接口与边界",
    "11_Angle": "11 角度",
    "12_Magnetometer": "12 磁力计",
}

# 辅助模块，即便有 main() 也不当用例
_EXCLUDE_STEMS = {
    "config", "common", "__init__", "replay_worker", "multi_common",
    "probe_device", "probe_device_info", "probe_data_types",
    "probe_saturation", "smoke_test", "_debug_battery",
    "test_ctrl_scan_all",
}

# 辅助/手工脚本的简短标题：通用脚本与各设备专项目录顶层的工具脚本，
# 属于「手工按需运行」，不计入自动化用例（auto_type 统一记为 manual）。
AUX_TITLES = {
    "e2e_smoke": "冒烟",
    "longevity": "长稳",
    "longevity_ppg": "PPG 长稳",
    "battery_poll": "电量轮询压测",
    "power_scenario": "数据流+电量场景",
    "ppg_battery_run": "PPG 耗电长跑",
    "stress_connect_stream": "连接起流压测",
    "test_measure_sample_rate": "采样率实测",
    "battery_triage": "电量充电排查",
    "crash_triage": "死机复位排查",
    "temp_imu_only": "IMU 采样率（临时）",
    "discover_params": "参数探测",
    "probe_mag_angle": "磁力角探测",
    "probe_mag": "磁力计探测",
}


# 通用/专项工具脚本的可调参数：界面详情面板据此生成表单，运行时以 SYNC_<key>
# 环境变量注入（脚本用 common.env_int/env_float/env_str/env_list 读取）。
# 默认值/类型从脚本 AST 的模块级常量自动推断；这里只声明「哪些常量可调 + 中文名」。
#   kind 可省略（由常量类型推断）；choices 用于选择框；required 表示不透传就无法运行。
PARAM_HINTS: Dict[str, List[dict]] = {
    "Generalized/longevity.py": [
        {"key": "MIN_DURATION_SECONDS", "label": "最小运行时长（秒）"},
        {"key": "LOW_BATTERY_THRESHOLD", "label": "低电量退出阈值（%）"},
        {"key": "CHECK_INTERVAL", "label": "状态打印周期（秒）"},
        {"key": "RECONNECT_GRACE_SECONDS", "label": "断连重连宽限期（秒）"},
    ],
    "Cerelax Pro/longevity.py": [
        {"key": "MIN_DURATION_SECONDS", "label": "最小运行时长（秒）"},
        {"key": "LOW_BATTERY_THRESHOLD", "label": "低电量退出阈值（%）"},
        {"key": "CHECK_INTERVAL", "label": "状态打印周期（秒）"},
        {"key": "RECONNECT_GRACE_SECONDS", "label": "断连重连宽限期（秒）"},
    ],
    "Generalized/longevity_ppg.py": [
        {"key": "MIN_DURATION_SECONDS", "label": "最小运行时长（秒）"},
        {"key": "LOW_BATTERY_THRESHOLD", "label": "低电量退出阈值（%）"},
        {"key": "CHECK_INTERVAL", "label": "状态打印周期（秒）"},
        {"key": "RECONNECT_GRACE_SECONDS", "label": "断连重连宽限期（秒）"},
        {"key": "PPG_SAMPLE_RATE", "label": "PPG 采样率（Hz）", "kind": "choice",
         "choices": [("50", "50 Hz"), ("100", "100 Hz")]},
    ],
    "Generalized/stress_connect_stream.py": [
        {"key": "MAX_ROUNDS", "label": "连接轮次"},
        {"key": "STREAM_SECONDS", "label": "每轮起流时长（秒）"},
        {"key": "CHECK_INTERVAL", "label": "电量打印周期（秒）"},
    ],
    "Cerelax Pro/stress_connect_stream.py": [
        {"key": "MAX_ROUNDS", "label": "连接轮次"},
        {"key": "STREAM_SECONDS", "label": "每轮起流时长（秒）"},
        {"key": "CHECK_INTERVAL", "label": "电量打印周期（秒）"},
    ],
    "Generalized/battery_poll.py": [
        {"key": "MAX_DURATION_SECONDS", "label": "运行时长（秒）"},
        {"key": "POLL_GAP", "label": "两次查询间隔（秒）"},
        {"key": "FAIL_STOP_COUNT", "label": "连续失败退出次数"},
    ],
    "Generalized/power_scenario.py": [
        {"key": "CASE", "label": "测试点", "kind": "choice", "required": True,
         "choices_from": "CASES"},
        {"key": "BLE_BACKEND", "label": "BLE 后端", "kind": "choice",
         "choices": [("dongle", "USB dongle"), ("winrt", "系统蓝牙"), ("", "SDK 自动")]},
        {"key": "MAX_DURATION_SECONDS", "label": "最长运行时长（秒）"},
        {"key": "FAIL_STOP_COUNT", "label": "连续失败退出次数"},
    ],
    "Generalized/ppg_battery_run.py": [
        {"key": "PPG_SAMPLE_RATE", "label": "PPG 采样率（Hz）", "kind": "choice",
         "choices": [("50", "50 Hz"), ("100", "100 Hz")]},
        {"key": "CHECK_INTERVAL", "label": "检测周期（秒）"},
    ],
    "Generalized/test_measure_sample_rate.py": [
        {"key": "MEASURE_SECONDS", "label": "每档采集时长（秒）"},
        {"key": "WARMUP_SECONDS", "label": "起流预热时长（秒）"},
        {"key": "RATE_FILTER", "label": "只测指定采样率档（空=全部）", "kind": "str", "default": ""},
        {"key": "STREAM_FILTER", "label": "只测指定流（空=全部）", "kind": "str", "default": ""},
    ],
    "Cerelax Pro/test_measure_sample_rate.py": [
        {"key": "MEASURE_SECONDS", "label": "每档采集时长（秒）"},
        {"key": "WARMUP_SECONDS", "label": "起流预热时长（秒）"},
    ],
    "Cerelax Pro/battery_triage.py": [
        {"key": "OBSERVE_SECONDS", "label": "起流监测时长（秒）"},
        {"key": "MONITOR_INTERVAL", "label": "电量查询间隔（秒）"},
        {"key": "POWER_DROP_THRESHOLD", "label": "掉电判定阈值（%）"},
    ],
    "Cerelax Pro/crash_triage.py": [
        {"key": "STAGE_SECONDS", "label": "每阶段停留时长（秒）"},
        {"key": "REPEAT", "label": "完整轮次"},
    ],
    "Cerelax Pro/temp_imu_only.py": [
        {"key": "RATES", "label": "IMU 采样率档位（逗号分隔）"},
        {"key": "MEASURE_SECONDS", "label": "每档采集时长（秒）"},
        {"key": "WARMUP_SECONDS", "label": "起流预热时长（秒）"},
    ],
}

# 自动化类型显示名（Dashboard 徽章 / 报告「类型」列）
AUTO_TYPE_LABEL = {"auto": "自动", "semi-auto": "半自动", "manual": "手工"}

_CHAPTER_PREFIX = re.compile(r"^(\d{2})[_\-\s]")
_STEM_ID = re.compile(r"^test_([a-z]+)_([a-z]+)_(\d{3})$")
_MD_HEADING = re.compile(r"^###\s+(\S+)\s*(.*)$")

# 章节 → 依赖的流能力。spec 里这些流都不支持时，该章节对当前型号没有意义，界面隐藏。
CHAPTER_REQUIRED_STREAMS = {
    "11_Angle": ["NTF_ANGLE_DATA", "NTF_ANGLE", "NTF_MAG_ANGLE"],
    "12_Magnetometer": ["NTF_MAG", "NTF_MAG_ANGLE"],
}


@dataclass
class CaseInfo:
    chapter_id: str
    chapter_title: str
    case_id: str
    title: str
    path: Path
    auto_type: str = "auto"          # auto / semi-auto / manual / unknown
    priority: str = ""
    manual_status: str = ""          # 手工用例 md 里的「测试结果」
    manual_note: str = ""
    doc: str = ""                    # 脚本完整 docstring（详情面板展示）
    params: List[dict] = field(default_factory=list)  # 可调参数 schema（详情面板生成表单）

    @property
    def key(self) -> str:
        """稳定键：相对 Automation 的 posix 路径。"""
        return self.path.relative_to(AUTOMATION_DIR).as_posix()


@dataclass
class Chapter:
    id: str
    title: str
    cases: List[CaseInfo] = field(default_factory=list)
    order: int = 999


# ---------------------------------------------------------------- 手工用例

def _normalize(name: str) -> str:
    return re.sub(r"[\s\-_]", "", name).lower()


def manual_dir_for(name_prefix: str) -> Optional[Path]:
    """按设备 name_prefix 找对应的手工用例目录（只做归一化后的精确匹配）。

    不做前缀/包含匹配：`OB` 这类兜底前缀会误命中 `OB6000C` 的目录，
    导致该型号显示成另一型号的手工用例。
    """
    if not name_prefix or not MANUAL_DIR.is_dir():
        return None
    key = _normalize(name_prefix)
    for d in MANUAL_DIR.iterdir():
        if d.is_dir() and _normalize(d.name) == key:
            return d
    return None


def parse_manual_cases(directory: Optional[Path]) -> Dict[str, dict]:
    """解析手工用例 md，返回 {用例ID: {title, status, priority, note}}。

    只解析 `NN_xxx.md` 章节文件：README、排查记录表等文档里的 `###` 小节
    （按键定义 / LED / A / B …）不是用例，混进来会虚增条目。
    """
    out: Dict[str, dict] = {}
    if not directory or not directory.is_dir():
        return out
    for md in sorted(directory.glob("*.md")):
        if not _CHAPTER_PREFIX.match(md.name):
            continue
        try:
            text = md.read_text(encoding="utf-8")
        except OSError:
            continue
        current_id = None
        for line in text.splitlines():
            m = _MD_HEADING.match(line)
            if m:
                current_id = m.group(1).strip()
                out.setdefault(current_id, {})["title"] = m.group(2).strip()
                continue
            if current_id is None:
                continue
            entry = out[current_id]
            if "测试结果" in line:
                entry["status"] = line.split("：", 1)[-1].split(":", 1)[-1].strip()
            elif "优先级" in line:
                entry["priority"] = line.split("：", 1)[-1].split(":", 1)[-1].strip()
            elif "可自动化" in line:
                value = line.split("：", 1)[-1].split(":", 1)[-1].strip()
                if value:
                    entry["auto"] = value
            elif "人工介入" in line and "无" not in line:
                entry["note"] = line.split("：", 1)[-1].split(":", 1)[-1].strip()
    return out


# ---------------------------------------------------------------- 脚本扫描

def _is_runnable(path: Path) -> bool:
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return False
    return "__main__" in text or "def main(" in text


def _case_id_of(path: Path) -> str:
    m = _STEM_ID.match(path.stem)
    if m:
        return f"{m.group(1).upper()}-{m.group(2).upper()}-{m.group(3)}"
    return path.stem.replace("test_", "").replace("_", "-").upper()


def _docstring_first_line(path: Path) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return ""
    m = re.search(r'^\s*"""(.*?)(?:\n|""")', text, re.S | re.M)
    if not m:
        return ""
    line = m.group(1).strip().splitlines()[0]
    return re.sub(r"^[A-Z]+-[A-Z]+-\d{3}[：:]\s*", "", line).strip()


def _display_title(title: str) -> str:
    """标题展示只裁掉句末中文句号，句内标点与其余文字保持原样。"""
    return (title or "").strip().rstrip("。").strip()


def _docstring_full(path: Path) -> str:
    """读取脚本模块 docstring 全文（详情面板展示「怎么跑/前置条件/判定口径」）。"""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"))
        return ast.get_docstring(tree, clean=False) or ""
    except (OSError, SyntaxError):
        return ""


_MISSING = object()


def _const_eval(node: ast.AST):
    """安全求值脚本常量的默认值：字面量、数字算术、列表、common.env_* 的第二参数。"""
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float, str, bool)):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        values = [_const_eval(elt) for elt in node.elts]
        if any(value is _MISSING for value in values):
            return _MISSING
        return values
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        value = _const_eval(node.operand)
        if not isinstance(value, (int, float)):
            return _MISSING
        return -value if isinstance(node.op, ast.USub) else value
    if isinstance(node, ast.BinOp):
        left, right = _const_eval(node.left), _const_eval(node.right)
        if not isinstance(left, (int, float)) or not isinstance(right, (int, float)):
            return _MISSING
        try:
            if isinstance(node.op, ast.Add):
                return left + right
            if isinstance(node.op, ast.Sub):
                return left - right
            if isinstance(node.op, ast.Mult):
                return left * right
            if isinstance(node.op, ast.Div):
                return left / right
            if isinstance(node.op, ast.FloorDiv):
                return left // right
            if isinstance(node.op, ast.Mod):
                return left % right
            if isinstance(node.op, ast.Pow):
                return left ** right
        except (ArithmeticError, ValueError):
            return _MISSING
        return _MISSING
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and node.func.attr.startswith("env_") and len(node.args) >= 2):
        return _const_eval(node.args[1])
    return _MISSING


def _assign_value(node: ast.AST):
    value = _const_eval(node)
    return None if value is _MISSING else value


def _module_constants(path: Path) -> Dict[str, object]:
    """提取模块级「大写常量」的取值（兼容 common.env_* 包装，用于参数默认值/类型推断）。"""
    out: Dict[str, object] = {}
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"))
    except (OSError, SyntaxError):
        return out
    for node in tree.body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target = node.targets[0]
        if not isinstance(target, ast.Name) or not target.id.isupper():
            continue
        value = _assign_value(node.value)
        if value is not None:
            out[target.id] = value
    return out


def _cases_choices(path: Path) -> List[tuple]:
    """解析 power_scenario 的 CASES：{测试点: {desc: ...}} -> [(key, 'key · desc')]。

    CASES 的 value 里引用了常量（非字面量），故不能整体 literal_eval，按 AST 逐项取 desc。
    """
    choices: List[tuple] = []
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"))
    except (OSError, SyntaxError):
        return choices
    for node in tree.body:
        if not (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id == "CASES"
                and isinstance(node.value, ast.Dict)):
            continue
        for key_node, val_node in zip(node.value.keys, node.value.values):
            try:
                key = ast.literal_eval(key_node)
            except (ValueError, SyntaxError):
                continue
            desc = ""
            if isinstance(val_node, ast.Dict):
                for k, v in zip(val_node.keys, val_node.values):
                    if isinstance(k, ast.Constant) and k.value == "desc" and isinstance(v, ast.Constant):
                        desc = str(v.value)
                        break
            choices.append((str(key), f"{key} · {desc}" if desc else str(key)))
    choices.sort(key=lambda item: item[0])
    return choices


def _kind_of(value) -> str:
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, int):
        return "int"
    if isinstance(value, float):
        return "float"
    if isinstance(value, (list, tuple)):
        return "list"
    return "str"


def _build_params(rel_key: str, path: Path) -> List[dict]:
    """按 PARAM_HINTS 生成参数 schema（默认值/类型从脚本常量推断）。"""
    hints = PARAM_HINTS.get(rel_key)
    if not hints:
        return []
    consts = _module_constants(path)
    params: List[dict] = []
    for hint in hints:
        item = dict(hint)
        key = item["key"]
        if item.get("choices_from") == "CASES":
            item["choices"] = _cases_choices(path)
            item.pop("choices_from", None)
        if key in consts:
            item.setdefault("default", consts[key])
        if "kind" not in item:
            item["kind"] = _kind_of(item.get("default", ""))
        item.setdefault("default", "")
        params.append(item)
    return params


def _auto_type_of(path: Path, manual: dict) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        text = ""
    m = re.search(r"可自动化[：:]\s*(semi-auto|auto|manual)", text)
    if m:
        return m.group(1)
    return manual.get("auto") or "auto"


def _chapter_of(folder: Path) -> tuple:
    """返回 (chapter_id, chapter_title, order)。"""
    name = folder.name
    m = _CHAPTER_PREFIX.match(name)
    order = int(m.group(1)) if m else 99
    if name == GENERALIZED_DIR.name:
        return ("generalized", "通用脚本", 40)
    title = CHAPTER_TITLES.get(name)
    if title:
        return (name, title, order)
    if folder.parent == GENERALIZED_DIR:
        return (name, name.replace("_", " "), order)
    return (f"device:{name}", f"{name} 专项", 50)


def load_spec_for(name_prefix: str) -> Optional[dict]:
    """按型号取 device_specs 里的 SPEC（读不到返回 None，调用方按「不过滤」处理）。"""
    if not name_prefix:
        return None
    try:
        import config
        key = config.MODEL_SPEC.get(name_prefix)
        if not key:
            return None
        module = importlib.import_module(f"device_specs.{key}")
        spec = getattr(module, "SPEC", None)
        return spec if isinstance(spec, dict) else None
    except Exception:
        return None


def _chapter_supported(chapter_id: str, spec: Optional[dict]) -> bool:
    """当前型号 spec 是否具备该章节所需的流能力。"""
    required = CHAPTER_REQUIRED_STREAMS.get(chapter_id)
    if not required or not spec:
        return True
    streams = spec.get("streams") or {}
    for key in required:
        cap = streams.get(key) or {}
        if cap.get("supported") is True and (cap.get("channels") or 0) > 0:
            return True
    return False


def _dir_matches_model(dir_name: str, model_key: str) -> bool:
    """设备专项目录名与型号是否匹配（容忍空格/横线差异，如 Cerelax-Pro 对 Cerelax Pro；
    容忍固件型号的 -E 后缘，如 gForceMax-E 对 gForceMax，也兼容已归一化的名字）。"""
    if not model_key:
        return True
    d = _normalize(re.sub(r"[-_\s]?e$", "", dir_name, flags=re.IGNORECASE))
    m = _normalize(re.sub(r"[-_\s]?e$", "", model_key, flags=re.IGNORECASE))
    return d == m or d.endswith(m) or m.endswith(d)


def scan_chapters(manual_index: Dict[str, dict], model: str = "",
                  spec: Optional[dict] = None) -> List[Chapter]:
    """扫描所有章节与用例。

    model 为空时列出全部设备专项目录；否则只保留该型号的专项章节。
    spec 传入时，按流能力过滤掉该型号不支持的章节（如 11 角度 / 12 磁力计）。
    通用章节（Generalized）默认全部保留，因为它们是 spec 驱动、跨型号共用的。
    Generalized 根目录与设备专项目录顶层的工具脚本按「手工脚本」收录
    （auto_type=manual，标题取 AUX_TITLES 简称），不参与自动化批量运行。
    """
    model_key = _normalize(model)
    chapters: Dict[str, Chapter] = {}

    def add_script(folder: Path, script: Path, manual_tool: bool = False):
        chapter_id, chapter_title, order = _chapter_of(folder)
        chapter = chapters.setdefault(
            chapter_id, Chapter(id=chapter_id, title=chapter_title, order=order)
        )
        case_id = _case_id_of(script)
        manual = manual_index.get(case_id, {})
        rel_key = script.relative_to(AUTOMATION_DIR).as_posix()
        chapter.cases.append(
            CaseInfo(
                chapter_id=chapter_id,
                chapter_title=chapter_title,
                case_id=case_id,
                title=_display_title(
                    (AUX_TITLES.get(script.stem) if manual_tool else "")
                    or _docstring_first_line(script)
                    or script.stem
                ),
                path=script,
                auto_type="manual" if manual_tool else _auto_type_of(script, manual),
                priority=manual.get("priority", ""),
                manual_status=manual.get("status", ""),
                manual_note=manual.get("note", ""),
                doc=_docstring_full(script),
                params=_build_params(rel_key, script),
            )
        )

    # 1) Generalized 各章节
    if GENERALIZED_DIR.is_dir():
        for sub in sorted(GENERALIZED_DIR.iterdir()):
            if sub.is_dir() and sub.name not in _SKIP_DIRS:
                for script in sorted(sub.glob("*.py")):
                    if script.stem in _EXCLUDE_STEMS or script.stem.startswith("_"):
                        continue
                    add_script(sub, script)
        for script in sorted(GENERALIZED_DIR.glob("*.py")):
            if script.stem in _EXCLUDE_STEMS or script.stem.startswith("_"):
                continue
            if _is_runnable(script):
                add_script(GENERALIZED_DIR, script, manual_tool=True)

    # 2) 设备专项目录（按当前型号过滤）
    for sub in sorted(AUTOMATION_DIR.iterdir()):
        if not sub.is_dir() or sub.name in _SKIP_DIRS:
            continue
        if not _dir_matches_model(sub.name, model_key):
            continue
        scripts = [p for p in sorted(sub.glob("*.py"))
                   if p.stem not in _EXCLUDE_STEMS
                   and not p.stem.startswith("_")
                   and not p.stem.endswith("_common")
                   and _is_runnable(p)]
        for script in scripts:
            add_script(sub, script, manual_tool=True)

    result = sorted(chapters.values(), key=lambda c: (c.order, c.id))
    result = [ch for ch in result if _chapter_supported(ch.id, spec)]
    for chapter in result:
        chapter.cases.sort(key=lambda c: (c.case_id, c.path.name))
    return result
