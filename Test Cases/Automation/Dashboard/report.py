# -*- coding: utf-8 -*-
"""生成与 Test Reports 现有风格一致的 HTML 测试报告。"""

from __future__ import annotations

import html
import platform
import re
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

from catalog import AUTO_TYPE_LABEL, CaseInfo
from runtime import REPORT_DIR

_STATUS_META = {
    "PASS": ("通过", "badge-pass"),
    "FAIL": ("失败", "badge-fail"),
    "SKIP": ("跳过", "badge-skip"),
    "ERROR": ("异常", "badge-fail"),
    "STOPPED": ("中止", "badge-pending"),
    "": ("未运行", "badge-na"),
}

_CSS = """
  * { margin: 0; padding: 0; box-sizing: border-box; }
  body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Microsoft YaHei", sans-serif; background: #f5f7fa; color: #333; line-height: 1.6; padding: 20px; }
  .container { max-width: 1200px; margin: 0 auto; }
  h1 { font-size: 24px; color: #1a1a2e; margin-bottom: 4px; }
  .subtitle { color: #666; font-size: 14px; margin-bottom: 20px; }
  .summary { display: grid; grid-template-columns: repeat(5, 1fr); gap: 12px; margin-bottom: 24px; }
  .summary-card { border-radius: 8px; padding: 16px; text-align: center; color: #fff; }
  .summary-card.total { background: #4a5568; }
  .summary-card.pass { background: #38a169; }
  .summary-card.fail { background: #e53e3e; }
  .summary-card.pending { background: #ed8936; }
  .summary-card.skip { background: #a0aec0; }
  .summary-card .num { font-size: 32px; font-weight: 700; }
  .summary-card .label { font-size: 13px; opacity: 0.9; margin-top: 4px; }
  .rate-bar { background: #e2e8f0; height: 12px; border-radius: 6px; margin-bottom: 8px; overflow: hidden; display: flex; }
  .rate-bar .pass-fill { background: #38a169; height: 100%; }
  .rate-bar .fail-fill { background: #e53e3e; height: 100%; }
  .rate-bar .pending-fill { background: #ed8936; height: 100%; }
  .rate-bar .skip-fill { background: #a0aec0; height: 100%; }
  .rate-text { font-size: 13px; color: #666; text-align: center; margin-bottom: 20px; }
  .info-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-bottom: 24px; }
  .info-card { background: #fff; border-radius: 8px; padding: 16px; box-shadow: 0 1px 3px rgba(0,0,0,.08); }
  .info-card h3 { font-size: 14px; color: #4a5568; margin-bottom: 8px; border-bottom: 1px solid #edf2f7; padding-bottom: 8px; }
  .info-card table { width: 100%; font-size: 13px; }
  .info-card td { padding: 3px 8px; }
  .info-card td:first-child { color: #718096; width: 40%; }
  section { margin-bottom: 24px; }
  section h2 { font-size: 18px; color: #2d3748; margin-bottom: 12px; padding: 8px 12px; background: #fff; border-radius: 8px; box-shadow: 0 1px 3px rgba(0,0,0,.08); }
  section h2 .count { font-size: 13px; color: #718096; font-weight: normal; margin-left: 8px; }
  table { width: 100%; border-collapse: collapse; background: #fff; border-radius: 8px; overflow: hidden; box-shadow: 0 1px 3px rgba(0,0,0,.08); }
  th, td { padding: 10px 14px; text-align: left; font-size: 13px; }
  th { background: #edf2f7; color: #4a5568; font-weight: 600; }
  tr:not(:last-child) td { border-bottom: 1px solid #edf2f7; }
  tr:hover td { background: #f7fafc; }
  .badge { display: inline-block; padding: 2px 8px; border-radius: 4px; font-size: 12px; font-weight: 600; }
  .badge-pass { background: #c6f6d5; color: #276749; }
  .badge-fail { background: #fed7d7; color: #9b2c2c; }
  .badge-pending { background: #feebc8; color: #9c4221; }
  .badge-skip { background: #edf2f7; color: #718096; }
  .badge-na { background: #edf2f7; color: #a0aec0; }
  .footer { text-align: center; color: #a0aec0; font-size: 12px; margin-top: 32px; padding: 16px; }
  .module-toc { display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 16px; }
  .module-toc a { text-decoration: none; font-size: 13px; padding: 4px 10px; border-radius: 4px; background: #edf2f7; color: #4a5568; }
  .module-toc a:hover { background: #e2e8f0; }
  .mono { font-family: Consolas, Monaco, monospace; }
  td.note { color: #718096; max-width: 320px; }
"""


def _esc(text: str) -> str:
    return html.escape(str(text or ""))


def _badge(status: str) -> str:
    label, cls = _STATUS_META.get(status or "", _STATUS_META[""])
    return f'<span class="badge {cls}">{label}</span>'


# 跳过原因行：兼容顶格/缩进的 [SKIP]/[跳过]
_SKIP_LINE = re.compile(r"^\s*\[(?:SKIP|跳过)\]\s*(.+)$")


def _reason_from_lines(lines: List[str]) -> str:
    """从脚本输出里提取跳过原因：优先 [SKIP]/[跳过] 行，其次「[结论] 不适用」的说明。"""
    for line in lines:
        m = _SKIP_LINE.match(line)
        if m:
            return m.group(1).strip()
    for i, line in enumerate(lines):
        s = line.strip()
        if s.startswith("[结论]") and "不适用" in s:
            for nxt in lines[i + 1:]:
                t = nxt.strip()
                if t.startswith("- 说明"):
                    return t.split("：", 1)[-1].strip()
            return s[len("[结论]"):].strip()
    for line in lines:
        s = line.strip()
        if "不适用" in s or "跳过" in s:
            return s.lstrip("- ").strip()
    return ""


def _skip_note(rec: dict) -> str:
    """跳过用例的备注：结果里没存原因时回读该用例日志补上，避免报告只写「跳过」不说原因。"""
    note = (rec.get("note") or "").strip()
    if note:
        return note
    log_path = rec.get("log_path") or ""
    if log_path:
        try:
            path = Path(log_path)
            if path.is_file():
                reason = _reason_from_lines(
                    path.read_text(encoding="utf-8", errors="replace").splitlines())
                if reason:
                    return reason
        except OSError:
            pass
    return "脚本未注明跳过原因"


def _scope_counts(cases: List[CaseInfo]) -> Dict[str, int]:
    """按用例 ID 中的类型段统计：边界/性能/鲁棒性单列，其余归入功能用例。"""
    def count(token: str) -> int:
        return sum(1 for c in cases if f"-{token}-" in c.case_id)

    bnd, perf, rob = count("BND"), count("PERF"), count("ROB")
    return {
        "func": len(cases) - bnd - perf - rob,
        "bnd": bnd,
        "perf": perf,
        "rob": rob,
    }


def generate_report(
    model: str,
    device_label: str,
    device_mac: str,
    sdk_version: str,
    chapters: List,
    results: Dict[str, dict],
    firmware: str = "",
    ble_backend: str = "",
    out_dir: Optional[Path] = None,
) -> Path:
    """按章节 + 结果生成报告，返回报告文件路径。

    只包含 results 中有结果的用例（即本次运行过的部分），备注填脚本给出的失败/跳过原因。
    """
    active_chapters = [ch for ch in chapters if any(c.key in results for c in ch.cases)]
    all_cases: List[CaseInfo] = [
        c for ch in active_chapters for c in ch.cases if c.key in results
    ]
    counts = {"PASS": 0, "FAIL": 0, "SKIP": 0, "ERROR": 0, "STOPPED": 0, "": 0}
    for case in all_cases:
        rec = results.get(case.key) or {}
        status = rec.get("status", "")
        counts[status] = counts.get(status, 0) + 1

    # BLE 后端按报告内各用例实际执行时记录的值汇总（同一后端只显示一次）；
    # 老结果没有记录时回退到导出时读到的当前后端。
    backends: List[str] = []
    for case in all_cases:
        value = str((results.get(case.key) or {}).get("ble_backend") or "").strip()
        if value and value not in backends:
            backends.append(value)
    ble_label = " + ".join(backends) or (ble_backend or "—")

    total = len(all_cases)
    fail = counts["FAIL"] + counts["ERROR"]
    executed = total - counts[""]
    pass_rate = (counts["PASS"] / executed * 100) if executed else 0.0
    scope = _scope_counts(all_cases)

    def pct(value: int) -> float:
        return round(value / total * 100, 1) if total else 0.0

    now = datetime.now()
    out_dir = out_dir or REPORT_DIR
    out_dir.mkdir(parents=True, exist_ok=True)
    safe_model = "".join(ch for ch in model if ch not in '\\/:*?"<>|').strip() or "device"
    report_path = out_dir / f"test_report_{safe_model}-{now.strftime('%m%d-%H%M')}.html"

    toc = "".join(
        f'<a href="#{_esc(ch.id)}">{_esc(ch.title)}</a>' for ch in active_chapters
    )

    sections = []
    for chapter in active_chapters:
        chapter_cases = [c for c in chapter.cases if c.key in results]
        ch_pass = sum(1 for c in chapter_cases if (results.get(c.key) or {}).get("status") == "PASS")
        ch_fail = sum(1 for c in chapter_cases
                      if (results.get(c.key) or {}).get("status") in ("FAIL", "ERROR"))
        ch_skip = sum(1 for c in chapter_cases if (results.get(c.key) or {}).get("status") == "SKIP")
        rows = []
        for case in chapter_cases:
            rec = results.get(case.key) or {}
            status = rec.get("status", "")
            note = _esc(_skip_note(rec) if status == "SKIP" else (rec.get("note") or ""))
            rows.append(
                "<tr>"
                f'<td class="mono">{_esc(case.case_id)}</td>'
                f"<td>{_esc(case.title)}</td>"
                f'<td>{_esc(AUTO_TYPE_LABEL.get(case.auto_type, case.auto_type))}</td>'
                f"<td>{_badge(status)}</td>"
                f'<td class="note">{note}</td>'
                "</tr>"
            )
        sections.append(
            f'<section id="{_esc(chapter.id)}">'
            f'<h2>{_esc(chapter.title)} '
            f'<span class="count">{len(chapter_cases)} 用例 | {ch_pass} PASS | {ch_fail} FAIL'
            f'{" | " + str(ch_skip) + " SKIP" if ch_skip else ""}</span></h2>'
            "<table>"
            "<tr><th>用例 ID</th><th>名称</th><th>类型</th><th>结果</th><th>备注</th></tr>"
            + "".join(rows)
            + "</table></section>"
        )

    doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>{_esc(model)} 测试报告 - {now.strftime('%Y-%m-%d %H:%M')}</title>
<style>{_CSS}</style>
</head>
<body>
<div class="container">

<h1>{_esc(model)} 传感器 SDK 测试报告</h1>
<div class="subtitle">SDK 版本: {_esc(sdk_version or '未知')} &nbsp;|&nbsp; 固件版本: {_esc(firmware or '—')} &nbsp;|&nbsp; 设备: {_esc(device_label)}
{'（MAC: ' + _esc(device_mac) + '）' if device_mac else ''} &nbsp;|&nbsp; 报告时间: {now.strftime('%Y-%m-%d %H:%M:%S')}</div>

<div class="summary">
  <div class="summary-card total"><div class="num">{total}</div><div class="label">本次运行</div></div>
  <div class="summary-card pass"><div class="num">{counts['PASS']}</div><div class="label">通过</div></div>
  <div class="summary-card fail"><div class="num">{fail}</div><div class="label">失败</div></div>
  <div class="summary-card pending"><div class="num">{counts['STOPPED']}</div><div class="label">中止</div></div>
  <div class="summary-card skip"><div class="num">{counts['SKIP']}</div><div class="label">跳过/不适用</div></div>
</div>

<div class="rate-bar">
  <div class="pass-fill" style="width:{pct(counts['PASS'])}%"></div>
  <div class="fail-fill" style="width:{pct(fail)}%"></div>
  <div class="pending-fill" style="width:{pct(counts['STOPPED'])}%"></div>
  <div class="skip-fill" style="width:{pct(counts['SKIP'])}%"></div>
</div>
<div class="rate-text">通过率: {pass_rate:.1f}%（{counts['PASS']}/{executed} 已执行）&nbsp;|&nbsp; 含跳过在内: {pct(counts['PASS'])}%（{counts['PASS']}/{total}）</div>

<div class="info-grid">
  <div class="info-card">
    <h3>测试环境</h3>
    <table>
      <tr><td>SDK 版本</td><td>{_esc(sdk_version or '未知')}</td></tr>
      <tr><td>设备固件</td><td>{_esc(firmware or '—')}</td></tr>
      <tr><td>设备型号</td><td>{_esc(model)}</td></tr>
      <tr><td>设备 MAC</td><td>{_esc(device_mac or '未登记')}{'（' + _esc(device_label) + '）' if device_label else ''}</td></tr>
      <tr><td>BLE 后端</td><td>{_esc(ble_label)}</td></tr>
      <tr><td>Python 版本</td><td>{_esc(platform.python_version())}</td></tr>
      <tr><td>操作系统</td><td>{_esc(platform.system() + ' ' + platform.release())}</td></tr>
    </table>
  </div>
  <div class="info-card">
    <h3>测试范围</h3>
    <table>
      <tr><td>测试模块</td><td>{len(active_chapters)} 个模块</td></tr>
      <tr><td>功能用例</td><td>{scope['func']} 个</td></tr>
      <tr><td>边界用例</td><td>{scope['bnd']} 个</td></tr>
      <tr><td>性能用例</td><td>{scope['perf']} 个</td></tr>
      <tr><td>鲁棒性用例</td><td>{scope['rob']} 个</td></tr>
    </table>
  </div>
</div>

<div class="module-toc">{toc}</div>

{''.join(sections)}

<div class="footer">由 Sensor SDK Dashboard 于 {now.strftime('%Y-%m-%d %H:%M:%S')} 自动生成</div>
</div>
</body>
</html>
"""
    report_path.write_text(doc, encoding="utf-8")
    return report_path
