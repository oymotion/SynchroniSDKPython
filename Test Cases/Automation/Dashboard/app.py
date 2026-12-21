# -*- coding: utf-8 -*-
"""Sensor SDK 自动化测试台（本地 Web 界面）。

用法（在 Automation 目录下）：
    python Dashboard/app.py

流程：选设备 → 选章节 → 运行本章 / 一键运行全部 → 看实时日志 → 自动生成 HTML 报告。
"""

from __future__ import annotations

import atexit
import html
import logging
import logging.handlers
import os
import queue
import socket
import sys
import threading
import time
import traceback
import urllib.request
import webbrowser
from pathlib import Path

from runtime import AUTOMATION_DIR, EVIDENCE_DIR, FROZEN, LOG_DIR, OUTPUT_ROOT
if str(AUTOMATION_DIR) not in sys.path:
    sys.path.insert(0, str(AUTOMATION_DIR))


def _use_utf8_stdio() -> None:
    """脚本子进程的 stdout/stderr 统一 UTF-8，避免父进程按 UTF-8 解码时中文乱码。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def _prepare_script_path(target: Path) -> None:
    """把脚本所在目录加到 sys.path[0]，模拟 `python script.py` 的导包行为。

    打包模式用 runpy.run_path 执行脚本，默认不会把脚本目录放进 sys.path，
    导致脚本 import 同目录辅助模块（如 05_MultiDevice/multi_common.py）失败。
    """
    script_dir = str(target.parent)
    if script_dir not in sys.path:
        sys.path.insert(0, script_dir)


def _maybe_run_script() -> None:
    """打包(exe)模式下把本程序当 python 用，执行内置脚本。

    支持的调用形式（runner 与脚本内部都会用到）：
      <exe> --run-script <相对 Automation 的脚本路径> [argv...]
      <exe> -c "<代码>"
      <exe> <脚本路径>.py [argv...]
    脚本里常用 sys.executable 起子进程；打包后 sys.executable 就是本 exe，
    必须在这里接管，否则会被误当成「启动面板」而抢占 8688 端口。
    """
    if not getattr(sys, "frozen", False):
        return
    import runpy

    args = sys.argv[1:]
    if not args:
        return

    if args[0] == "--run-script":
        rel = (args[1] if len(args) > 1 else "").replace("\\", "/")
        target = AUTOMATION_DIR / rel
        if not target.is_file():
            print(f"[Dashboard] 找不到要运行的脚本: {rel}", file=sys.stderr, flush=True)
            sys.exit(2)
        _use_utf8_stdio()
        sys.argv = [str(target)] + args[2:]
        _prepare_script_path(target)
        runpy.run_path(str(target), run_name="__main__")
        sys.exit(0)

    if args[0] == "-c":
        _use_utf8_stdio()
        code = args[1] if len(args) > 1 else ""
        sys.argv = ["-c"] + args[2:]
        exec(compile(code, "<string>", "exec"), {"__name__": "__main__"})
        sys.exit(0)

    rest = list(args)
    while rest and rest[0] in ("-u", "-B", "-O", "-OO", "-E", "-S"):
        rest.pop(0)
    if rest and rest[0].lower().endswith(".py"):
        target = Path(rest[0])
        if not target.is_absolute():
            candidate = Path.cwd() / rest[0]
            target = candidate if candidate.is_file() else AUTOMATION_DIR / rest[0]
        if not target.is_file():
            print(f"[Dashboard] 找不到脚本: {rest[0]}", file=sys.stderr, flush=True)
            sys.exit(2)
        _use_utf8_stdio()
        sys.argv = [str(target)] + rest[1:]
        _prepare_script_path(target)
        runpy.run_path(str(target), run_name="__main__")
        sys.exit(0)


# ------------------------------------------------------------ 运行保障
DEFAULT_PORT = 8688
_PID = os.getpid()


def _setup_logging() -> None:
    """启动、端口选择、未捕获异常同时写入日志文件，黑窗口被关后仍可排查。"""
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        file_handler = logging.handlers.RotatingFileHandler(
            LOG_DIR / "dashboard.log", maxBytes=2 * 1024 * 1024, backupCount=2, encoding="utf-8")
        file_handler.setFormatter(logging.Formatter(
            "%(asctime)s %(levelname)s %(name)s [pid %(process)d]: %(message)s"))
    except OSError:
        file_handler = logging.StreamHandler(sys.stderr)
    console_handler = logging.StreamHandler(sys.stderr)
    console_handler.setFormatter(logging.Formatter("%(levelname)s:     %(message)s"))

    root = logging.getLogger()
    root.setLevel(logging.INFO)
    for handler in (file_handler, console_handler):
        if handler not in root.handlers:
            root.addHandler(handler)
    logging.getLogger("uvicorn.access").setLevel(logging.WARNING)

    def _log_exception(exc_type, exc, tb) -> None:
        logging.getLogger("dashboard").error(
            "未捕获异常:\n%s", "".join(traceback.format_exception(exc_type, exc, tb)))

    sys.excepthook = _log_exception
    threading.excepthook = lambda args: _log_exception(
        args.exc_type, args.exc_value, args.exc_traceback)


def _port_is_free(port: int) -> bool:
    # 注意：Windows 上带 SO_REUSEADDR 会允许重复绑定已被占用的端口，判断会失真，这里不能加。
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        try:
            sock.bind(("0.0.0.0", port))
        except OSError:
            return False
    return True


def _alive_on(port: int) -> bool:
    """端口上是否已经是本测试台，用于重复启动时复用而不是抢端口。"""
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/__alive", timeout=1.5) as resp:
            return resp.status == 200 and b"sensor-dashboard" in resp.read(64)
    except Exception:
        return False


def _choose_port() -> int:
    """默认 8688：被本测试台占用则直接开浏览器退出；被其它程序占用则顺延。"""
    if _port_is_free(DEFAULT_PORT):
        return DEFAULT_PORT
    if _alive_on(DEFAULT_PORT):
        logging.getLogger("dashboard").info("检测到已在运行的实例（%s），打开浏览器后退出", DEFAULT_PORT)
        webbrowser.open(f"http://127.0.0.1:{DEFAULT_PORT}/")
        sys.exit(0)
    for port in range(DEFAULT_PORT + 1, DEFAULT_PORT + 101):
        if _port_is_free(port):
            logging.getLogger("dashboard").warning("端口 %s 被其它程序占用，改用 %s", DEFAULT_PORT, port)
            return port
    logging.getLogger("dashboard").error("%s 起 100 个端口均被占用，仍尝试 %s",
                                        DEFAULT_PORT, DEFAULT_PORT)
    return DEFAULT_PORT


_maybe_run_script()
_setup_logging()
atexit.register(lambda: logging.getLogger("dashboard").info("进程退出 pid=%s", _PID))

from nicegui import app as napp, run, ui

import config
from catalog import (AUTO_TYPE_LABEL, GENERALIZED_DIR, AUTOMATION_DIR as AUTO_DIR,
                     MANUAL_DIR, load_spec_for, manual_dir_for, parse_manual_cases,
                     scan_chapters)
from report import REPORT_DIR, generate_report
from runner import CaseRunner
from state import STATUS_LABEL, StateStore

STATUS_COLOR = {
    "PASS": "positive",
    "FAIL": "negative",
    "ERROR": "negative",
    "SKIP": "warning",
    "STOPPED": "orange",
    "RUNNING": "primary",
    "": "grey",
}

REPORT_DIR.mkdir(parents=True, exist_ok=True)
napp.add_static_files("/reports", str(REPORT_DIR))
# 失败用例证据包（zip）：用例行「证据」按钮从这里下载
EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
napp.add_static_files("/evidence", str(EVIDENCE_DIR))


@napp.get("/__alive")
def _alive() -> dict:
    """供重复启动探测，避免第二个实例抢占端口。"""
    return {"app": "sensor-dashboard", "pid": _PID}


def _sdk_version() -> str:
    try:
        from sensor import SensorControllerInstance
        return str(SensorControllerInstance.getVersion())
    except Exception:
        return ""


def _ble_backend_name() -> str:
    try:
        from sensor import SensorControllerInstance
        return str(SensorControllerInstance.getBLEBackendName() or "")
    except Exception:
        return ""


class Dashboard:
    def __init__(self) -> None:
        self.store = StateStore()
        self.chapters = []
        self.case_index = {}
        self.current_chapter = None
        self.selected_device = config.TARGET_IDENTITY.split(",")[0].strip().upper()
        self.online: dict[str, dict] = {}
        self.sdk_version = ""
        self.ble_backend = ""
        self.selected_model = self._resolve_initial_model()
        # 05 多设备同步专用：与主设备组成 2 台联合扫描的第二台设备
        self.second_device = ""
        self.second_model = ""

        self.run_queue: list = []
        self.run_total = 0
        self.run_done = 0
        self.active_runner: "CaseRunner | None" = None
        self.current_case = None
        self.batch_started = 0.0
        self.last_report: "Path | None" = None
        # 详情弹窗里填写的运行参数（case.key -> {参数名: 值}），运行该用例时注入环境变量
        self.pending_params: dict[str, dict] = {}
        # 固件版本缓存（identity -> "V1.0.8（Hardware 1.40）"），避免每次出报告都重连设备
        self.firmware_cache: dict[str, str] = {}
        # 首次运行前后台预读固件：_awaiting_start 表示在等读完后启动用例，_firmware_priming 表示正在后台读
        self._awaiting_start = False
        self._firmware_priming = False
        # 本轮刚跑完的用例结果缓存（导出时与磁盘结果合并）
        self.session_results: dict[str, dict] = {}
        # 用例行状态徽章的容器槽（case.key -> element），只重建单行、避免整表重建导致滚动回顶
        self._status_slots: dict[str, object] = {}
        # 用例行「证据」下载链接的容器槽（case.key -> element），跑完有新证据包时单独刷新
        self._evidence_slots: dict[str, object] = {}

        self._reload_catalog()
        self._build()
        ui.timer(0.15, self._drain)

    # ------------------------------------------------------------ 数据准备
    def _reload_catalog(self) -> None:
        name_prefix, _ = self._device_meta()
        manual_dir = manual_dir_for(name_prefix)
        manual_index = parse_manual_cases(manual_dir)
        self.chapters = scan_chapters(manual_index, model=name_prefix,
                                      spec=load_spec_for(name_prefix))
        self.case_index = {c.key: c for ch in self.chapters for c in ch.cases}
        if self.chapters and (self.current_chapter is None
                              or self.current_chapter.id not in {c.id for c in self.chapters}):
            self.current_chapter = next(
                (ch for ch in self.chapters if ch.cases), self.chapters[0]
            )

    def _device_meta(self) -> tuple[str, str]:
        ident = self.selected_device
        for dev in config.DEVICES:
            if dev.get("identity", "").upper() == ident:
                return dev.get("name_prefix", ""), dev.get("mac", "")
        return "", ""

    def _model_of(self, identity: str) -> str:
        for dev in config.DEVICES:
            if dev.get("identity", "").strip().upper() == identity:
                return dev.get("name_prefix", "")
        return "未登记" if identity in self.online else ""

    def _models(self) -> list:
        models = []
        registered = set()
        for dev in config.DEVICES:
            name = dev.get("name_prefix", "").strip()
            ident = dev.get("identity", "").strip().upper()
            if not name or not ident or ident == "XXXX":
                continue
            registered.add(ident)
            if name not in models:
                models.append(name)
        if any(ident not in registered for ident in self.online):
            models.append("未登记")
        # 按首字母排序；「未登记」固定放最后
        models.sort(key=lambda name: (name == "未登记", name.lower()))
        return models

    def _identity_options(self, model: str) -> dict:
        options = {}
        if model == "未登记":
            registered = {d.get("identity", "").strip().upper() for d in config.DEVICES}
            for ident in self.online:
                if ident not in registered:
                    options[ident] = f"{ident}（在线）"
            return options
        for dev in config.DEVICES:
            if dev.get("name_prefix") != model:
                continue
            ident = dev.get("identity", "").strip().upper()
            if not ident or ident == "XXXX":
                continue
            options[ident] = ident + ("（在线）" if ident in self.online else "")
        return options

    def _resolve_initial_model(self) -> str:
        model = self._model_of(self.selected_device)
        if model:
            return model
        models = self._models()
        model = models[0] if models else ""
        self.selected_device = next(iter(self._identity_options(model)), "")
        return model

    # ------------------------------------------------------------ 多设备目标（05 章节）
    @staticmethod
    def _is_multi_chapter(chapter) -> bool:
        return bool(chapter) and chapter.id == "05_MultiDevice"

    def _second_candidates(self) -> list:
        """第二台设备候选 [(model, identity)]，已排除主设备。"""
        primary = (self.selected_device or "").strip().upper()
        out = []
        for dev in config.DEVICES:
            ident = (dev.get("identity") or "").strip().upper()
            model = (dev.get("name_prefix") or "").strip()
            if not ident or ident == "XXXX" or ident == primary or not model:
                continue
            out.append((model, ident))
        out.sort(key=lambda item: (item[0].lower(), item[1]))
        return out

    def _second_model_options(self) -> dict:
        models = sorted({model for model, _ in self._second_candidates()}, key=str.lower)
        return {model: model for model in models}

    def _second_identity_options(self, model: str) -> dict:
        options = {}
        for m, ident in self._second_candidates():
            if m != model:
                continue
            options[ident] = ident + ("（在线）" if ident in self.online else "")
        return options

    def _default_second_model(self, options: dict) -> str:
        """默认优先同型号，否则取第一个有候选的型号。"""
        if self.selected_model in options:
            return self.selected_model
        return next(iter(options), "")

    def _default_second_device(self, options: dict) -> str:
        """同型号内优先在线设备。"""
        for ident in options:
            if ident in self.online:
                return ident
        return next(iter(options), "")

    def _refresh_second_device(self) -> None:
        model_options = self._second_model_options()
        if self.second_model not in model_options:
            self.second_model = self._default_second_model(model_options)
        self.second_model_select.set_options(model_options)
        self.second_model_select.value = self.second_model or None
        identity_options = self._second_identity_options(self.second_model)
        if self.second_device not in identity_options:
            self.second_device = self._default_second_device(identity_options)
        self.second_identity_select.set_options(identity_options)
        self.second_identity_select.value = self.second_device or None

    def _on_second_model_change(self, event) -> None:
        self.second_model = (event.value or "").strip()
        identity_options = self._second_identity_options(self.second_model)
        if self.second_device not in identity_options:
            self.second_device = self._default_second_device(identity_options)
        self.second_identity_select.set_options(identity_options)
        self.second_identity_select.value = self.second_device or None

    def _on_second_device_change(self, event) -> None:
        self.second_device = (event.value or "").strip().upper()

    # ------------------------------------------------------------ 界面
    def _build(self) -> None:
        ui.colors(primary="#2563eb", positive="#16a34a", negative="#dc2626",
                  warning="#d97706", info="#0ea5e9")
        ui.add_head_html(
            "<style>"
            ":root{--ink:#0f172a;--muted:#64748b;--line:#e6eaf2;--bg:#f4f6fa}"
            "body{background:var(--bg) !important;color:var(--ink);"
            "font-family:-apple-system,'Segoe UI',Roboto,'Helvetica Neue',"
            "'PingFang SC','Microsoft YaHei',sans-serif;-webkit-font-smoothing:antialiased}"
            ".nicegui-content{padding:0 !important;gap:0 !important}"
            ".app-title{font-size:19px;font-weight:650;letter-spacing:.2px;color:var(--ink)}"
            ".app-subtitle{font-size:12px;color:var(--muted);font-variant-numeric:tabular-nums}"
            ".app-card{background:#fff !important;border:1px solid var(--line);"
            "border-radius:14px !important;flex-wrap:nowrap !important;"
            "box-shadow:0 1px 2px rgba(15,23,42,.04),0 6px 16px -12px rgba(15,23,42,.18) !important}"
            ".q-btn{border-radius:9px !important;text-transform:none !important;"
            "font-weight:500 !important;letter-spacing:0}"
            ".q-field--outlined .q-field__control{border-radius:9px !important}"
            ".q-badge{border-radius:6px !important;font-weight:500 !important;font-size:11px !important;"
            "min-height:20px;padding:2px 8px}"
            ".section-label{font-size:11px;font-weight:600;letter-spacing:.6px;"
            "text-transform:uppercase;color:#94a3b8}"
            ".chapter-row{border-radius:8px;transition:background .12s ease}"
            ".chapter-active{background:#eef4ff;color:#1d4ed8;box-shadow:inset 2px 0 0 #2563eb}"
            ".case-row{border-bottom:1px solid #f1f4f9;transition:background .12s ease;min-height:42px}"
            ".case-row:last-child{border-bottom:none}"
            ".case-row:hover{background:#f8fafc}"
            ".case-list{scrollbar-width:thin;scrollbar-color:#cbd5e1 transparent}"
            ".case-list::-webkit-scrollbar{width:8px}"
            ".case-list::-webkit-scrollbar-thumb{background:#cbd5e1;border-radius:4px}"
            ".case-list::-webkit-scrollbar-track{background:transparent}"
            ".case-id{font-variant-numeric:tabular-nums;font-size:11px;letter-spacing:.2px;"
            "color:var(--muted)}"
            ".app-log{background:#f8fafc;border:1px solid var(--line);border-radius:10px;padding:6px 10px}"
            ".q-log{font-family:'JetBrains Mono',Consolas,Monaco,monospace;font-size:12px;"
            "line-height:1.5;color:#334155}"
            ".nicegui-log .q-scrollarea__content{white-space:pre-wrap;overflow-wrap:break-word;word-break:break-word}"
            "</style>"
        )
        with ui.column().classes("w-full gap-4 p-5").style("height: 100vh; overflow: hidden"):
            with ui.row().classes("w-full items-center no-wrap gap-6 min-w-0"):
                with ui.column().classes("gap-0 min-w-0 overflow-hidden"):
                    self.sdk_label = ui.label("").classes("app-title")
                    self.meta_label = ui.label("").classes("app-subtitle truncate")
                with ui.row().classes("items-center gap-2 shrink-0 no-wrap"):
                    self.model_select = ui.select(
                        options=self._models(),
                        value=self.selected_model,
                        label="设备型号",
                    ).classes("w-44")
                    self.model_select.on_value_change(self._on_model_change)
                    self.identity_select = ui.select(
                        options=self._identity_options(self.selected_model),
                        value=self.selected_device,
                        label="MAC 后缀",
                    ).classes("w-32")
                    self.identity_select.on_value_change(self._on_device_change)
                    self.btn_run_all = ui.button("一键运行全部", icon="play_arrow",
                                                 on_click=self.run_all).props("unelevated color=primary")
                    self.btn_run_auto = ui.button("一键运行自动化", icon="bolt",
                                                  on_click=self.run_auto).props("outline color=primary")
                    self.btn_stop = ui.button("停止", icon="stop",
                                              on_click=self.stop_run).props("flat color=negative")
                    self.btn_stop.disable()
                    ui.button("打开报告目录", icon="folder",
                              on_click=self._open_report_dir).props("flat")
                    ui.button("重置", icon="restart_alt",
                              on_click=self.reset_results).props("flat color=negative")
            with ui.row().classes("w-full no-wrap gap-3 items-stretch") \
                    .style("flex: 1 1 0; min-height: 0"):
                # 左：章节
                with ui.card().classes("app-card w-52 shrink-0 h-full p-2 flex flex-col"):
                    ui.label("章节").classes("section-label w-full text-center px-2 pb-1 shrink-0")
                    with ui.element("div").classes("w-full grow overflow-y-auto overflow-x-hidden") \
                            .style("min-height: 0"):
                        self.chapter_box = ui.column().classes("w-full gap-1")
                # 中：用例
                with ui.card().classes("app-card grow h-full p-3 min-w-0 flex flex-col"):
                    with ui.row().classes("w-full items-center justify-between pb-2 shrink-0"):
                        with ui.row().classes("items-center gap-2 min-w-0"):
                            self.chapter_title = ui.label("").classes("text-base font-medium")
                            self.chapter_stats = ui.row().classes("items-center gap-1")
                        with ui.row().classes("items-center gap-2 shrink-0"):
                            ui.button("运行本章", icon="playlist_play",
                                      on_click=self.run_chapter).props("outline color=primary")
                            self.btn_retry = ui.button("重跑失败", icon="replay",
                                                       on_click=self.retry_failed) \
                                .props("outline color=warning") \
                                .tooltip("重跑本章中结果为 FAIL 的用例")
                            ui.button("生成报告", icon="description",
                                      on_click=self.make_report).props("flat")
                    # 仅 05 多设备同步显示：选择与主设备联合测试的第二台设备
                    with ui.row().classes("w-full items-center gap-2 pb-2 shrink-0 no-wrap") \
                            as self.multi_bar:
                        ui.icon("devices").classes("text-gray-400")
                        ui.label("第二台设备").classes("text-xs text-gray-500 shrink-0")
                        # 标签与下拉框横排：文字在前、选择框在后（不用 select 自带的浮动 label）
                        ui.label("设备型号").classes("text-xs text-gray-500 shrink-0")
                        self.second_model_select = ui.select(options={}) \
                            .props("dense outlined").classes("w-40")
                        self.second_model_select.on_value_change(self._on_second_model_change)
                        ui.label("MAC 后缀").classes("text-xs text-gray-500 shrink-0")
                        self.second_identity_select = ui.select(options={}) \
                            .props("dense outlined").classes("w-32")
                        self.second_identity_select.on_value_change(self._on_second_device_change)
                    self.multi_bar.set_visibility(False)
                    with ui.element("div").classes("case-list w-full grow overflow-y-auto overflow-x-hidden") \
                            .style("min-height: 0"):
                        self.case_box = ui.column().classes("w-full gap-0")
                # 右：日志
                with ui.card().classes("app-card w-1/4 shrink-0 h-full p-3"):
                    with ui.row().classes("w-full items-center justify-between"):
                        self.log_title = ui.label("运行日志").classes("text-sm font-medium")
                        self.run_progress = ui.label("").classes("text-xs text-gray-500")
                    self.log = ui.log(max_lines=5000).classes("app-log w-full").style(
                        "height: calc(100% - 96px); min-height: 240px"
                    )
                    self.prompt_card = ui.card().classes("w-full p-2 bg-amber-50").style("display:none")
                    with self.prompt_card:
                        self.prompt_label = ui.label("").classes("text-xs") \
                            .style("white-space: pre-line; word-break: break-word")
                        ui.button("确认继续", icon="check", on_click=self.send_enter) \
                            .props("unelevated color=primary dense")
                    self.report_box = ui.column().classes("w-full gap-1")

        self._refresh_subtitle()
        self._refresh_sdk_label()
        self.render_chapters()
        self.render_cases()

    # ------------------------------------------------------------ 渲染
    def _refresh_subtitle(self) -> None:
        name_prefix, mac = self._device_meta()
        parts = [f"型号 {name_prefix or '未知'}"]
        if mac:
            parts.append(f"MAC {mac}")
        self.meta_label.text = "  |  ".join(parts)

    def _refresh_sdk_label(self) -> None:
        if not self.sdk_version:
            self.sdk_version = _sdk_version()
            self.ble_backend = _ble_backend_name()
        self.sdk_label.text = f"SDK {self.sdk_version}" if self.sdk_version else "SDK —"

    def render_chapters(self) -> None:
        self.chapter_box.clear()
        with self.chapter_box:
            for chapter in self.chapters:
                done = sum(1 for c in chapter.cases if self.store.get_result(c.key))
                active = self.current_chapter and chapter.id == self.current_chapter.id
                cls = ("chapter-row w-full items-center justify-between gap-2 px-2.5 py-2 "
                       "cursor-pointer select-none "
                       + ("chapter-active" if active else "hover:bg-gray-100"))
                row = ui.row().classes(cls)
                with row:
                    ui.label(chapter.title).classes(
                        "text-[13px] truncate " + ("font-medium" if active else "")
                    )
                    ui.label(f"{done}/{len(chapter.cases)}").classes(
                        "text-[11px] text-gray-400 tabular-nums shrink-0"
                    )
                row.on("click", lambda _e, ch=chapter: self.select_chapter(ch))

    def render_cases(self) -> None:
        self._status_slots = {}
        self._evidence_slots = {}
        self.case_box.clear()
        chapter = self.current_chapter
        if not chapter:
            return
        is_multi = self._is_multi_chapter(chapter) or any(
            self._needs_multi_targets(c) for c in chapter.cases
        )
        self.multi_bar.set_visibility(is_multi)
        if is_multi:
            self._refresh_second_device()
        total = len(chapter.cases)
        cases = chapter.cases
        self.chapter_title.text = f"{chapter.title} · {total} 条"
        self._render_stats(chapter)
        with self.case_box:
            for case in cases:
                rec = self.store.get_result(case.key) or {}
                status = rec.get("status", "")
                row = ui.row().classes(
                    "case-row w-full items-center gap-3 px-2 no-wrap"
                )
                with row:
                    ui.label(case.case_id).classes("case-id font-mono text-[12px] w-28 shrink-0")
                    ui.label(case.title).classes("text-sm grow truncate")
                    if case.auto_type == "manual":
                        ui.button(icon="tune") \
                            .props("flat dense outline size=sm") \
                            .classes("shrink-0") \
                            .tooltip("查看脚本说明 / 修改运行参数") \
                            .on("click.stop", lambda _e=None, c=case: self._open_detail(c))
                    evidence_slot = ui.element("div").classes("shrink-0")
                    self._evidence_slots[case.key] = evidence_slot
                    with evidence_slot:
                        self._evidence_link(case, rec)
                    ui.badge(AUTO_TYPE_LABEL.get(case.auto_type, case.auto_type)).props("outline") \
                        .classes("shrink-0 w-16 flex items-center justify-center")
                    status_slot = ui.element("div").classes("shrink-0")
                    self._status_slots[case.key] = status_slot
                    with status_slot:
                        self._status_badge(case, status)

    def _status_of(self, case) -> str:
        """用例结果状态；未运行返回 NONE，便于筛选与统计。"""
        status = (self.store.get_result(case.key) or {}).get("status", "")
        return status or "NONE"

    def _render_stats(self, chapter) -> None:
        """章节标题后的 PASS/FAIL/SKIP/未运行 汇总。"""
        self.chapter_stats.clear()
        counts = {"PASS": 0, "FAIL": 0, "SKIP": 0, "NONE": 0}
        for case in chapter.cases:
            status = self._status_of(case)
            counts[status if status in counts else "NONE"] += 1
        with self.chapter_stats:
            for key, text, color in (("PASS", "通过", "positive"), ("FAIL", "失败", "negative"),
                                     ("SKIP", "跳过", "warning"), ("NONE", "未运行", "grey")):
                if not counts[key]:
                    continue
                ui.badge(f"{text} {counts[key]}", color=color) \
                    .props("outline") \
                    .classes("text-[11px]")

    def retry_failed(self) -> None:
        """重跑当前章节中结果为 FAIL 的用例。"""
        chapter = self.current_chapter
        if not chapter:
            return
        failed = [c for c in chapter.cases if self._status_of(c) == "FAIL"]
        if not failed:
            ui.notify("本章没有失败用例", type="info")
            return
        self.run_cases(failed)

    def _status_badge(self, case, status: str) -> None:
        """渲染单条用例的状态徽章（未运行=运行 / 运行中=静态 / 结果=重跑+手动标记）。"""
        running = self.current_case is not None and self.current_case.key == case.key
        if running:
            ui.button("运行中") \
                .props("unelevated dense size=sm color=primary") \
                .classes("shrink-0 w-16") \
                .disable()
        elif status == "":
            ui.button("未运行") \
                .props("unelevated dense size=sm color=grey") \
                .classes("shrink-0 w-16") \
                .on("click.stop", lambda _e=None, c=case: self._run_single(c))
        else:
            status_label = STATUS_LABEL.get(status, "未运行")
            status_color = STATUS_COLOR.get(status, "grey")
            with ui.button(status_label) \
                    .props(f"unelevated dense size=sm color={status_color}") \
                    .classes("shrink-0 w-16") \
                    .on("click.stop", lambda _e=None: None):
                with ui.menu():
                    ui.menu_item("重跑", on_click=lambda _e=None, c=case:
                                 self._run_single(c))
                    ui.separator()
                    for value, text in (("PASS", "通过"), ("FAIL", "失败"),
                                        ("SKIP", "跳过"), ("", "未运行")):
                        ui.menu_item(text, on_click=lambda _e=None, c=case, v=value:
                                     self._set_manual_status(c, v))

    def _evidence_link(self, case, rec: dict) -> None:
        """用例行的「证据」下载链接；没有证据包时不渲染。"""
        evidence = rec.get("evidence") or ""
        if not evidence:
            return
        ui.link("证据", f"/evidence/{Path(evidence).name}") \
            .props("download") \
            .classes("text-xs shrink-0") \
            .tooltip(evidence) \
            .on("click.stop", lambda _e=None: None)

    def _refresh_case_evidence(self, case) -> None:
        """只重建单条用例的「证据」链接，避免整表重建导致滚动条回顶。"""
        slot = self._evidence_slots.get(case.key)
        if slot is None:
            return
        rec = self.store.get_result(case.key) or {}
        slot.clear()
        with slot:
            self._evidence_link(case, rec)

    def _refresh_case_badge(self, case) -> None:
        """只重建单条用例的状态徽章与证据链接，不重建整表，避免滚动条回顶。"""
        self._refresh_case_evidence(case)
        slot = self._status_slots.get(case.key)
        if slot is None:
            return
        status = (self.store.get_result(case.key) or {}).get("status", "")
        slot.clear()
        with slot:
            self._status_badge(case, status)

    def _set_manual_status(self, case, status) -> None:
        """手工标记用例状态（PASS/FAIL/SKIP/未运行），并纳入本轮报告。"""
        self.store.set_status(case.key, status, device=self.selected_device)
        self.session_results[case.key] = self.store.get_result(case.key)
        self.render_chapters()
        self._refresh_case_badge(case)
        if self.current_chapter is not None:
            self._render_stats(self.current_chapter)

    def _run_single(self, case) -> None:
        """单条运行（点「未运行」按钮或菜单「重跑」）；有必填参数的先弹详情填参。"""
        if any(p.get("required") for p in case.params):
            self._open_detail(case)
            return
        self.run_cases([case])

    def _param_input(self, param: dict):
        """按参数 schema 生成输入控件（choice/int/float/list/str/bool）。"""
        label = param.get("label") or param["key"]
        default = param.get("default", "")
        kind = param.get("kind", "str")
        if kind == "choice":
            choices = param.get("choices") or []
            options = {value: text for value, text in choices}
            value = default if default in options else next(iter(options), None)
            return ui.select(options=options, value=value, label=label).classes("w-64")
        if kind == "int":
            return ui.number(label=label, value=default, precision=0, step=1).classes("w-64")
        if kind == "float":
            return ui.number(label=label, value=default).classes("w-64")
        if kind == "bool":
            return ui.switch(label, value=bool(default))
        if kind == "list":
            text = ", ".join(str(v) for v in default) if isinstance(default, (list, tuple)) else str(default)
            return ui.input(label=label, value=text).classes("w-64")
        return ui.input(label=label, value=str(default)).classes("w-64")

    def _open_detail(self, case) -> None:
        """用例详情：脚本完整说明 + 可调参数表单 + 运行。"""
        rel_path = case.path.relative_to(AUTOMATION_DIR).as_posix()
        dialog = ui.dialog()
        widgets: dict = {}
        with dialog, ui.card().classes("app-card w-[720px] max-w-full gap-2 p-4"):
            with ui.row().classes("w-full items-center justify-between no-wrap"):
                ui.label(case.title).classes("text-base font-medium")
                ui.label(rel_path).classes("text-xs text-gray-400 font-mono truncate")
            with ui.row().classes("items-center gap-2 shrink-0"):
                ui.badge(case.case_id).props("outline")
                ui.badge(AUTO_TYPE_LABEL.get(case.auto_type, case.auto_type)).props("outline")
            with ui.scroll_area().classes("w-full").style("max-height: 58vh"):
                ui.html(
                    '<pre style="white-space:pre-wrap;overflow-wrap:break-word;margin:0;'
                    'font-size:12px;line-height:1.55;font-family:Consolas,Monaco,monospace">'
                    f'{html.escape(case.doc or "（该脚本没有说明）")}</pre>'
                )
                if case.params:
                    ui.separator().classes("my-2")
                    ui.label("运行参数").classes("text-sm font-medium")
                    ui.label("留空则用脚本默认值；必选项未选时无法运行。").classes(
                        "text-xs text-gray-500 pb-1"
                    )
                    for param in case.params:
                        widgets[param["key"]] = self._param_input(param)
            with ui.row().classes("w-full justify-end gap-2 shrink-0"):
                def do_run() -> None:
                    values = {}
                    for param in case.params:
                        widget = widgets[param["key"]]
                        value = widget.value
                        if param.get("required") and (value is None or str(value).strip() == ""):
                            ui.notify(f"请先选择「{param.get('label') or param['key']}」", type="warning")
                            return
                        kind = param.get("kind", "str")
                        try:
                            if kind == "int" and str(value).strip() != "":
                                value = int(float(value))
                            elif kind == "float" and str(value).strip() != "":
                                value = float(value)
                        except (TypeError, ValueError):
                            ui.notify(f"「{param.get('label') or param['key']}」不是有效数字", type="warning")
                            return
                        values[param["key"]] = value
                    self.pending_params[case.key] = values
                    dialog.close()
                    self.run_cases([case])

                ui.button("运行", icon="play_arrow", on_click=do_run) \
                    .props("unelevated color=primary")
                ui.button("取消", on_click=dialog.close).props("flat")
        dialog.open()

    # ------------------------------------------------------------ 事件
    def select_chapter(self, chapter) -> None:
        self.current_chapter = chapter
        self.render_chapters()
        self.render_cases()

    def _on_device_change(self, event) -> None:
        self._apply_device((event.value or "").strip().upper())

    def _on_model_change(self, event) -> None:
        self.selected_model = event.value or ""
        options = self._identity_options(self.selected_model)
        self.identity_select.set_options(options)
        identity = self.selected_device if self.selected_device in options else next(iter(options), "")
        self.identity_select.value = identity
        self._apply_device(identity)

    def _apply_device(self, identity: str) -> None:
        self.selected_device = identity
        self._reload_catalog()
        self.render_chapters()
        self.render_cases()
        self._refresh_subtitle()

    # ------------------------------------------------------------ 运行
    def run_chapter(self) -> None:
        if not self.current_chapter:
            return
        need_keys = {c.key for c in self.current_chapter.cases
                     if any(p.get("required") for p in c.params)}
        cases = [c for c in self.current_chapter.cases if c.key not in need_keys]
        if need_keys:
            ui.notify(f"{len(need_keys)} 条需要先选参数，请点用例在详情里单独运行", type="info")
        self.run_cases(cases)

    def run_all(self) -> None:
        self.run_cases([c for ch in self.chapters for c in ch.cases
                        if c.auto_type != "manual"])

    def run_auto(self) -> None:
        """只运行全自动（auto）用例，跳过 semi-auto / manual。"""
        self.run_cases([c for ch in self.chapters for c in ch.cases
                        if c.auto_type == "auto"])

    def run_cases(self, cases: list) -> None:
        if self.active_runner is not None:
            ui.notify("已有用例在运行，请先停止或等待完成", type="warning")
            return
        if not cases:
            ui.notify("没有可运行的用例", type="warning")
            return
        # 未选第二台设备时，跳过 05 多设备同步（避免拿全部登记设备盲连导致整章失败）
        multi_cases = [c for c in cases if self._needs_multi_targets(c)]
        if multi_cases and len(self._multi_target_list()) < 2:
            skip_ids = {id(c) for c in multi_cases}
            cases = [c for c in cases if id(c) not in skip_ids]
            ui.notify(f"未选择第二台设备，已跳过 {len(multi_cases)} 条多设备用例",
                      type="warning", timeout=6000)
            if not cases:
                return
        # 每次开跑都重读 SDK 版本与后端：dongle 插拔/系统蓝牙切换后缓存值会过期，
        # 写进证据包 env.txt 就会与本次 SDK 日志不一致
        self.sdk_version = _sdk_version() or self.sdk_version
        self.ble_backend = _ble_backend_name() or self.ble_backend
        self._refresh_subtitle()
        self.run_queue = list(cases)
        self.run_total = len(self.run_queue)
        self.run_done = 0
        self.batch_started = time.time()
        self.last_report = None
        self.report_box.clear()
        self.log.clear()
        self.btn_run_all.disable()
        self.btn_run_auto.disable()
        self.btn_retry.disable()
        self.btn_stop.enable()
        # 启动用例前（设备仍在广播窗口期）后台先读一次固件并缓存；
        # 否则用例跑完后设备已断开、不广播，出报告时再扫就扫不到固件。
        if self.selected_device not in self.firmware_cache:
            self._awaiting_start = True
            self._firmware_priming = True
            self.run_progress.text = "读取设备固件…"
            threading.Thread(target=self._prime_firmware, daemon=True).start()
        else:
            self._start_next()

    def _needs_multi_targets(self, case) -> bool:
        """多设备用例（05 章节，或依赖 multi_common / scan_and_match_all 的脚本）才注入联合目标名单。"""
        try:
            rel = case.path.relative_to(AUTOMATION_DIR).as_posix()
        except ValueError:
            rel = str(case.path)
        if "05_MultiDevice" in rel:
            return True
        try:
            text = case.path.read_text(encoding="utf-8")
        except OSError:
            return False
        return "multi_common" in text or "scan_and_match_all" in text

    def _multi_target_list(self) -> list[str]:
        """05 多设备同步：只联合「主设备 + 页面所选第二台设备」，不再带上全部登记设备。"""
        primary = (self.selected_device or "").strip().upper()
        second = (self.second_device or "").strip().upper()
        targets = [primary] if primary else []
        if second and second != primary:
            targets.append(second)
        return targets

    def _start_next(self) -> None:
        if not self.run_queue:
            self._finish_batch()
            return
        case = self.run_queue.pop(0)
        self.current_case = case
        self._refresh_case_badge(case)
        name_prefix, _ = self._device_meta()
        self.log_title.text = f"运行日志 · {case.case_id}"
        self.run_progress.text = f"{self.run_done}/{self.run_total}"
        params = self.pending_params.pop(case.key, None) or {}
        multi_targets = self._multi_target_list() if self._needs_multi_targets(case) else None
        runner = CaseRunner(case, self.selected_device, name_prefix or self.selected_device,
                            auto_confirm=case.auto_type == "auto", params=params,
                            multi_targets=multi_targets,
                            extra_meta={
                                "sdk_version": self.sdk_version,
                                "ble_backend": self.ble_backend,
                                "firmware": self.firmware_cache.get(self.selected_device, ""),
                            })
        self.active_runner = runner
        runner.start()

    def _drain(self) -> None:
        if self._awaiting_start:
            if not self._firmware_priming:
                self._awaiting_start = False
                self._start_next()
            return
        runner = self.active_runner
        if runner is None:
            return
        while True:
            try:
                event = runner.events.get_nowait()
            except queue.Empty:
                break
            kind = event.get("type")
            if kind == "output":
                self.log.push(event.get("line", ""))
            elif kind == "prompt":
                self._show_prompt(event.get("text", ""))
            elif kind == "finished":
                self._on_case_finished(event)

    def _show_prompt(self, text: str) -> None:
        lines = [ln.strip() for ln in (text or "").splitlines() if ln.strip()]
        self.prompt_label.text = "\n".join(lines) if lines else "脚本等待人工确认"
        self.prompt_card.style("display:block")
        self.run_progress.text = f"{self.run_done}/{self.run_total} · 等待确认"

    def send_enter(self) -> None:
        if self.active_runner:
            self.active_runner.send_enter()
        self.prompt_card.style("display:none")
        self.run_progress.text = f"{self.run_done}/{self.run_total}"

    def _on_case_finished(self, event: dict) -> None:
        case = self.current_case
        self.active_runner = None
        self.current_case = None
        self.prompt_card.style("display:none")
        if case is None:
            return
        record = self.store.set_result(
            case.key,
            event.get("status", ""),
            device=self.selected_device,
            duration=event.get("duration", 0.0),
            note=event.get("note", ""),
            log_path=event.get("log_path", ""),
            evidence=event.get("evidence", ""),
            ble_backend=event.get("ble_backend", ""),
        )
        self.session_results[case.key] = record
        if record.get("evidence"):
            self.log.push(f"[evidence] 证据包已生成: {record['evidence']}（用例行点「证据」下载）")
        self.run_done += 1
        self.run_progress.text = f"{self.run_done}/{self.run_total}"
        self.log_title.text = f"运行日志 · {case.case_id}（{STATUS_LABEL.get(event.get('status'), '')}）"
        self.render_chapters()
        self._refresh_case_badge(case)
        if self.current_chapter is not None:
            self._render_stats(self.current_chapter)
        if self.run_queue:
            self._start_next()
        else:
            self._finish_batch()

    def stop_run(self) -> None:
        self.run_queue = []
        if self._awaiting_start:
            # 还在后台读固件、尚未启动用例：取消等待并恢复正常按钮状态
            self._awaiting_start = False
            self._finish_batch()
            return
        if self.active_runner:
            self.active_runner.stop()
        self.btn_stop.disable()

    def reset_results(self) -> None:
        """清空当前型号全部用例结果、日志和上次报告链接，开始新一轮。"""
        if self.active_runner is not None:
            ui.notify("用例正在运行，请先停止或等待完成再重置", type="warning")
            return
        removed = self.store.clear_results(list(self.case_index))
        self.session_results.clear()
        self.last_report = None
        self.report_box.clear()
        self.log.clear()
        self.render_chapters()
        self.render_cases()
        ui.notify(f"已重置当前型号结果（{removed} 条）", type="positive", timeout=4000)

    def _finish_batch(self) -> None:
        self.btn_run_all.enable()
        self.btn_run_auto.enable()
        self.btn_retry.enable()
        self.btn_stop.disable()
        elapsed = time.time() - self.batch_started if self.batch_started else 0
        ui.notify(f"执行完成：{self.run_done}/{self.run_total} 条，耗时 {elapsed:.0f}s",
                  type="positive", timeout=6000)

    # ------------------------------------------------------------ 报告
    async def make_report(self):
        """导出所有已保存的用例结果（含刷新前的结果），不限于本轮内存统计。"""
        results = {
            key: rec for key, rec in self.store.data["cases"].items()
            if key in self.case_index and rec.get("status")
        }
        # 合并本轮内存结果，保证刚跑完、尚未落盘时序的用例也能进报告
        results.update({
            key: rec for key, rec in self.session_results.items()
            if key in self.case_index and rec.get("status")
        })
        if not results:
            ui.notify("还没有任何用例结果，请先运行用例再生成报告", type="warning")
            return None
        name_prefix, mac = self._device_meta()
        model = name_prefix or self.selected_device or "device"
        firmware = ""
        if self.active_runner is None:
            if self.selected_device not in self.firmware_cache:
                ui.notify("正在读取设备固件…", type="info", timeout=1500)
            firmware = await run.io_bound(self._read_firmware)
            if not firmware and self.selected_device not in self.firmware_cache:
                ui.notify("未能读取设备固件（设备可能不在线），报告中固件显示为 —",
                          type="warning", timeout=4000)
        try:
            path = generate_report(
                model=model,
                device_label=self.selected_device,
                device_mac=mac,
                sdk_version=self.sdk_version,
                chapters=self.chapters,
                results=results,
                firmware=firmware,
                ble_backend=_ble_backend_name(),
            )
        except Exception as exc:
            ui.notify(f"报告生成失败：{exc}", type="negative")
            return None
        self.session_results.clear()
        self.last_report = path
        self.store.add_run(model, self.selected_device, len(results), str(path))
        self.report_box.clear()
        with self.report_box:
            ui.link(f"查看报告 · {path.name}", f"/reports/{path.name}", new_tab=True) \
                .classes("text-xs")
        self.log.push(f"报告已生成：{path}")
        return path

    def _prime_firmware(self) -> None:
        """后台线程预读固件并写缓存，读完置位，由 _drain 恢复启动用例。"""
        try:
            self._read_firmware()
        except Exception:
            pass
        self._firmware_priming = False

    def _read_firmware(self) -> str:
        """短连接目标设备读取固件/硬件版本，失败返回空串（报告显示 —）。"""
        ident = self.selected_device
        if ident in self.firmware_cache:
            return self.firmware_cache[ident]
        name_prefix, mac = self._device_meta()
        sensor = None
        try:
            from sensor import DeviceStateEx, SensorControllerInstance
            ctrl = SensorControllerInstance
            if not ctrl.isEnable:
                return ""
            target = None
            for dev in (ctrl.scan(config.SCAN_TIMEOUT_MS) or []):
                addr = str(getattr(dev, "Address", "") or "").upper()
                name = str(getattr(dev, "Name", "") or "")
                dev_ident = ""
                if "(" in name and ")" in name:
                    dev_ident = name[name.rfind("(") + 1:name.rfind(")")].strip().upper()
                if (mac and addr == mac.upper()) or dev_ident == ident:
                    target = dev
                    break
            if target is None:
                return ""
            sensor = ctrl.requireSensor(target)
            if sensor is None:
                return ""
            sensor.connect()
            deadline = time.time() + 15
            while time.time() < deadline and sensor.deviceState != DeviceStateEx.Ready:
                time.sleep(0.2)
            if sensor.deviceState != DeviceStateEx.Ready:
                return ""
            sensor.init(config.PACKAGE_SAMPLE_COUNT, config.POWER_REFRESH_INTERVAL_MS)
            # getDeviceInfo() 是「裸读缓存」，不主动向设备请求，常只拿到型号、固件仍为空；
            # 必须先主动 fetchDeviceInfo，失败再回退 getDeviceInfo，避免「设备在线却读不到固件」。
            info = None
            try:
                info = sensor.fetchDeviceInfo(3000)
            except Exception:
                info = None
            if info is None:
                info = sensor.getDeviceInfo()
            if info is None:
                return ""
            fw = str(getattr(info, "FirmwareVersion", "") or "")
            hw = str(getattr(info, "HardwareVersion", "") or "")
            if not fw:
                return ""
            text = f"{fw}（Hardware {hw}）" if hw else fw
            self.firmware_cache[ident] = text
            return text
        except Exception:
            return ""
        finally:
            if sensor is not None:
                try:
                    sensor.disconnect()
                except Exception:
                    pass

    def _open_report_dir(self) -> None:
        _open_folder(REPORT_DIR)


def _focus_folder_window(name: str, timeout: float = 3.0) -> None:
    """Windows：把标题包含 name 的资源管理器窗口提到最前（网页点击后 Explorer 常被挡在后面）。"""
    if sys.platform != "win32":
        return
    import ctypes
    from ctypes import wintypes

    user32 = ctypes.windll.user32
    user32.AllowSetForegroundWindow(-1)  # ASFW_ANY：允许本进程抢前台

    def _find() -> int:
        found = []

        @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
        def _cb(hwnd, _lparam):
            cls = ctypes.create_unicode_buffer(256)
            user32.GetClassNameW(hwnd, cls, 256)
            if cls.value != "CabinetWClass":
                return True
            title = ctypes.create_unicode_buffer(512)
            user32.GetWindowTextW(hwnd, title, 512)
            if name.lower() in title.value.lower():
                found.append(hwnd)
                return False
            return True

        user32.EnumWindows(_cb, 0)
        return found[0] if found else 0

    deadline = time.time() + timeout
    hwnd = 0
    while time.time() < deadline:
        hwnd = _find()
        if hwnd:
            break
        time.sleep(0.15)
    if not hwnd:
        return
    user32.ShowWindow(hwnd, 9 if user32.IsIconic(hwnd) else 5)  # SW_RESTORE / SW_SHOW
    # 先置顶再取消置顶，保证盖在浏览器之上
    SWP_NOMOVE, SWP_NOSIZE = 0x0002, 0x0001
    user32.SetWindowPos(hwnd, -1, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE)  # HWND_TOPMOST
    user32.SetWindowPos(hwnd, -2, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE)  # HWND_NOTOPMOST
    # 浏览器持有前台锁时直接 SetForegroundWindow 会失败，先模拟一次 Alt 释放锁
    VK_MENU, KEYUP = 0x12, 0x0002
    user32.keybd_event(VK_MENU, 0, 0, 0)
    user32.keybd_event(VK_MENU, 0, KEYUP, 0)
    user32.SetForegroundWindow(hwnd)


def _open_folder(path: Path) -> None:
    """打开文件夹；Windows 上把 Explorer 窗口提到最前。"""
    import subprocess

    path.mkdir(parents=True, exist_ok=True)
    if sys.platform == "win32":
        subprocess.Popen(["explorer", str(path)])
        _focus_folder_window(path.name)
        return
    subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", str(path)])


@ui.page("/")
def index() -> None:
    Dashboard()


if __name__ in {"__main__", "__mp_main__"}:
    _port = _choose_port()
    logging.getLogger("dashboard").info(
        "启动 Dashboard: pid=%s port=%s frozen=%s 输出目录=%s", _PID, _port, FROZEN, OUTPUT_ROOT)
    try:
        ui.run(title="Sensor SDK 测试台", port=_port, reload=False, show=True,
               favicon="🧪", log_config=None)
    except KeyboardInterrupt:
        logging.getLogger("dashboard").info("收到 Ctrl+C，停止服务")
    except BaseException:  # noqa: BLE001
        logging.getLogger("dashboard").exception("Dashboard 异常退出")
        raise
