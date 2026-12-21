# -*- coding: utf-8 -*-
"""单个用例脚本的执行器：子进程 + 实时输出 + 人工确认 + 结果解析。

设计要点
  - 每个用例是独立脚本，天然适合 subprocess 隔离，跑崩了不影响界面进程。
  - 脚本里的 input() 会阻塞且不换行，这里用「长时间无新字符」判定为等待人工确认，
    由界面上的「确认继续」按钮往 stdin 写回车。
  - 结果优先取脚本最后的「结论: PASS/FAIL/SKIP」；无结论时按「有 [FAIL] 行 → FAIL、
    主动停止 → STOPPED、退出码」兜底；多设备用例设备不足时按 [SKIP] 行改判为跳过。
"""

from __future__ import annotations

import json
import logging
import os
import platform
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import zipfile
from datetime import datetime
from pathlib import Path
from typing import Optional

from catalog import AUTOMATION_DIR, CaseInfo
from runtime import EVIDENCE_DIR, LOG_DIR
from state import record_result

_CONCLUSION = re.compile(r"结论[：:]\s*(PASS|FAIL|SKIP)", re.I)
_FAIL_LINE = re.compile(r"^\s*\[FAIL\]\s*(.+)$")
# 设备数量不足的跳过标记（多设备用例在设备不够时会打印这类行）
_SKIP_DEVICE_LINE = re.compile(r"^\s*\[SKIP\]\s*(?:需要\s*\d+\s*台设备|设备数量检查)")
# 执行期跳过行（零到多缩进均可）；跳过原因取第一条，去掉 [SKIP]/[跳过] 前缀后作为报告备注
_SKIP_LINE = re.compile(r"^\s*\[(?:SKIP|跳过)\]\s*(.+)$")
# 人工操作提示前缀（脚本里 input(">>> [人工操作] ...") 的固定开头，用于内容识别等待确认）
_PROMPT_MARKER = ">>> [人工操作]"
# 失败证据收集：只收日志/数据类文件，且跳过超大文件（避免 zip 卡死或撑爆磁盘）
_EVIDENCE_EXTS = (".bin", ".log", ".txt", ".csv")
_EVIDENCE_MAX_FILE = 200 * 1024 * 1024


def _skip_reason_fallback(lines: list[str]) -> str:
    """没有 [SKIP]/[跳过] 行时的兜底原因：取「[结论] 不适用」及其说明，或含「不适用/跳过」的行。"""
    for i, line in enumerate(lines):
        s = line.strip()
        if s.startswith("[结论]") and "不适用" in s:
            for nxt in lines[i + 1:]:
                t = nxt.strip()
                if t.startswith("- 说明"):
                    return t.split("：", 1)[-1].strip()[:120]
            return s[len("[结论]"):].strip()[:120]
    for line in lines:
        s = line.strip()
        if "不适用" in s or "跳过" in s:
            return s.lstrip("- ").strip()[:120]
    return ""


def _decide_status(lines: list[str], code: int, stop_requested: bool) -> tuple[str, str]:
    """根据脚本输出与退出码判定用例状态，返回 (status, note)。

    规则：
      - 优先取最后一条「结论: PASS/FAIL/SKIP」；
      - 没有结论时：存在 [FAIL] 行 -> FAIL（脚本中途 return，如未匹配到设备，
        不能用退出码 0 判通过）；主动停止 -> STOPPED；退出码 0 -> PASS，否则 FAIL；
      - 多设备用例设备不足时脚本常仍打印「结论: PASS」，按 [SKIP] 行改判为 SKIP。
    """
    joined = "\n".join(lines)
    m = None
    for match in _CONCLUSION.finditer(joined):
        m = match
    fail_lines = [line for line in lines if _FAIL_LINE.match(line)]
    if m:
        status = m.group(1).upper()
    elif stop_requested:
        status = "STOPPED"
    elif fail_lines:
        status = "FAIL"
    elif code == 0:
        status = "PASS"
    else:
        status = "FAIL"

    note = ""
    if fail_lines:
        note = _FAIL_LINE.match(fail_lines[0]).group(1).strip()[:120]

    if status == "PASS":
        for line in lines:
            if _SKIP_DEVICE_LINE.match(line):
                status = "SKIP"
                note = note or _SKIP_LINE.match(line.strip()).group(1)[:120]
                break

    # 跳过用例：备注改用脚本打印的跳过原因（去掉 [SKIP]/[跳过] 前缀），便于报告直接看原因
    if status == "SKIP":
        for line in lines:
            sm = _SKIP_LINE.match(line)
            if sm:
                note = sm.group(1).strip()[:120]
                break
        if not note:
            note = _skip_reason_fallback(lines)

    if not note and code != 0 and status != "PASS":
        for line in reversed(lines):
            if "Error" in line or "Traceback" in line or "异常" in line:
                note = line.strip()[:120]
                break
    return status, note


class CaseRunner:
    """在后台线程里跑一个用例脚本，事件通过 self.events 队列抛出。"""

    def __init__(self, case: CaseInfo, device_identity: str, device_label: str = "",
                 auto_confirm: bool = False, params: Optional[dict] = None,
                 multi_targets: Optional[list] = None,
                 extra_meta: Optional[dict] = None):
        self.case = case
        self.device_identity = device_identity
        self.device_label = device_label or device_identity
        self.auto_confirm = auto_confirm
        self.params = dict(params or {})
        # 多设备用例的目标名单（逗号注入 SYNC_TARGET_IDENTITY）；None 表示只用所选设备
        self.multi_targets = [t for t in (multi_targets or []) if t]
        # 写进证据包 env.txt 的环境信息（SDK 版本 / BLE 后端 / 固件等）
        self.extra_meta = dict(extra_meta or {})
        self.events: "queue.Queue[dict]" = queue.Queue()

        self._proc: Optional[subprocess.Popen] = None
        self._done = threading.Event()
        self._stop_requested = False
        self._buf = ""
        self._buf_lock = threading.Lock()
        self._last_activity = time.time()
        self._prompt_sent = False
        self._log_lines: list[str] = []
        self._started_at = 0.0
        self._log_path = ""
        # 本用例的 SDK 日志落盘目录；FAIL/ERROR 时打包成 zip
        self._evidence_dir: Optional[Path] = None
        self._evidence_zip = ""

    # ---------------------------------------------------------------- 对外
    def start(self) -> None:
        self._started_at = time.time()
        threading.Thread(target=self._run, daemon=True).start()

    def send_enter(self) -> None:
        proc = self._proc
        if proc and proc.stdin and not proc.stdin.closed:
            try:
                proc.stdin.write("\n")
                proc.stdin.flush()
            except (OSError, ValueError):
                pass
            with self._buf_lock:
                self._prompt_sent = False
                self._buf = ""
                self._last_activity = time.time()

    def stop(self) -> None:
        """结束用例：杀整棵进程树，并在超时后强制收尾，保证界面不会一直卡在运行中。"""
        self._stop_requested = True
        proc = self._proc
        if proc and proc.poll() is None:
            self._kill_tree(proc)
        if not self._done.is_set():
            threading.Thread(target=self._force_finish, daemon=True).start()

    def _force_finish(self, timeout: float = 5.0) -> None:
        if self._done.wait(timeout):
            return
        proc = self._proc
        if proc and proc.poll() is None:
            self._kill_tree(proc)
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
        self._finish("STOPPED", note="停止超时，已强制结束")

    @staticmethod
    def _kill_tree(proc: subprocess.Popen) -> None:
        """Windows 下用 taskkill /T 连同子进程一起结束，避免子进程占着管道导致读不到 EOF。"""
        if os.name == "nt":
            try:
                subprocess.run(
                    ["taskkill", "/F", "/T", "/PID", str(proc.pid)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    creationflags=subprocess.CREATE_NO_WINDOW,
                )
                return
            except (OSError, ValueError):
                pass
        try:
            proc.terminate()
        except OSError:
            pass

    @property
    def running(self) -> bool:
        return not self._done.is_set()

    @property
    def log_lines(self) -> list[str]:
        return list(self._log_lines)

    # ---------------------------------------------------------------- 内部
    def _run(self) -> None:
        env = os.environ.copy()
        # 多设备用例注入完整目标名单；普通用例只传网页所选设备
        if self.multi_targets:
            env["SYNC_TARGET_IDENTITY"] = ",".join(self.multi_targets)
        else:
            env["SYNC_TARGET_IDENTITY"] = self.device_identity
        env["PYTHONUNBUFFERED"] = "1"
        env["PYTHONIOENCODING"] = "utf-8"
        # UTF-8 模式：让用例进程里 subprocess 的默认解码也走 UTF-8，
        # 避免子进程写 UTF-8、父进程按系统 GBK 解码而抛 UnicodeDecodeError
        env["PYTHONUTF8"] = "1"
        # 失败证据：每个用例一个独立日志目录，脚本 import common 时即把 SDK 日志指过去，
        # 保证 scan/connect 等早期日志也在证据里；PASS 用例结束后目录会被清掉。
        self._evidence_dir = self._make_evidence_dir()
        if self._evidence_dir is not None:
            env["SYNC_LOG_DIR"] = str(self._evidence_dir)
        # 详情面板填写的可调参数 -> SYNC_<常量名>，脚本用 common.env_* 读取
        for key, value in self.params.items():
            if value is None:
                continue
            if isinstance(value, (list, tuple)):
                value = json.dumps(list(value), ensure_ascii=False)
            env[f"SYNC_{key}"] = str(value)

        shown_params = ", ".join(f"{k}={v}" for k, v in self.params.items())
        self._emit("output", line=(
            f"$ {self.case.path.name}  (设备 {self.device_label})"
            + (f"  参数: {shown_params}" if shown_params else "")
        ))
        if self.multi_targets:
            self._emit("output", line=f"[多设备] 目标名单: {', '.join(self.multi_targets)}")
        try:
            self._proc = subprocess.Popen(
                self._command(),
                cwd=str(AUTOMATION_DIR),
                env=env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
            )
        except OSError as exc:
            self._finish("ERROR", note=f"启动失败: {exc}")
            return

        watchdog = threading.Thread(target=self._watch_idle, daemon=True)
        watchdog.start()

        try:
            while True:
                ch = self._proc.stdout.read(1)
                if ch == "":
                    break
                self._feed(ch)
        except (OSError, ValueError):
            pass

        with self._buf_lock:
            tail = self._buf.strip()
            self._buf = ""
        if tail:
            self._emit("output", line=tail)
            if _PROMPT_MARKER in tail:
                self._maybe_prompt(tail)

        code = self._proc.wait()
        self._finish_from_output(code)

    def _command(self) -> list:
        """启动命令：源码模式直接跑脚本；单文件 exe 模式自调用 --run-script。"""
        if getattr(sys, "frozen", False):
            rel = self.case.path.relative_to(AUTOMATION_DIR).as_posix()
            return [sys.executable, "--run-script", rel]
        return [sys.executable, "-u", str(self.case.path)]

    def _watch_idle(self) -> None:
        while not self._done.is_set():
            time.sleep(0.1)
            with self._buf_lock:
                pending = self._buf.strip()
                idle = time.time() - self._last_activity
                already = self._prompt_sent
            # 人工提示优先按内容识别（input() 的提示无换行），只需极短停顿让提示写完整；
            # 不依赖 0.8s 空闲，避免 autoReconnect 等并发回调持续输出把提示冲掉、
            # 导致界面一直不出「确认继续」按钮（DEV-SM-008 卡死根因）。
            is_marked = pending.startswith(_PROMPT_MARKER)
            # 其它 input() 提示（如「按回车开始采集」）无统一前缀，按「非换行输出 + 较长时间空闲」
            # 兜底识别；这类提示通常没有并发回调刷屏，长空闲是可靠信号。
            if not pending or already:
                continue
            if (is_marked and idle > 0.15) or (not is_marked and idle > 1.0):
                with self._buf_lock:
                    self._prompt_sent = True
                if self.auto_confirm:
                    self._emit("output", line=f"[自动确认] {pending}")
                    self.send_enter()
                else:
                    self._emit("prompt", text=pending)

    def _feed(self, ch: str) -> None:
        """逐字符喂入子进程输出；成行后单独判断该行是否为人工确认提示。"""
        with self._buf_lock:
            self._buf += ch
            self._last_activity = time.time()
        if ch != "\n":
            return
        with self._buf_lock:
            line = self._buf.rstrip("\r\n")
            self._buf = ""
        self._emit("output", line=line)
        # input() 的提示本身没有换行，常被并发回调输出的换行连带冲成普通日志；
        # 只要该行出现提示前缀，就按人工确认处理，避免脚本永久阻塞在 input()。
        if _PROMPT_MARKER in line:
            self._maybe_prompt(line)
        else:
            with self._buf_lock:
                self._prompt_sent = False

    def _maybe_prompt(self, text: str) -> None:
        """把含提示前缀的文本转成人工确认点（自动确认模式下直接回车）。"""
        idx = text.find(_PROMPT_MARKER)
        prompt = (text[idx:] if idx >= 0 else text).strip()
        with self._buf_lock:
            if self._prompt_sent:
                return
            self._prompt_sent = True
        if self.auto_confirm:
            self._emit("output", line=f"[自动确认] {prompt}")
            self.send_enter()
        else:
            self._emit("prompt", text=prompt)

    def _emit(self, kind: str, **payload) -> None:
        if kind == "output":
            line = payload.get("line", "")
            self._log_lines.append(line)
            if len(self._log_lines) > 20000:
                del self._log_lines[:5000]
        self.events.put({"type": kind, **payload})

    def _finish_from_output(self, code: int) -> None:
        status, note = _decide_status(self._log_lines, code, self._stop_requested)
        self._finish(status, note=note, exit_code=code)

    def _finish(self, status: str, note: str = "", exit_code: Optional[int] = None) -> None:
        if self._done.is_set():
            return
        duration = time.time() - self._started_at
        self._save_log()
        evidence = self._collect_evidence(status)
        ble_backend = self._script_ble_backend()
        # 服务端直接落盘：即使浏览器页面已关闭，结果也不会丢
        try:
            record_result(
                self.case.key,
                status,
                device=self.device_identity,
                duration=duration,
                note=note,
                log_path=str(self._log_path or ""),
                evidence=evidence or "",
                ble_backend=ble_backend,
            )
        except Exception:
            logging.getLogger("dashboard").exception("写入用例结果失败: %s", self.case.key)
        self._done.set()
        self.events.put({
            "type": "finished",
            "status": status,
            "duration": duration,
            "note": note,
            "exit_code": exit_code,
            "log_path": self._log_path,
            "evidence": evidence,
            "ble_backend": ble_backend,
        })

    def _save_log(self) -> None:
        try:
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%m%d-%H%M%S")
            path = LOG_DIR / f"{stamp}_{self._safe_key()}.log"
            path.write_text("\n".join(self._log_lines), encoding="utf-8")
            self._log_path = str(path)
        except OSError:
            self._log_path = ""

    # ---------------------------------------------------------------- 失败证据
    def _safe_key(self) -> str:
        try:
            return self.case.key.replace("/", "_").replace("\\", "_").replace(":", "_")
        except ValueError:
            return self.case.path.stem

    def _make_evidence_dir(self) -> Optional[Path]:
        """每个用例一个日志目录；创建失败时返回 None（不影响用例运行）。"""
        stamp = datetime.now().strftime("%m%d-%H%M%S")
        folder = EVIDENCE_DIR / f"{stamp}_{self._safe_key()}"
        try:
            folder.mkdir(parents=True, exist_ok=True)
            return folder
        except OSError:
            return None

    def _collect_evidence(self, status: str) -> str:
        """FAIL/ERROR 时把 SDK 日志、bin、终端输出与 env.txt 打成 zip；其余状态清掉目录。"""
        folder = self._evidence_dir
        if folder is None:
            return ""
        if status not in ("FAIL", "ERROR"):
            shutil.rmtree(folder, ignore_errors=True)
            return ""
        try:
            self._write_env_info(folder, status)
            if self._log_path and Path(self._log_path).is_file():
                shutil.copy2(self._log_path, folder / "console.log")
            for src, rel in self._recent_script_outputs():
                dest = folder / "script_output" / rel
                try:
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(src, dest)
                except OSError:
                    continue
            for src, rel in self._recent_default_sdk_logs():
                dest = folder / "script_output" / rel
                try:
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(src, dest)
                except OSError:
                    continue
            for src, rel in self._recent_temp_logs():
                dest = folder / "script_output" / rel
                try:
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(src, dest)
                except OSError:
                    continue
            zip_path = folder.parent / f"{folder.name}.zip"
            with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
                for item in sorted(folder.rglob("*")):
                    if item.is_file():
                        zf.write(item, item.relative_to(folder).as_posix())
            shutil.rmtree(folder, ignore_errors=True)
            self._evidence_zip = str(zip_path)
            return self._evidence_zip
        except Exception as exc:  # noqa: BLE001
            self.events.put({"type": "output",
                             "line": f"[evidence] 收集证据失败 {type(exc).__name__}: {exc}"})
            return ""

    def _recent_script_outputs(self) -> list[tuple[Path, str]]:
        """脚本自己 setLogPath 的目录（07/Sample Rate Result/e2e_logs 等）里本次新增的日志与 bin。"""
        since = self._started_at - 2.0
        out: list[tuple[Path, str]] = []
        for path in AUTOMATION_DIR.rglob("*"):
            if not path.is_file():
                continue
            rel = path.relative_to(AUTOMATION_DIR)
            parts = {p.lower() for p in rel.parts}
            if parts & {"dashboard", "__pycache__", ".git"}:
                continue
            if path.suffix.lower() not in _EVIDENCE_EXTS:
                continue
            try:
                stat = path.stat()
            except OSError:
                continue
            if stat.st_mtime < since or stat.st_size > _EVIDENCE_MAX_FILE:
                continue
            out.append((path, rel.as_posix()))
        return out

    def _recent_default_sdk_logs(self) -> list[tuple[Path, str]]:
        """未 import common 的脚本，日志留在 SDK 默认目录（~/Documents/sensorsdklog）。"""
        root = Path(os.path.expanduser("~/Documents/sensorsdklog"))
        if not root.is_dir():
            return []
        since = self._started_at - 2.0
        out: list[tuple[Path, str]] = []
        for path in root.rglob("*"):
            if not path.is_file() or path.suffix.lower() not in _EVIDENCE_EXTS:
                continue
            try:
                stat = path.stat()
            except OSError:
                continue
            if stat.st_mtime < since or stat.st_size > _EVIDENCE_MAX_FILE:
                continue
            out.append((path, "sdk_default/" + path.relative_to(root).as_posix()))
        return out

    def _recent_temp_logs(self) -> list[tuple[Path, str]]:
        """07 日志 / 回放等脚本用 tempfile.mkdtemp(prefix='sdklog...')，日志在系统临时目录。"""
        import tempfile

        root = Path(tempfile.gettempdir())
        since = self._started_at - 2.0
        out: list[tuple[Path, str]] = []
        try:
            entries = list(root.iterdir())
        except OSError:
            return []
        for entry in entries:
            if not entry.is_dir() or not entry.name.lower().startswith("sdklog"):
                continue
            try:
                if entry.stat().st_mtime < since:
                    continue
            except OSError:
                continue
            for path in entry.rglob("*"):
                if not path.is_file() or path.suffix.lower() not in _EVIDENCE_EXTS:
                    continue
                try:
                    stat = path.stat()
                except OSError:
                    continue
                if stat.st_mtime < since or stat.st_size > _EVIDENCE_MAX_FILE:
                    continue
                rel = path.relative_to(entry).as_posix()
                out.append((path, f"temp/{entry.name}/{rel}"))
        return out

    def _script_ble_backend(self) -> str:
        """优先用本次脚本自己打印的后端名：界面进程里读到的值可能已过期
        （dongle 插拔/系统蓝牙切换后不会刷新），会导致记录与 SDK 日志不一致。
        """
        for line in self._log_lines:
            m = re.search(r"ble backend\s*=\s*(\S+)", line)
            if m:
                return m.group(1)
        return str(self.extra_meta.get("ble_backend", "") or "")

    def _write_env_info(self, folder: Path, status: str) -> None:
        meta = self.extra_meta
        try:
            script = self.case.path.relative_to(AUTOMATION_DIR).as_posix()
        except ValueError:
            script = self.case.path.name
        params = json.dumps(self.params, ensure_ascii=False) if self.params else "无"
        ble_backend = self._script_ble_backend()
        lines = [
            "Sensor SDK 自动化测试证据包",
            f"时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
            f"用例: {self.case.case_id} {self.case.title}",
            f"脚本: {script}",
            f"设备: {self.device_identity}（{self.device_label}）",
            f"状态: {status}",
            f"耗时: {time.time() - self._started_at:.1f}s",
            f"运行参数: {params}",
            f"SDK 版本: {meta.get('sdk_version', '')}",
            f"BLE 后端: {ble_backend}",
            f"固件: {meta.get('firmware', '') or '未读取'}",
            f"Python: {platform.python_version()}",
            f"平台: {platform.platform()}",
            "",
            "内容说明:",
            "  sensor_controller_log_*.txt / <型号>_log_*.txt / sensor_ble_helper_log_*.txt：SDK 日志",
            "  <型号>_data_*.bin：bin 抓包（仅当脚本自己开启 DEBUG_BLE_DATA_PATH 时才有）",
            "  console.log：本次运行的终端输出",
            "  script_output/：脚本自己指定日志目录（07 日志、Sample Rate Result、e2e_logs 等）"
            "本次新增的文件，含系统临时目录 sdklog_* 下的内容",
        ]
        (folder / "env.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
