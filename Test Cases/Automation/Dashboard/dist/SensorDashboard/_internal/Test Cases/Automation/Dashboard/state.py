# -*- coding: utf-8 -*-
"""运行状态持久化：用例最近一次结果 + 历史运行记录。

存储位置：Dashboard/state/results.json
"""

from __future__ import annotations

import json
import threading
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

from runtime import STATE_DIR

STATE_FILE = STATE_DIR / "results.json"

# 多个页面实例/后台线程会同时写同一个文件，用进程级可重入锁串行化
_FILE_LOCK = threading.RLock()

STATUS_LABEL = {
    "PASS": "通过",
    "FAIL": "失败",
    "SKIP": "跳过",
    "ERROR": "异常",
    "RUNNING": "运行中",
    "": "未运行",
}


class StateStore:
    def __init__(self, path: Path = STATE_FILE):
        self.path = path
        self._lock = _FILE_LOCK
        self.data = {"cases": {}, "runs": []}
        self.load()

    def load(self) -> None:
        try:
            raw = self.path.read_text(encoding="utf-8")
            parsed = json.loads(raw)
            if isinstance(parsed, dict):
                self.data["cases"] = parsed.get("cases", {}) or {}
                self.data["runs"] = parsed.get("runs", []) or []
        except (OSError, json.JSONDecodeError):
            pass

    def save(self) -> None:
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".json.tmp")
            tmp.write_text(
                json.dumps(self.data, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            tmp.replace(self.path)

    # ---- 用例结果 ----
    def set_result(
        self,
        key: str,
        status: str,
        device: str = "",
        duration: float = 0.0,
        note: str = "",
        log_path: str = "",
        evidence: str = "",
        ble_backend: str = "",
    ) -> dict:
        record = {
            "status": status,
            "device": device,
            "duration": round(duration, 1),
            "note": note,
            "log_path": log_path,
            "evidence": evidence,
            "ble_backend": ble_backend,
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        }
        self.data["cases"][key] = record
        self.save()
        return record

    def set_status(self, key: str, status: str, device: str = "") -> dict:
        """手工标记用例状态，只更新状态（保留已有的时长/日志等字段）。"""
        record = self.data["cases"].get(key)
        if record is None:
            record = {"device": device, "duration": 0.0, "note": "", "log_path": ""}
        record["status"] = status
        if device:
            record["device"] = device
        record["time"] = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.data["cases"][key] = record
        self.save()
        return record

    def clear_results(self, keys: List[str]) -> int:
        """删除指定用例结果并落盘，返回实际删除条数。

        先重载磁盘，避免多个页面/线程拿着旧快照把别人的新结果覆盖掉。
        """
        with self._lock:
            self.load()
            removed = 0
            for key in keys:
                if self.data["cases"].pop(key, None) is not None:
                    removed += 1
            if removed:
                self.save()
            return removed

    def get_result(self, key: str) -> Optional[dict]:
        return self.data["cases"].get(key)

    def results_for(self, keys: List[str]) -> Dict[str, dict]:
        return {k: self.data["cases"][k] for k in keys if k in self.data["cases"]}

    # ---- 运行批次 ----
    def add_run(self, model: str, device: str, total: int, report_path: str = "") -> dict:
        run = {
            "model": model,
            "device": device,
            "total": total,
            "report_path": report_path,
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        }
        self.data["runs"].append(run)
        self.data["runs"] = self.data["runs"][-50:]
        self.save()
        return run


def record_result(
    key: str,
    status: str,
    device: str = "",
    duration: float = 0.0,
    note: str = "",
    log_path: str = "",
    evidence: str = "",
    ble_backend: str = "",
    path: Path = STATE_FILE,
) -> dict:
    """服务端直接落盘单条结果，不依赖浏览器页面是否还连着。

    每次先从磁盘重新加载，避免多个页面/线程拿着旧快照互相覆盖。
    """
    with _FILE_LOCK:
        store = StateStore(path)
        return store.set_result(
            key,
            status,
            device=device,
            duration=duration,
            note=note,
            log_path=log_path,
            evidence=evidence,
            ble_backend=ble_backend,
        )
