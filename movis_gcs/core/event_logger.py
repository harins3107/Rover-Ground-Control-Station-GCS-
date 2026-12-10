"""Structured rotating file logger and thread-safe UI event ring buffer."""

from __future__ import annotations

import logging
import threading
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Deque, List, Optional

from movis_gcs.core.config_schema import LoggingConfig


@dataclass(frozen=True)
class EventRecord:
    timestamp: str
    level: str
    source: str
    message: str


class EventLogger:
    """Writes structured events to both a rotating log file and an in-memory UI buffer."""

    def __init__(self, cfg: Optional[LoggingConfig] = None, enable_file: bool = True) -> None:
        self._lock = threading.Lock()
        ring_size = cfg.ui_ring_buffer_size if cfg else 400
        self._records: Deque[EventRecord] = deque(maxlen=ring_size)
        self._seq = 0

        self._logger = logging.getLogger("movis_gcs")
        self._logger.setLevel(getattr(logging, (cfg.level if cfg else "INFO").upper(), logging.INFO))
        self._logger.propagate = False

        if enable_file and cfg is not None and not any(
            isinstance(h, RotatingFileHandler) for h in self._logger.handlers
        ):
            log_dir = Path(cfg.log_dir)
            log_dir.mkdir(parents=True, exist_ok=True)
            handler = RotatingFileHandler(
                log_dir / cfg.log_file,
                maxBytes=cfg.max_bytes,
                backupCount=cfg.backup_count,
                encoding="utf-8",
            )
            handler.setFormatter(
                logging.Formatter("%(asctime)s | %(levelname)-7s | %(message)s", "%Y-%m-%d %H:%M:%S")
            )
            self._logger.addHandler(handler)

    def log(self, level: str, source: str, message: str) -> EventRecord:
        lvl = level.upper()
        now_str = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        rec = EventRecord(timestamp=now_str, level=lvl, source=source, message=message)
        with self._lock:
            self._records.append(rec)
            self._seq += 1
        log_fn = getattr(self._logger, lvl.lower(), self._logger.info)
        log_fn("[%s] %s", source, message)
        return rec

    def info(self, source: str, message: str) -> EventRecord:
        return self.log("INFO", source, message)

    def warn(self, source: str, message: str) -> EventRecord:
        return self.log("WARNING", source, message)

    def error(self, source: str, message: str) -> EventRecord:
        return self.log("ERROR", source, message)

    @property
    def sequence(self) -> int:
        with self._lock:
            return self._seq

    def records(self, level_filter: Optional[str] = None) -> List[EventRecord]:
        with self._lock:
            items = list(self._records)
        if level_filter and level_filter.upper() != "ALL":
            target = level_filter.upper()
            return [r for r in items if r.level == target]
        return items

    def clear(self) -> None:
        with self._lock:
            self._records.clear()
            self._seq += 1
