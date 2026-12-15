"""Ordered, bounded evidence writes outside the pilot's decision loop."""

from collections import deque
from copy import deepcopy
import json
import logging
from pathlib import Path
import threading


class PilotArchive:
    def __init__(self, receipt_path, *, capacity=4096, byte_limit=256 * 1024 * 1024):
        self.receipt_path = Path(receipt_path)
        self.capacity, self.byte_limit = capacity, byte_limit
        self._condition = threading.Condition()
        self._pending = deque()
        self._bytes = self._accepted = self._written = self._failed = self._rejected = 0
        self._error = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="pilot-evidence-writer", daemon=True)
        self._thread.start()

    def submit(self, path, value, *, append=False, size=0, writer=None):
        if isinstance(value, bytes):
            size = len(value)
        else:
            value = deepcopy(value)
        with self._condition:
            if self._closed or len(self._pending) >= self.capacity or self._bytes + size > self.byte_limit:
                self._rejected += 1
                return False
            self._pending.append((Path(path), value, append, size, writer))
            self._bytes += size
            self._accepted += 1
            self._condition.notify()
            return True

    def _write(self, path, value, append):
        path.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(value, bytes):
            path.write_bytes(value)
        else:
            with path.open("a" if append else "w", encoding="utf-8") as stream:
                stream.write(json.dumps(value, allow_nan=False, separators=(",", ":")) + "\n")

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending or self._closed)
                if not self._pending:
                    return
                path, value, append, size, writer = self._pending.popleft()
            try:
                if writer is None:
                    self._write(path, value, append)
                else:
                    writer(value)
                self._written += 1
            except Exception as exc:
                self._failed += 1
                self._error = f"{path.name}: {exc}"
                logging.getLogger(__name__).exception("Pilot archive write failed")
            finally:
                with self._condition:
                    self._bytes -= size

    def close(self):
        """Drain after controls have been released; report incomplete evidence explicitly."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join()
        receipt = {"accepted": self._accepted, "written": self._written, "failed": self._failed,
                   "rejected": self._rejected, "last_error": self._error,
                   "complete": self._written == self._accepted and not (self._rejected or self._failed)}
        self._write(self.receipt_path, receipt, False)
        if not receipt["complete"]:
            raise OSError(f"Incomplete pilot evidence: {self.receipt_path}")
        return receipt
