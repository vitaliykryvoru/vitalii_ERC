import hashlib
import inspect
import json
import subprocess
import time
from pathlib import Path


class DecisionLogger:
    def __init__(self, node, path):
        self.node = node
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self.path.open("a", encoding="utf-8", buffering=1)
        self._hash_cache = {}
        self._git_root = self._find_git_root(Path(__file__).resolve().parent)
        self._git_commit = self._read_git_commit()
        self._sequence = 0

    @staticmethod
    def _find_git_root(start):
        for candidate in (start, *start.parents):
            if (candidate / ".git").exists():
                return candidate
        return None

    def _read_git_commit(self):
        if self._git_root is None:
            return None
        try:
            return subprocess.check_output(
                ["git", "-C", str(self._git_root), "rev-parse", "HEAD"],
                text=True, stderr=subprocess.DEVNULL, timeout=1.0
            ).strip()
        except Exception:
            return None

    def _source_metadata(self):
        frame = inspect.currentframe()
        try:
            caller = frame.f_back.f_back
            filename = Path(caller.f_code.co_filename).resolve()
            line = caller.f_lineno
            try:
                lines = filename.read_text(encoding="utf-8").splitlines()
                lo, hi = max(1, line - 4), min(len(lines), line + 4)
                context = [{"line": n, "text": lines[n - 1]} for n in range(lo, hi + 1)]
            except Exception:
                context = []
            try:
                digest = self._hash_cache.get(str(filename))
                if digest is None:
                    digest = hashlib.sha256(filename.read_bytes()).hexdigest()
                    self._hash_cache[str(filename)] = digest
            except Exception:
                digest = None
            try:
                relative = str(filename.relative_to(self._git_root)) if self._git_root else str(filename)
            except ValueError:
                relative = str(filename)
            return {"source_file": relative, "source_function": caller.f_code.co_name,
                    "source_line": line, "source_context": context,
                    "source_sha256": digest, "git_commit": self._git_commit}
        finally:
            del frame

    def write(self, event, **fields):
        try:
            ros_time = self.node.get_clock().now().nanoseconds / 1e9
        except Exception:
            ros_time = None
        self._sequence += 1
        record = {"record_type": "event", "sequence": self._sequence,
                  "ros_time_sec": ros_time, "wall_time_unix": time.time(),
                  "wall_time_monotonic": time.monotonic(), "event": event,
                  **self._source_metadata(), **fields}
        try:
            self._stream.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
            self._stream.flush()
        except Exception as exc:
            self.node.get_logger().error(f"Decision log write failed: {exc}")

    def close(self):
        if not self._stream.closed:
            self._stream.flush()
            self._stream.close()
