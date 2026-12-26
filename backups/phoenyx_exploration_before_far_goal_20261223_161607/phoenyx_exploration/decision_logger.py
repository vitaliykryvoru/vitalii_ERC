import json
import os
import time
from pathlib import Path

class DecisionLogger:
    def __init__(self, node, path):
        self.node = node
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self.path.open("a", encoding="utf-8")
    def write(self, event, **fields):
        record = {"wall_time": time.time(), "event": event, **fields}
        try:
            self._stream.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
            self._stream.flush()
        except Exception as exc:
            self.node.get_logger().error(f"Decision log write failed: {exc}")
    def close(self):
        if not self._stream.closed:
            self._stream.close()
