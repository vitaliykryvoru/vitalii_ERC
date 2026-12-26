import json
import time
from datetime import datetime, timezone
from pathlib import Path


class DecisionLogger:
    """Writes structured decision events with both ROS and wall-clock time."""

    def __init__(self, node, log_path):
        self.node = node
        self.path = Path(log_path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("a", encoding="utf-8", buffering=1)
        self.run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.write("session_started", log_file=str(self.path))
        self.node.get_logger().info(f"Decision log: {self.path}")

    def write(self, event, **details):
        try:
            ros_time = self.node.get_clock().now().nanoseconds / 1e9
            wall = datetime.now(timezone.utc)
            record = {
                "run_id": self.run_id,
                "event": event,
                "ros_time_sec": round(ros_time, 6),
                "wall_time": wall.isoformat(timespec="milliseconds"),
                "wall_time_unix": time.time(),
                "details": details,
            }
            self._file.write(
                json.dumps(record, ensure_ascii=False, default=str) + "\n"
            )
            self._file.flush()
        except Exception as exc:  # logging must never stop navigation
            self.node.get_logger().error(f"Decision logger error: {exc}")

    def close(self):
        if self._file and not self._file.closed:
            self.write("session_stopped")
            self._file.close()
