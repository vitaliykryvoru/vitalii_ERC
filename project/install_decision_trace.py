#!/usr/bin/env python3
from pathlib import Path
import shutil
import sys

root = Path.cwd()
pkg = root / "phoenyx_exploration"
mod = pkg / "phoenyx_exploration"
manager_path = mod / "exploration_manager.py"
logger_path = mod / "decision_logger.py"
setup_path = pkg / "setup.py"
for p in (manager_path, logger_path, setup_path):
    if not p.is_file():
        sys.exit(f"Run this script from project/. Missing: {p}")

manager = manager_path.read_text()
setup = setup_path.read_text()

def replace_one(src, old, new, label):
    n = src.count(old)
    if n != 1:
        sys.exit(f"Stopped before writing: {label}: expected 1 match, found {n}")
    return src.replace(old, new, 1)

# Prepare and validate every source change before touching files.
manager = replace_one(manager, "from nav_msgs.msg import OccupancyGrid",
                      "from nav_msgs.msg import OccupancyGrid, Odometry", "nav import")
manager = replace_one(manager, "from geometry_msgs.msg import PoseStamped, Point",
                      "from geometry_msgs.msg import PoseStamped, Point, Twist", "geometry import")
manager = replace_one(manager, "from visualization_msgs.msg import Marker, MarkerArray",
                      "from visualization_msgs.msg import Marker, MarkerArray\nfrom sensor_msgs.msg import LaserScan",
                      "LaserScan import")
manager = replace_one(
    manager,
    '        self.decision_logger = DecisionLogger(self, get("decision_log_path"))',
    '        self.decision_logger = DecisionLogger(self, get("decision_log_path"))\n'
    '\n        # Latest sensor and command messages for diagnostic snapshots.\n'
    '        self.scan_msg = None\n        self.odom_msg = None\n        self.cmd_vel_msg = None\n'
    '        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)\n'
    '        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 10)\n'
    '        self.cmd_vel_sub = self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_callback, 10)',
    "logger initialization"
)
manager = replace_one(
    manager,
    '        self.snapshot_timer = self.create_timer(\n            1.0, self.log_snapshot, clock=steady\n        )',
    '        # ROS-time timer pauses when Gazebo /clock pauses.\n'
    '        self.snapshot_timer = self.create_timer(1.0, self.log_snapshot)',
    "snapshot timer"
)
manager = replace_one(
    manager,
    '            if improvement < self.minimum_goal_improvement:\n'
    '                self.decision_logger.write(\n'
    '                    "keep_current_navigation_goal",',
    '            if improvement < self.minimum_goal_improvement:\n'
    '                self.decision_logger.write(\n'
    '                    "decision_trace",\n'
    '                    decision="keep_current_goal",\n'
    '                    condition="candidate_remaining - active_remaining < minimum_goal_improvement",\n'
    '                    observed={"candidate_remaining_m": candidate_remaining, "active_remaining_m": active_remaining, "improvement_m": improvement},\n'
    '                    thresholds={"minimum_goal_improvement_m": self.minimum_goal_improvement},\n'
    '                    outcome="retain_active_goal",\n'
    '                    reason="Candidate does not satisfy the configured improvement threshold.",\n'
    '                )\n'
    '                self.decision_logger.write(\n'
    '                    "keep_current_navigation_goal",',
    "keep-current-goal branch"
)
manager = replace_one(
    manager,
    '            self.decision_logger.write(\n                "preempt_navigation_goal",',
    '            self.decision_logger.write(\n'
    '                "decision_trace",\n'
    '                decision="replace_active_goal",\n'
    '                condition="candidate_remaining - active_remaining >= minimum_goal_improvement",\n'
    '                observed={"candidate_remaining_m": candidate_remaining, "active_remaining_m": active_remaining, "improvement_m": improvement},\n'
    '                thresholds={"minimum_goal_improvement_m": self.minimum_goal_improvement},\n'
    '                outcome="cancel_active_goal_then_send_replacement",\n'
    '                reason="The newly selected goal satisfies the configured improvement threshold.",\n'
    '            )\n'
    '            self.decision_logger.write(\n                "preempt_navigation_goal",',
    "preemption branch"
)
manager = replace_one(
    manager,
    '        if not candidates:\n            self.handle_no_candidates("no_safe_forward_frontier")',
    '        if not candidates:\n'
    '            self.decision_logger.write(\n'
    '                "decision_trace", decision="do_not_send_navigation_goal",\n'
    '                condition="len(safe_frontier_candidates) == 0",\n'
    '                observed={"safe_frontier_candidates": 0, "map_revision": self.map_revision},\n'
    '                thresholds={"dead_end_confirmations": self.dead_end_confirmations},\n'
    '                outcome="wait_or_continue_current_navigation",\n'
    '                reason="No safe frontier candidate survived extraction and filtering.",\n'
    '            )\n'
    '            self.handle_no_candidates("no_safe_forward_frontier")',
    "no-candidate branch"
)
manager = replace_one(
    manager,
    '        self.decision_logger.write(\n            "goal_selected",\n            goal=[selected["x"], selected["y"]],',
    '        self.decision_logger.write(\n'
    '            "decision_trace", decision="select_navigation_goal",\n'
    '            condition="candidate_path_is_reachable_and_clear; score_is_maximum",\n'
    '            observed={"selected_goal": [selected["x"], selected["y"]], "selected_score": self.best_candidate_score, "selected_path_length_m": self.best_path_length, "candidate_count": len(self.frontier_candidates)},\n'
    '            thresholds={"goal_width_tiebreaker": self.goal_width_tiebreaker},\n'
    '            outcome="selected_goal",\n'
    '            reason="Highest score under the current farthest-safe-reachable-goal policy.",\n'
    '        )\n'
    '        self.decision_logger.write(\n            "goal_selected",\n            goal=[selected["x"], selected["y"]],',
    "goal-selection branch"
)

helpers = '''
    def scan_callback(self, msg):
        self.scan_msg = msg

    def odom_callback(self, msg):
        self.odom_msg = msg

    def cmd_vel_callback(self, msg):
        self.cmd_vel_msg = msg

    def _scan_summary(self):
        if self.scan_msg is None:
            return None
        scan = self.scan_msg
        sectors = {"front": [], "left": [], "rear": [], "right": []}
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or distance < scan.range_min or distance > scan.range_max:
                continue
            angle = math.atan2(math.sin(scan.angle_min + i * scan.angle_increment),
                               math.cos(scan.angle_min + i * scan.angle_increment))
            deg = math.degrees(angle)
            if -45.0 <= deg < 45.0:
                sectors["front"].append(distance)
            elif 45.0 <= deg < 135.0:
                sectors["left"].append(distance)
            elif deg >= 135.0 or deg < -135.0:
                sectors["rear"].append(distance)
            else:
                sectors["right"].append(distance)
        return {"frame_id": scan.header.frame_id, "total_beams": len(scan.ranges),
                "valid_beams": sum(len(v) for v in sectors.values()),
                "sector_min_m": {k: (min(v) if v else None) for k, v in sectors.items()}}

    def _velocity_summary(self):
        odom = None
        if self.odom_msg is not None:
            t = self.odom_msg.twist.twist
            odom = {"linear_x_mps": t.linear.x, "linear_y_mps": t.linear.y,
                    "angular_z_radps": t.angular.z}
        cmd = None
        if self.cmd_vel_msg is not None:
            t = self.cmd_vel_msg
            cmd = {"linear_x_mps": t.linear.x, "linear_y_mps": t.linear.y,
                   "angular_z_radps": t.angular.z}
        return {"odometry": odom, "cmd_vel": cmd}

'''
manager = replace_one(manager, "    def log_snapshot(self):", helpers + "    def log_snapshot(self):",
                      "snapshot method")
manager = replace_one(
    manager,
    '            map=map_state,\n            old_point=list(self.old_point) if self.old_point is not None else None,',
    '            map=map_state,\n            lidar=self._scan_summary(),\n            motion=self._velocity_summary(),\n'
    '            old_point=list(self.old_point) if self.old_point is not None else None,',
    "snapshot fields"
)

logger_code = r'''import hashlib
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
'''

analyzer_code = r'''#!/usr/bin/env python3
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="Analyze Phoenyx-I decision trace by ROS time.")
    parser.add_argument("--ros-start", type=float, required=True)
    parser.add_argument("--ros-end", type=float, required=True)
    parser.add_argument("--log", default="/home/student/ir_ws/logs/phoenyx_decisions.jsonl")
    parser.add_argument("--output", default=None)
    parser.add_argument("--events-only", action="store_true")
    args = parser.parse_args()
    if args.ros_end < args.ros_start:
        parser.error("--ros-end must be >= --ros-start")
    records = []
    with Path(args.log).expanduser().open(encoding="utf-8") as stream:
        for n, line in enumerate(stream, 1):
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                print(f"Skipping malformed JSON line {n}")
                continue
            t = row.get("ros_time_sec")
            if t is not None and args.ros_start <= float(t) <= args.ros_end:
                records.append(row)
    records.sort(key=lambda x: (x.get("ros_time_sec", 0), x.get("sequence", 0)))
    folder = Path(args.output or f"decision_report_{args.ros_start:g}_{args.ros_end:g}")
    folder.mkdir(parents=True, exist_ok=True)
    report = folder / "timeline.txt"
    with report.open("w", encoding="utf-8") as out:
        out.write(f"Phoenyx-I trace: ROS {args.ros_start:.3f}–{args.ros_end:.3f} s\n")
        out.write(f"Records: {len(records)}\n\n")
        for row in records:
            if args.events_only and row.get("event") == "state_snapshot":
                continue
            out.write(f"[{row.get('ros_time_sec', 0):.3f}s] {row.get('event')} | seq={row.get('sequence')}\n")
            for key in ("decision", "condition", "observed", "thresholds", "outcome", "reason"):
                if key in row:
                    out.write(f"  {key}: {json.dumps(row[key], ensure_ascii=False)}\n")
            if row.get("source_file"):
                out.write(f"  Code: {row['source_file']}:{row.get('source_line')} in {row.get('source_function')}()\n")
                out.write(f"  Git: {row.get('git_commit')} | SHA256: {row.get('source_sha256')}\n")
                for code_line in row.get("source_context", []):
                    mark = ">>" if code_line.get("line") == row.get("source_line") else "  "
                    out.write(f"  {mark} {code_line.get('line')}: {code_line.get('text')}\n")
            out.write("\n")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        snaps = [r for r in records if r.get("event") == "state_snapshot"]
        if snaps:
            ts = [r["ros_time_sec"] for r in snaps]
            poses = [r.get("robot") or {} for r in snaps]
            fig, ax = plt.subplots()
            ax.plot([p.get("x") for p in poses], [p.get("y") for p in poses])
            ax.set(xlabel="X (m)", ylabel="Y (m)", title="Robot trajectory")
            ax.grid(True); fig.savefig(folder / "trajectory.png", dpi=150, bbox_inches="tight"); plt.close(fig)

            fig, ax = plt.subplots()
            ax.plot(ts, [r.get("frontier_count", 0) for r in snaps])
            ax.set(xlabel="ROS time (s)", ylabel="Candidates", title="Frontier candidates")
            ax.grid(True); fig.savefig(folder / "frontier_count.png", dpi=150, bbox_inches="tight"); plt.close(fig)

            fig, ax = plt.subplots()
            for name, key in (("Odometry", "odometry"), ("Command", "cmd_vel")):
                ax.plot(ts, [((r.get("motion") or {}).get(key) or {}).get("linear_x_mps") for r in snaps], label=name)
            ax.set(xlabel="ROS time (s)", ylabel="m/s", title="Measured and commanded velocity")
            ax.legend(); ax.grid(True); fig.savefig(folder / "velocity.png", dpi=150, bbox_inches="tight"); plt.close(fig)

            fig, ax = plt.subplots()
            for sector in ("front", "left", "rear", "right"):
                ax.plot(ts, [((r.get("lidar") or {}).get("sector_min_m") or {}).get(sector) for r in snaps], label=sector)
            ax.set(xlabel="ROS time (s)", ylabel="m", title="LiDAR minimum range by sector")
            ax.legend(); ax.grid(True); fig.savefig(folder / "lidar_sectors.png", dpi=150, bbox_inches="tight"); plt.close(fig)
        else:
            print("No state snapshots in selected interval; graphs skipped.")
    except Exception as exc:
        print(f"Graphs skipped (matplotlib unavailable or error): {exc}")
    print(f"Report: {report.resolve()}")
    print(f"Output directory: {folder.resolve()}")


if __name__ == "__main__":
    main()
'''

setup = replace_one(
    setup,
    "            'exploration_manager = phoenyx_exploration.exploration_manager:main',",
    "            'exploration_manager = phoenyx_exploration.exploration_manager:main',\n"
    "            'decision_analyzer = phoenyx_exploration.decision_analyzer:main',",
    "setup console script"
)

# Back up originals only after all replacement anchors have passed validation.
for p in (manager_path, logger_path, setup_path):
    backup = p.with_name(p.name + ".before_decision_trace")
    if not backup.exists():
        shutil.copy2(p, backup)
logger_path.write_text(logger_code, encoding="utf-8")
manager_path.write_text(manager, encoding="utf-8")
setup_path.write_text(setup, encoding="utf-8")
(mod / "decision_analyzer.py").write_text(analyzer_code, encoding="utf-8")
print("Decision trace implementation installed.")
print("Backups: *.before_decision_trace")
print("Created: phoenyx_exploration/decision_analyzer.py")
