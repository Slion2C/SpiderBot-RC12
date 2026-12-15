"""Batch-check the morph sandbox and the capstone arena in Webots.

Exit 0 when the recorded traces pass, 1 when a trace fails, and 2 when the
Webots binary is missing. Temporary worlds are removed. Result JSON stays.
"""
import csv
import datetime
import json
import math
import socket
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from build_morph_model import _world, arena_geometry, guard_robot, hunt_arena_geometry, load_configs
from launch_capstone import find_webots

_RESOLVED_WEBOTS = find_webots(gui=False)
WEBOTS = Path(_RESOLVED_WEBOTS) if _RESOLVED_WEBOTS else Path(r"D:\Webots\msys64\mingw64\bin\webots.exe")
SANDBOX_SCRIPT = [
    {"t": 1.0, "mode": "WHEEL_ROVER"},
    {"t": 4.0, "vx": 0.75, "wz": 0.0},
    {"t": 8.0, "vx": 0.0, "wz": 0.0},
    {"t": 9.0, "vx": 0.0, "wz": 0.0},
    {"t": 10.7, "vx": 0.0, "wz": 0.0},
    {"t": 11.0, "mode": "HEXAPOD_WALK", "vx": 0.0, "wz": 0.0},
    {"t": 13.0, "vx": 0.18, "wz": 0.0},
    {"t": 16.0, "mode": "STEALTH_CRAWL", "vx": 0.0, "wz": 0.0},
    {"t": 18.0, "vx": 0.14, "wz": 0.0},
    {"t": 20.0, "mode": "HEXAPOD_WALK", "vx": 0.0, "wz": 0.0},
    {"t": 23.0, "mode": "SENTRY_GIMBAL", "vx": 0.0, "wz": 0.0},
    {"t": 27.0, "mode": "WAVE_GREET", "vx": 0.0, "wz": 0.0},
]
MODES = {"HEXAPOD_WALK", "WHEEL_ROVER", "STEALTH_CRAWL", "SENTRY_GIMBAL", "WAVE_GREET"}


def _port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _run(world, scenario_dir, name, timeout, render):
    scenario_dir.mkdir(parents=True, exist_ok=True)
    result = {"scenario": name, "passed": False, "error": "No supervisor result"}
    for _attempt in range(2):
        command = [str(WEBOTS), "--minimize", "--batch", "--mode=fast", "--stdout", "--stderr", f"--port={_port()}", str(world)]
        if not render:
            command.insert(1, "--no-rendering")
        log_path = scenario_dir / f"{name}.log"
        print(f"Running {name}", flush=True)
        child = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            output, _err = child.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            subprocess.run(["taskkill", "/PID", str(child.pid), "/T", "/F"], capture_output=True)
            log_path.write_bytes(b"timeout\n")
            return {"scenario": name, "passed": False, "error": "timeout"}
        log_path.write_bytes(output or b"")
        text = (output or b"").decode("utf-8", errors="replace")
        result_path = scenario_dir / f"{name}.json"
        result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else {
            "scenario": name, "passed": False, "error": "No supervisor result",
        }
        result["log_tail"] = text[-1500:]
        if result.get("error") != "No supervisor result":
            break
    return result


def _rows(path):
    if not path.exists():
        return []
    with path.open(encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def _tilt(row):
    return max(abs(float(row["roll_deg"])), abs(float(row["pitch_deg"])))


def _mean_speed(rows, start, end):
    window = [abs(float(row["truth_vx"])) for row in rows if start <= float(row["time"]) <= end]
    if not window:
        return 0.0
    return sum(window) / len(window)


def check_sandbox(result_dir):
    rows = _rows(result_dir / "morph_sandbox.csv")
    window = [row for row in rows if 4.5 <= float(row["time"]) <= 7.5]
    speed = max((abs(float(row["truth_vx"])) for row in window), default=0.0)
    hex_speed = _mean_speed(rows, 14.8, 15.8)
    tilt = max((_tilt(row) for row in rows), default=99.0)
    collision = any(int(float(row["self_collision"])) for row in rows)
    status = {}
    status_path = result_dir / "morph-status.json"
    if status_path.exists():
        status = json.loads(status_path.read_text(encoding="utf-8"))
    modes = set(status.get("modes_seen") or [])
    passed = (
        speed > 0.65 and hex_speed >= 0.11 and tilt < 15.0 and not collision and MODES <= modes
    )
    return {
        "scenario": "morph_sandbox", "passed": passed, "max_window_speed_m_s": speed,
        "hex_flat_speed_m_s": hex_speed, "max_tilt_deg": tilt, "self_collision": collision,
        "modes_seen": sorted(modes),
    }


def check_capstone(result_dir, supervisor):
    rows = _rows(result_dir / "morph_capstone.csv")
    tilt = max((_tilt(row) for row in rows), default=99.0)
    collision = any(int(float(row["self_collision"])) for row in rows)
    end_x = float(rows[-1]["x"]) if rows else float(supervisor.get("end_x_m") or 0.0)
    duration = float(rows[-1]["time"]) if rows else float(supervisor.get("duration_s") or 0.0)
    status = {}
    status_path = result_dir / "morph-status.json"
    if status_path.exists():
        status = json.loads(status_path.read_text(encoding="utf-8"))
    beacon = status.get("beacon") or {}
    mission = status.get("mission")
    passed = (
        end_x > 5.0 and tilt < 15.0 and not collision and mission == "DONE"
        and duration > 0.0 and duration < 90.0
    )
    return {
        "scenario": "morph_capstone", "passed": passed, "end_x_m": end_x,
        "duration_s": duration, "max_tilt_deg": tilt, "self_collision": collision,
        "mission": mission, "modes_seen": status.get("modes_seen"),
        "beacon_color": beacon.get("color"), "beacon_detected": bool(beacon.get("detected")),
    }


def check_hunt(result_dir, supervisor, tag="morph_hunt"):
    rows = _rows(result_dir / f"{tag}.csv")
    status = {}
    status_path = result_dir / "morph-status.json"
    if status_path.exists():
        status = json.loads(status_path.read_text(encoding="utf-8"))
    hunt = status.get("hunt") or {}
    capture_rows = [r for r in rows if r.get("mission_phase") == "CAPTURE"]
    scan_rows = [r for r in rows if r.get("mission_phase") == "SCAN"]
    if not scan_rows:
        scan_rows = [r for r in rows if r.get("mission_phase") not in ("", "IDLE", None)]
    scan_time = float(scan_rows[0]["time"]) if scan_rows else None
    capture_time = float(capture_rows[0]["time"]) if capture_rows else None
    end = rows[-1] if rows else {}
    final_distance = (math.hypot(float(end.get("x", 0.0)) - float(end.get("target_x", 0.0)),
                                float(end.get("y", 0.0)) - float(end.get("target_y", 0.0)))
                      if rows else 99.0)
    peak = max((math.hypot(float(r.get("truth_vx", 0.0)), float(r.get("truth_vy", 0.0))) for r in rows),
               default=0.0)
    target_speed = 0.0
    for a, b in zip(rows, rows[1:]):
        if a.get("mission_phase") == "CHASE" and b.get("mission_phase") == "CHASE":
            dt = float(b["time"]) - float(a["time"])
            if dt > 1e-6:
                target_speed = max(target_speed, math.hypot(
                    float(b["target_x"]) - float(a["target_x"]),
                    float(b["target_y"]) - float(a["target_y"])) / dt)
    tilt = max((_tilt(r) for r in rows), default=99.0)
    collision = any(int(float(r["self_collision"])) for r in rows)
    wall = max((float(r.get("controller_wall_ms", 0.0) or 0.0) for r in rows), default=0.0)
    camera_periods = {int(float(r.get("camera_period_ms", 0) or 0)) for r in rows}
    duration = float(end.get("time", 0.0)) if rows else 0.0
    capture_delta = (capture_time - scan_time) if (capture_time is not None and scan_time is not None) else 99.0
    done_delta = (duration - scan_time) if scan_time is not None else 99.0
    mission = status.get("mission")
    passed = (mission == "DONE" and bool(hunt.get("captured")) and bool(hunt.get("locked"))
              and capture_time is not None and capture_delta <= 8.0 and done_delta <= 12.0
              # Net fires at <=1.25 m; the robot eases off when close, so on a
              # weaving target it may stop 0.7..1.2 m away (must not touch it).
              and 0.60 <= final_distance <= 1.35 and peak >= 1.25 and target_speed >= 0.80
              and tilt < 15.0 and not collision and wall < 25.0 and 64 in camera_periods)
    return {"scenario": tag, "passed": passed, "mission": mission,
            "captured": bool(hunt.get("captured")), "locked": bool(hunt.get("locked")),
            "capture_time_s": capture_time, "capture_delta_s": capture_delta,
            "done_delta_s": done_delta, "final_distance_m": final_distance,
            "peak_speed_m_s": peak, "target_speed_m_s": target_speed,
            "max_tilt_deg": tilt, "self_collision": collision,
            "max_wall_ms": wall, "camera_periods_ms": sorted(camera_periods),
            "duration_s": duration, "controller": supervisor.get("error")}


def check_nest(result_dir, supervisor):
    hunt = check_hunt(result_dir, supervisor, tag="morph_nest")
    guards = supervisor.get("guards") or []
    guard_ok = bool(guards) and all(
        float(g["tilt_deg"]) < 25.0 and float(g["z"]) > 0.05 and (float(g["x"]) - 0.35) >= 0.20
        for g in guards)
    hunt.update({"scenario": "morph_nest", "guards": guards, "guards_ok": guard_ok,
                 "passed": bool(hunt["passed"] and guard_ok)})
    return hunt


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", choices=("sandbox", "capstone", "hunt", "nest"))
    args = parser.parse_args()
    if not WEBOTS.exists():
        print(f"Webots not found: {WEBOTS}", flush=True)
        return 2
    cfg, _morph = load_configs()
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    result_root = ROOT / "results" / f"morph-verify-{stamp}"
    result_root.mkdir(parents=True, exist_ok=True)
    z = cfg["stance_height"] + cfg["foot_radius"]
    worlds = []
    reports = []

    def finish():
        (result_root / "summary.json").write_text(json.dumps(reports, indent=2), encoding="utf-8")
        print(f"Results: {result_root}", flush=True)
        return 0 if reports and all(item["passed"] for item in reports) else 1

    def want(name):
        return args.only is None or args.only == name

    try:
        if want("sandbox"):
            sandbox_dir = result_root / "morph_sandbox"
            sandbox_info = {
                "scenario": "morph_sandbox", "duration": 32, "result_dir": str(sandbox_dir),
                "morph_script": SANDBOX_SCRIPT, "initial_translation": [0.0, 0.0, z],
            }
            sandbox_world = ROOT / "worlds" / f"_morph_verify_sandbox_{stamp}.wbt"
            sandbox_world.write_text(
                _world(cfg, sandbox_info, [], [], (0.0, 0.0), (8.0, 8.0), "Morph verify sandbox"),
                encoding="utf-8")
            worlds.append(sandbox_world)
            sandbox_raw = _run(sandbox_world, sandbox_dir, "morph_sandbox", 240, render=False)
            sandbox = check_sandbox(sandbox_dir)
            sandbox["supervisor"] = {k: sandbox_raw.get(k) for k in ("max_tilt_deg", "max_speed_m_s", "self_collision", "error")}
            reports.append(sandbox)
            print(json.dumps(sandbox, ensure_ascii=False), flush=True)
            if not sandbox["passed"]:
                return finish()

        if want("capstone"):
            capstone_dir = result_root / "morph_capstone"
            obstacles, paints = arena_geometry()
            capstone_info = {
                "scenario": "morph_capstone", "duration": 320, "result_dir": str(capstone_dir),
                "mission": "auto", "uneven": True, "initial_translation": [0.35, 0.0, z],
            }
            capstone_world = ROOT / "worlds" / f"_morph_verify_capstone_{stamp}.wbt"
            capstone_world.write_text(
                _world(cfg, capstone_info, obstacles, paints, (3.3, 0.0), (9.0, 4.6), "Morph verify capstone"),
                encoding="utf-8")
            worlds.append(capstone_world)
            capstone_raw = _run(capstone_world, capstone_dir, "morph_capstone", 900, render=False)
            capstone = check_capstone(capstone_dir, capstone_raw)
            reports.append(capstone)
            print(json.dumps(capstone, ensure_ascii=False), flush=True)
            if not capstone["passed"]:
                return finish()

        if want("hunt"):
            hunt_dir = result_root / "morph_hunt"
            hunt_obstacles, hunt_paints = hunt_arena_geometry()
            hunt_info = {
                "scenario": "morph_hunt", "duration": 30, "result_dir": str(hunt_dir),
                "mission": "hunt", "initial_translation": [0.35, 0.0, z],
                "target": {"path": [[2.6, 0.0], [3.2, 0.0], [3.6, 0.35], [4.0, 0.60], [4.4, 0.35], [4.8, 0.0], [5.2, -0.35], [5.6, -0.60], [6.0, -0.35], [6.4, 0.0]], "speed": 0.9},
            }
            hunt_world = ROOT / "worlds" / f"_morph_verify_hunt_{stamp}.wbt"
            hunt_world.write_text(
                _world(cfg, hunt_info, hunt_obstacles, hunt_paints, (2.5, 0.0), (11.0, 7.0),
                       "Morph verify hunt", capture_net=True),
                encoding="utf-8")
            worlds.append(hunt_world)
            hunt_raw = _run(hunt_world, hunt_dir, "morph_hunt", 300, render=False)
            hunt = check_hunt(hunt_dir, hunt_raw)
            hunt["supervisor"] = {k: hunt_raw.get(k) for k in ("max_tilt_deg", "max_speed_m_s", "self_collision", "error")}
            reports.append(hunt)
            print(json.dumps(hunt, ensure_ascii=False), flush=True)
            if not hunt["passed"]:
                return finish()

        if want("nest"):
            nest_dir = result_root / "morph_nest"
            nest_obstacles, nest_paints = hunt_arena_geometry()
            guard_dir = result_root / "nest_guard"
            guard = guard_robot("GUARD", 0.35, -1.4, z, guard_dir, cfg)
            nest_info = {
                "scenario": "morph_nest", "duration": 32, "result_dir": str(nest_dir),
                "mission": "hunt", "initial_translation": [0.35, 0.0, z],
                "target": {"path": [[2.6, 0.0], [3.2, 0.0], [3.6, 0.35], [4.0, 0.60], [4.4, 0.35], [4.8, 0.0], [5.2, -0.35], [5.6, -0.60], [6.0, -0.35], [6.4, 0.0]], "speed": 0.9},
            }
            nest_world = ROOT / "worlds" / f"_morph_verify_nest_{stamp}.wbt"
            nest_world.write_text(
                _world(cfg, nest_info, nest_obstacles, nest_paints, (2.5, 0.0), (11.0, 7.0),
                       "Morph verify nest", extra_robots=[guard], capture_net=True),
                encoding="utf-8")
            worlds.append(nest_world)
            nest_raw = _run(nest_world, nest_dir, "morph_nest", 300, render=False)
            nest = check_nest(nest_dir, nest_raw)
            nest["supervisor"] = {k: nest_raw.get(k) for k in ("max_tilt_deg", "max_speed_m_s", "self_collision", "error")}
            reports.append(nest)
            print(json.dumps(nest, ensure_ascii=False), flush=True)
            if not nest["passed"]:
                return finish()
    finally:
        for path in worlds:
            path.unlink(missing_ok=True)
    return finish()


if __name__ == "__main__":
    raise SystemExit(main())







