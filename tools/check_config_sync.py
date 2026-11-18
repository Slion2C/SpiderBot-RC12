"""Read-only check that GAIT-PARAMETERS.json matches config.json.

The gait summary is maintained by hand, so drift between the two files is a
real risk. Exit code 1 lists every mismatch; nothing is rewritten.
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    return json.loads((ROOT / name).read_text(encoding="utf-8"))


def main():
    cfg = load("config.json")
    gait = load("GAIT-PARAMETERS.json")
    gaits = gait.get("gaits", {})
    problems = []
    for mode, speed_key in (("tripod", "cruise_speed"), ("ripple", "ripple_speed"), ("wave", "wave_speed")):
        entry = gaits.get(mode, {})
        if mode not in gaits:
            problems.append(f"GAIT-PARAMETERS.json is missing gait '{mode}'")
            continue
        if abs(float(entry.get("command_speed", -1)) - float(cfg[speed_key])) > 1e-9:
            problems.append(f"{mode}.command_speed={entry.get('command_speed')} != config.{speed_key}={cfg[speed_key]}")
        expected_period = cfg.get("gait_periods", {}).get(mode)
        if expected_period is None:
            problems.append(f"config.json gait_periods is missing '{mode}'")
        elif abs(float(entry.get("period", -1)) - float(expected_period)) > 1e-9:
            problems.append(f"{mode}.period={entry.get('period')} != config gait_periods.{mode}={expected_period}")
    pairs = (("terrain_swing_clearance_m", "terrain_swing_clearance"),
             ("adaptive_ripple_retry_s", "adaptive_ripple_retry_s"))
    for gait_key, cfg_key in pairs:
        if gait_key not in gait or cfg_key not in cfg:
            problems.append(f"missing key: {gait_key} / {cfg_key}")
        elif abs(float(gait[gait_key]) - float(cfg[cfg_key])) > 1e-9:
            problems.append(f"{gait_key}={gait[gait_key]} != config.{cfg_key}={cfg[cfg_key]}")
    if problems:
        print("GAIT-PARAMETERS.json does not match config.json:", file=sys.stderr)
        for item in problems:
            print("  - " + item, file=sys.stderr)
        return 1
    print("GAIT-PARAMETERS.json matches config.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
