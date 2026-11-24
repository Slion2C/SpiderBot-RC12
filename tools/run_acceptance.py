"""Run the accepted scenario set in order and summarise the verdicts.

One command for the whole regression picture: sequential by default (this host
produces "No supervisor result" when many Webots instances run at once), a
machine-readable status file, and a compact table. Exit code is 0 only when every
scenario passed.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# name -> extra CLI arguments for tools/run_tests.py
SCENARIOS = [
    ("flat_forward", ["forward"]),
    ("flat_backward", ["backward"]),
    ("ripple", ["terrain_flat", "--gait", "ripple"]),
    ("wave", ["terrain_flat", "--gait", "wave"]),
    ("gap", ["terrain_gap"]),
    ("steps180", ["terrain_steps", "--duration", "180"]),
    ("rubble_23", ["terrain_rubble_23"]),
    ("fault_foot", ["fault_foot"]),
    ("endurance", ["endurance"]),
    ("auto_nav", ["auto_nav"]),
    ("slope_down_5", ["terrain_slope_down_5"]),
    ("slope_up_5", ["terrain_slope_up_5"]),
    ("slope_down_10", ["terrain_slope_down_10"]),
    ("slope_up_10", ["terrain_slope_up_10"]),
]

FAST = {"flat_forward", "ripple", "steps180", "fault_foot", "slope_down_5", "auto_nav"}


def read_result(path):
    summary = path / "summary.json"
    if not summary.exists():
        return {"passed": False, "error": "no summary", "metrics": {}}
    try:
        rows = json.loads(summary.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {"passed": False, "error": "bad summary", "metrics": {}}
    return rows[0] if rows else {"passed": False, "error": "empty summary", "metrics": {}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="results/acceptance")
    parser.add_argument("--fast", action="store_true", help="only the quick subset")
    parser.add_argument("--only", nargs="*", default=None, help="explicit scenario names")
    args = parser.parse_args()

    selected = [(n, a) for n, a in SCENARIOS
                if (n in args.only if args.only else (n in FAST if args.fast else True))]
    if not selected:
        print("no scenarios selected", file=sys.stderr)
        return 2

    dest = (ROOT / args.output).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    rows = []
    for name, extra in selected:
        out = dest / name
        print(f"== {name}: {' '.join(extra)}", flush=True)
        child = subprocess.run([sys.executable, str(ROOT / "tools" / "run_tests.py"), *extra,
                                "--output", str(out)], cwd=ROOT)
        result = read_result(out)
        metrics = result.get("metrics") or {}
        failed = [k for k, v in (result.get("checks") or {}).items() if not v]
        rows.append(dict(
            scenario=name, passed=bool(result.get("passed")),
            speed_mm_s=round((metrics.get("steady_speed_m_s") or 0) * 1000, 1),
            drift_mm=round((metrics.get("estimated_height_error_max_m") or 0) * 1000, 1),
            penetration_mm=round((metrics.get("geometry_penetration_max_m") or 0) * 1000, 3),
            margin_mm=round((result.get("min_swing_support_margin_m") or 0) * 1000, 1),
            failed_checks=failed, error=result.get("error"), returncode=child.returncode))
        print(f"   -> {'PASS' if rows[-1]['passed'] else 'FAIL'} "
              f"{rows[-1]['speed_mm_s']} mm/s  {', '.join(failed) or 'all checks'}", flush=True)

    (dest / "status.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print()
    print(f"{'scenario':16}{'verdict':9}{'speed':>9}{'drift':>8}{'pen':>8}{'margin':>8}  failed")
    for row in rows:
        print(f"{row['scenario']:16}{'PASS' if row['passed'] else 'FAIL':9}"
              f"{row['speed_mm_s']:9.1f}{row['drift_mm']:8.1f}{row['penetration_mm']:8.3f}"
              f"{row['margin_mm']:8.1f}  {', '.join(row['failed_checks'])}")
    passed = sum(1 for row in rows if row["passed"])
    print(f"\n{passed}/{len(rows)} passed -> {dest / 'status.json'}")
    return 0 if passed == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
