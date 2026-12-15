"""Cross-platform launcher for the 29-DOF Morph capstone arena and ground station.

Works on Windows, Linux, and macOS without batch scripts:
  1. Rebuilds the required model (build_morph_model.py or build_model.py).
  2. Starts tools/ground_station.py in the background (or reuses port 8765).
  3. Launches Webots on the selected world.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import urllib.request
import webbrowser

ROOT = Path(__file__).resolve().parents[1]

WORLDS = {
    "capstone": ("worlds/capstone_morph_arena.wbt", True),
    "sandbox": ("worlds/morph_sandbox.wbt", True),
    "hunt": ("worlds/hunt_arena.wbt", True),
    "nest": ("worlds/nest_arena.wbt", True),
    "demo": ("worlds/spider_demo.wbt", False),
    "terrain": ("worlds/terrain_lab.wbt", False),
}


def find_webots(gui=True, env=None):
    """Locate the Webots executable across Windows, Linux, and macOS."""
    environ = env if env is not None else os.environ
    explicit = environ.get("WEBOTS_BIN")
    if explicit and Path(explicit).is_file():
        return str(Path(explicit))

    homes = []
    if environ.get("WEBOTS_HOME"):
        homes.append(Path(environ["WEBOTS_HOME"]))
    homes.extend([
        Path(r"D:\Webots"),
        Path(r"C:\Program Files\Webots"),
        Path("/usr/local/webots"),
        Path("/snap/webots/current/usr/share/webots"),
        Path("/Applications/Webots.app/Contents/MacOS"),
    ])

    win_names = ("webots.exe", "webotsw.exe")
    for home in homes:
        for rel in (
            *(Path("msys64/mingw64/bin") / n for n in win_names),
            *(Path(n) for n in win_names),
            Path("bin/webots"),
            Path("webots"),
        ):
            candidate = home / rel
            if candidate.is_file():
                return str(candidate)

    which = shutil.which("webots")
    if which:
        return which
    return None


def port_open(host, port, timeout=0.35):
    try:
        with socket.create_connection((host, int(port)), timeout):
            return True
    except OSError:
        return False


def gcs_ours(host, port, timeout=0.6):
    """True when the port serves our ground station (/api/state), not some other app."""
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/api/state", timeout=timeout) as resp:
            json.loads(resp.read().decode("utf-8"))
        return True
    except Exception:
        return False


def free_port(host, start, span=50):
    for candidate in range(start, start + span):
        if not port_open(host, candidate):
            return candidate
    return None


def main(argv=None):
    morph = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
    parser = argparse.ArgumentParser(description="Cross-platform SpiderBot launcher")
    parser.add_argument("--world", choices=sorted(WORLDS), default="capstone")
    parser.add_argument("--mode", choices=("realtime", "fast", "pause"), default="realtime")
    parser.add_argument("--no-gcs", action="store_true", help="do not start ground station")
    parser.add_argument("--no-browser", action="store_true", help="do not open browser tab")
    parser.add_argument("--dry-run", action="store_true", help="print resolved commands without launching")
    args = parser.parse_args(argv)

    world_rel, is_morph = WORLDS[args.world]
    builder = ROOT / "tools" / ("build_morph_model.py" if is_morph else "build_model.py")
    world_path = ROOT / world_rel
    webots_exe = find_webots(gui=True)

    host = morph["udp"]["host"]
    http_port = int(morph.get("http_port", 8765))
    gcs_port = http_port
    # Another service may already own http_port (it then is not our ground
    # station); fall back to the next free port and open that URL instead.
    if is_morph and not args.no_gcs and port_open(host, http_port) and not gcs_ours(host, http_port):
        alt = free_port(host, http_port + 1)
        if alt is None:
            print(f"port {http_port} is used by another service and no free port was found",
                  file=sys.stderr)
            return 2
        gcs_port = alt
        print(f"port {http_port} is used by another service; ground station will use {alt}",
              file=sys.stderr, flush=True)
    url = f"http://{host}:{gcs_port}/"

    if args.dry_run:
        plan = {
            "builder": str(builder),
            "world": str(world_path),
            "webots": webots_exe,
            "gcs_url": None if (args.no_gcs or not is_morph) else url,
        }
        print(json.dumps(plan, indent=2))
        return 0 if webots_exe else 2

    rc = subprocess.call([sys.executable, str(builder)], cwd=str(ROOT))
    if rc != 0:
        return rc

    if not webots_exe:
        print("Webots executable not found. Set WEBOTS_HOME or WEBOTS_BIN.", file=sys.stderr)
        return 2

    gcs_proc = None
    if is_morph and not args.no_gcs:
        if gcs_port == http_port and port_open(host, http_port) and gcs_ours(host, http_port):
            print(f"Ground station already running at {url}", flush=True)
            if not args.no_browser:
                webbrowser.open(url)
        else:
            gcs_cmd = [sys.executable, str(ROOT / "tools" / "ground_station.py"),
                       "--port", str(gcs_port)]
            if args.no_browser:
                gcs_cmd.append("--no-browser")
            gcs_proc = subprocess.Popen(gcs_cmd, cwd=str(ROOT))
            # ground_station.py opens its own URL unless --no-browser was passed.

    try:
        webots_cmd = [webots_exe, f"--mode={args.mode}", str(world_path)]
        return subprocess.call(webots_cmd, cwd=str(ROOT))
    finally:
        if gcs_proc is not None and gcs_proc.poll() is None:
            gcs_proc.terminate()


if __name__ == "__main__":
    raise SystemExit(main())
