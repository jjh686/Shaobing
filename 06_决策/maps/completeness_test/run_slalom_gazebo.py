#!/usr/bin/env python3
"""Run the official RMUL 2027 6m x 1m S-slalom course in Gazebo Fortress.

Uses the exact same verified setup as PolarBear's 7v7 `rmu_gazebo_simulator`:
  1. Checks/runs `~/wslg-fix.sh` if present so WSLg is not stuck in COPY MODE.
  2. Launches single-process Gazebo with `--gui-config gui.config` and
     `--render-engine ogre2 --render-engine-gui ogre2`.
  3. Sets `MESA_EXTENSION_OVERRIDE=+GL_ARB_copy_image` on Gazebo's process env.
"""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
import tempfile
import uuid
from contextlib import ExitStack
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORLD_NAME = "rmul2027_completeness_test"
WORLD_SDF = HERE / f"{WORLD_NAME}.sdf"
GUI_CONFIG = HERE / "gui.config"
WAYPOINTS_CSV = HERE / "slalom_waypoints.csv"
DRIVER_SRC = HERE / "slalom_driver.cpp"
DRIVER_BIN = Path("/tmp/slalom_driver_official")
WSLG_FIX = Path.home() / "wslg-fix.sh"


def ensure_driver_built() -> Path:
    need_build = (
        not DRIVER_BIN.exists()
        or DRIVER_BIN.stat().st_mtime < DRIVER_SRC.stat().st_mtime
    )
    if not need_build:
        return DRIVER_BIN
    flags_out = subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "ignition-transport11", "ignition-msgs8"],
        text=True,
    )
    cmd = [
        "g++",
        "-O2",
        str(DRIVER_SRC),
        *shlex.split(flags_out),
        "-o",
        str(DRIVER_BIN),
    ]
    print("Compiling slalom_driver_official (50 Hz Ignition Transport)...", flush=True)
    subprocess.check_call(cmd)
    return DRIVER_BIN


def ensure_wslg_ready() -> None:
    if not WSLG_FIX.exists():
        return
    try:
        res = subprocess.run(["bash", str(WSLG_FIX)], check=False)
        if res.returncode != 0:
            print(f"[warn] wslg-fix.sh exited with {res.returncode}", flush=True)
    except OSError as exc:
        print(f"[warn] could not run wslg-fix.sh: {exc}", flush=True)


def gazebo_env() -> dict[str, str]:
    env = os.environ.copy()
    if env.get("GALLIUM_DRIVER") == "d3d12":
        env.pop("GALLIUM_DRIVER", None)
    if os.path.exists("/usr/lib/wsl/lib/libd3d12.so"):
        ext = env.get("MESA_EXTENSION_OVERRIDE", "")
        if "+GL_ARB_copy_image" not in ext:
            ext = (ext + " +GL_ARB_copy_image").strip()
        env["MESA_EXTENSION_OVERRIDE"] = ext
    return env


def spawn_logged(cleanup: ExitStack, cmd: list[str], log_path: Path, env=None):
    f = cleanup.enter_context(log_path.open("w", encoding="utf-8"))
    proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env)

    def _close():
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)

    cleanup.callback(_close)
    return proc


def main() -> int:
    parser = argparse.ArgumentParser(description="Run official RMUL 2027 S-slalom in Gazebo Fortress")
    parser.add_argument("--headless", action="store_true", help="Run without Gazebo GUI window")
    parser.add_argument("--start-delay", type=float, default=None, help="Delay before starting motion")
    parser.add_argument("--timeout", type=float, default=90.0, help="Max run duration in seconds")
    args = parser.parse_args()

    start_delay = args.start_delay
    if start_delay is None:
        start_delay = 0.5 if args.headless else 6.0

    if not args.headless:
        ensure_wslg_ready()

    os.environ["IGN_PARTITION"] = "rm_completeness_" + uuid.uuid4().hex
    driver_bin = ensure_driver_built()
    log_dir = Path(tempfile.mkdtemp(prefix="rmul2027_official_slalom_"))
    print(f"Logs: {log_dir}", flush=True)

    with ExitStack() as cleanup:
        if args.headless:
            gz_cmd = ["ign", "gazebo", "-s", "-r", str(WORLD_SDF)]
        else:
            gz_cmd = [
                "ign", "gazebo", "-r", str(WORLD_SDF),
                "--gui-config", str(GUI_CONFIG),
                "--render-engine", "ogre2",
                "--render-engine-gui", "ogre2",
            ]
        gz_proc = spawn_logged(cleanup, gz_cmd, log_dir / "gazebo.log", env=gazebo_env())

        driver = subprocess.Popen(
            [str(driver_bin), str(WAYPOINTS_CSV), str(start_delay), str(args.timeout)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )

        def _close_driver():
            if driver.poll() is None:
                driver.terminate()
                try:
                    driver.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    driver.kill()
                    driver.wait(timeout=1.0)

        cleanup.callback(_close_driver)

        try:
            assert driver.stdout is not None
            for line in driver.stdout:
                print(line, end="", flush=True)
            driver_rc = driver.wait()
            if args.headless:
                return driver_rc
            if driver_rc == 0:
                print("Gazebo is ready for inspection. Close the window or press Ctrl+C to stop.", flush=True)
                while gz_proc.poll() is None:
                    try:
                        gz_proc.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        pass
                return 0
            return driver_rc
        except KeyboardInterrupt:
            return 0


if __name__ == "__main__":
    sys.exit(main())
