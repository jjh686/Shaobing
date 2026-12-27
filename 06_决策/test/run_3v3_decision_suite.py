#!/usr/bin/env python3
"""Automated 10-scenario RMUL 2027 3V3 decision suite in Gazebo Fortress + RViz2.

Waits for actual goal arrival in navigation scenarios (S2 central_zone, S6 red_supply)
instead of cutting off on short fixed timers.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
NAV_GAZEBO = HERE / "navigation_gazebo.py"

CENTRAL_XY = (0.0, 0.0)
RED_SUPPLY_XY = (-4.75, 3.0)

BASE_SCENARIO = {
    "phase": "waiting",
    "hp": 400,
    "max_hp": 400,
    "localization": True,
    "patrol": [-2.2, -1.5],
    "heavy_hp": 450,
    "infantry_hp": 350,
    "ally_control": 600,
    "enemy_control": 600,
    "stage_remaining_s": 240,
    "central_owner": "neutral",
    "heat": 0,
    "ammo": 750,
    "hurt": False,
    "supply_rfid": False,
}


def arrived_at(row: dict, target_xy: tuple[float, float], tol_m: float, nav_ok: str) -> bool:
    if row.get("nav_status") == nav_ok:
        return True
    x, y = row.get("x"), row.get("y")
    if x is not None and y is not None and math.hypot(x - target_xy[0], y - target_xy[1]) <= tol_m:
        return True
    return False


# (id, label, overrides, max_wait_s, until_fn_or_None)
SCENARIOS = [
    ("S1", "赛前待命 (WaitGame)", {"phase": "waiting"}, 2.5, None),
    ("S2", "开局抢中央区并抵达 (Capture + spin)",
     {"phase": "running", "central_owner": "neutral"}, 28.0,
     lambda r: arrived_at(r, CENTRAL_XY, 0.65, "succeeded:central_zone")),
    ("S3", "己方控区驻守 (central_owner=ally)",
     {"phase": "running", "central_owner": "ally"}, 3.5, None),
    ("S4", "队友在中央区避让不抢",
     {"phase": "running", "central_owner": "neutral", "infantry_pos": [0.0, 0.0]}, 4.0, None),
    ("S5", "受击应激防站桩 (hurt -> spin)",
     {"phase": "running", "central_owner": "neutral", "infantry_pos": [0.0, 0.0], "hurt": True}, 3.0, None),
    ("S6", "低血回补给区并抵达 (hp=80 -> Resupply)",
     {"phase": "running", "hp": 80, "hurt": False, "central_owner": "neutral"}, 28.0,
     lambda r: arrived_at(r, RED_SUPPLY_XY, 1.25, "succeeded:red_supply")),
    ("S7", "高热量停火保护 (heat=255 -> fire=0)",
     {"phase": "running", "hp": 400, "heat": 255, "central_owner": "neutral"}, 3.0, None),
    ("S8", "终局低血死守抢分 (rem=20s, hp=100)",
     {"phase": "running", "hp": 100, "heat": 0, "stage_remaining_s": 20, "ally_control": 500, "enemy_control": 550, "central_owner": "neutral"}, 3.0, None),
    ("S9", "定位丢失急停 (LocalizationLost)",
     {"phase": "running", "hp": 400, "stage_remaining_s": 180, "localization": False}, 3.0, None),
    ("S10", "定位恢复自动续跑 (Capture + move)",
     {"phase": "running", "hp": 400, "stage_remaining_s": 180, "localization": True, "central_owner": "neutral"}, 4.5, None),
]


def write_scenario(path: Path, overrides: dict) -> dict:
    data = dict(BASE_SCENARIO)
    data.update(overrides)
    tmp = path.with_suffix(".yaml.tmp")
    tmp.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    tmp.replace(path)
    return data


def read_last_telemetry(path: Path) -> list[dict]:
    if not path.exists():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return rows


def evaluate(sid: str, samples: list[dict], start_xy: tuple[float, float] | None) -> tuple[bool, str, dict]:
    if not samples:
        return False, "no telemetry samples", {}
    last = samples[-1]
    mode = last.get("mode", "")
    chassis = last.get("chassis", "")
    fire = bool(last.get("fire", False))
    target = last.get("target", "")
    reason = last.get("reason", "")
    x, y = last.get("x"), last.get("y")
    dist_moved = 0.0
    if start_xy is not None and x is not None and y is not None:
        dist_moved = math.hypot(x - start_xy[0], y - start_xy[1])

    detail = {
        "mode": mode,
        "target": target,
        "reason": reason,
        "chassis": chassis,
        "fire": fire,
        "x": x,
        "y": y,
        "dist_moved_m": round(dist_moved, 3),
        "nav_status": last.get("nav_status", ""),
        "team": last.get("team", ""),
    }

    if sid == "S1":
        ok = mode == "WaitGame" and not fire
        return ok, f"mode={mode}, fire={int(fire)}", detail
    if sid == "S2":
        d_c = math.hypot(x - CENTRAL_XY[0], y - CENTRAL_XY[1]) if x is not None and y is not None else 99.0
        detail["dist_to_central_m"] = round(d_c, 3)
        ok = mode == "Capture" and target == "central_zone" and chassis == "spin" and d_c <= 0.85
        return ok, f"mode={mode}, target={target}, chassis={chassis}, moved={dist_moved:.3f}m, dist_to_central={d_c:.3f}m", detail
    if sid == "S3":
        ok = mode == "Hold" and target == "central_zone" and chassis == "spin"
        return ok, f"mode={mode}, target={target}, chassis={chassis}, reason={reason}", detail
    if sid == "S4":
        ok = target != "central_zone"
        return ok, f"mode={mode}, target={target}, reason={reason}", detail
    if sid == "S5":
        ok = chassis == "spin"
        return ok, f"mode={mode}, chassis={chassis}, reason={reason}", detail
    if sid == "S6":
        d_s = math.hypot(x - RED_SUPPLY_XY[0], y - RED_SUPPLY_XY[1]) if x is not None and y is not None else 99.0
        detail["dist_to_supply_m"] = round(d_s, 3)
        ok = mode == "Resupply" and target == "red_supply" and d_s <= 1.40
        return ok, f"mode={mode}, target={target}, moved={dist_moved:.3f}m, dist_to_supply={d_s:.3f}m", detail
    if sid == "S7":
        ok = not fire
        return ok, f"mode={mode}, fire={int(fire)}, heat={last.get('heat')}", detail
    if sid == "S8":
        ok = mode != "Resupply"
        return ok, f"mode={mode}, target={target}, hp={last.get('hp')}, rem={last.get('remaining_s')}s", detail
    if sid == "S9":
        drift = 0.0
        pts = [(s["x"], s["y"]) for s in samples[len(samples) // 2:] if s.get("x") is not None]
        if len(pts) >= 2:
            drift = max(math.hypot(px - pts[0][0], py - pts[0][1]) for px, py in pts[1:])
        ok = mode == "LocalizationLost" and not fire and drift < 0.10
        detail["stop_drift_m"] = round(drift, 3)
        return ok, f"mode={mode}, fire={int(fire)}, stop_drift={drift:.3f}m", detail
    if sid == "S10":
        ok = mode == "Capture" and target == "central_zone" and chassis == "spin" and dist_moved >= 0.30
        return ok, f"mode={mode}, target={target}, chassis={chassis}, moved={dist_moved:.3f}m", detail
    return False, "unknown scenario", detail


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--scenario-file", type=Path, default=Path("/tmp/rm3v3_suite_scenario.yaml"))
    parser.add_argument("--telemetry-out", type=Path, default=Path("/tmp/rm3v3_telemetry.jsonl"))
    parser.add_argument("--results-out", type=Path, default=Path("/tmp/rm3v3_suite_results.json"))
    parser.add_argument("--keep-open", action="store_true")
    args = parser.parse_args()

    if args.telemetry_out.exists():
        args.telemetry_out.unlink()
    write_scenario(args.scenario_file, {})

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "105")
    env["ROS_LOCALHOST_ONLY"] = "1"

    cmd = [sys.executable, "-u", str(NAV_GAZEBO),
           "--scenario", str(args.scenario_file),
           "--telemetry-out", str(args.telemetry_out)]
    if not args.headless:
        cmd.extend(["--gui", "--rviz"])

    print(f"Launching: {' '.join(cmd)}", flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, env=env)

    ready_evt = threading.Event()

    def reader() -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            if "Manual scenario ready." in line:
                ready_evt.set()

    t = threading.Thread(target=reader, daemon=True)
    t.start()

    try:
        if not ready_evt.wait(timeout=75.0):
            print("ERROR: Timed out waiting for manual scenario ready.", flush=True)
            return 1

        results = []
        for sid, label, overrides, max_wait_s, until_fn in SCENARIOS:
            before_rows = read_last_telemetry(args.telemetry_out)
            start_idx = len(before_rows)
            start_xy = (before_rows[-1]["x"], before_rows[-1]["y"]) if before_rows and before_rows[-1].get("x") is not None else None
            t0 = time.monotonic()
            write_scenario(args.scenario_file, overrides)
            mode_tag = "until-goal" if until_fn is not None else "fixed"
            print(f"\n=== [{sid}] {label} ({mode_tag}, max {max_wait_s:.1f}s) ===", flush=True)

            if until_fn is None:
                time.sleep(max_wait_s)
            else:
                min_wait = 1.5
                while True:
                    elapsed = time.monotonic() - t0
                    if elapsed >= max_wait_s:
                        break
                    time.sleep(0.25)
                    if elapsed >= min_wait:
                        cur = read_last_telemetry(args.telemetry_out)
                        if len(cur) > start_idx and until_fn(cur[-1]):
                            break

            after_rows = read_last_telemetry(args.telemetry_out)
            window = after_rows[start_idx:]
            t1 = time.monotonic()
            ok, summary, detail = evaluate(sid, window, start_xy)
            tag = "PASS" if ok else "FAIL"
            print(f"RESULT [{sid}] {tag}: {summary} (elapsed {t1 - t0:.1f}s)", flush=True)
            results.append({
                "id": sid,
                "label": label,
                "passed": ok,
                "summary": summary,
                "t_start": round(window[0]["t"], 3) if window else None,
                "t_end": round(window[-1]["t"], 3) if window else None,
                "wall_s": round(t1 - t0, 2),
                "detail": detail,
            })

        passed_count = sum(1 for r in results if r["passed"])
        payload = {
            "passed": passed_count,
            "total": len(results),
            "headless": args.headless,
            "results": results,
        }
        args.results_out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\nSUITE_DONE passed={passed_count}/{len(results)} results={args.results_out}", flush=True)

        if args.keep_open and not args.headless:
            print("Keeping Gazebo + RViz2 open for inspection...", flush=True)
            proc.wait()
        return 0
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=6.0)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == "__main__":
    sys.exit(main())
