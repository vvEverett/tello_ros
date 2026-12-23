#!/usr/bin/env python3
"""Checks the recorded flight against the pass criterion (fixed before the first run) and prints the result."""
import csv
import json
import os
import sys

import numpy as np

COLOURS = {0: 0, 1: 1, 2: 2}  # brightest RGB channel of each fake camera
MAX_RMSE, MIN_DISTANCE, MIN_RATE, STOP_WITHIN = 0.10, 0.20, 8.0, 1.5


def load(out):
    data = {}
    with open(os.path.join(out, "record.csv"), encoding="ascii") as stream:
        for row in csv.DictReader(stream):
            data.setdefault((row["kind"], int(row["drone"])), []).append(row)
    return data


def array(rows, begin, end):
    values = [[float(r[k]) for k in ("t", "x", "y", "z")] for r in rows]
    values = np.array(values) if values else np.empty((0, 4))
    return values[(values[:, 0] >= begin) & (values[:, 0] <= end)]


def polyline_distance(points, corners):
    best = np.full(len(points), np.inf)
    for a, b in zip(corners[:-1], corners[1:]):
        ab = b - a
        s = np.clip((points - a) @ ab / max(ab @ ab, 1e-12), 0, 1)
        best = np.minimum(best, np.linalg.norm(points - a - s[:, None] * ab, axis=1))
    return best


def interpolate(track, times):
    return np.stack([np.interp(times, track[:, 0], track[:, k]) for k in (1, 2, 3)], axis=1)


def main(out):
    checks = {}
    data = load(out)
    with open(os.path.join(out, "pilot.json"), encoding="ascii") as stream:
        pilot = json.load(stream)
    steps = {e["step"]: e for e in pilot["events"]}
    try:
        with open(os.path.join(out, "paths.json"), encoding="ascii") as stream:
            paths = json.load(stream)
    except FileNotFoundError:
        paths = {}
    begin, end = steps["letters"]["start"], steps["letters"]["end"]
    for name, step in steps.items():
        print(f"[demo] step {name:18s} {step['end'] - step['start']:6.1f} s  {'ok' if step['ok'] else 'TIME LIMIT'}")
    print("[demo] drone letter waypoints  camera Hz  altitude Hz  tracking RMSE / max (cm)  estimate error RMSE (cm)")
    truth = {}
    for i, letter in enumerate("NTU"):
        images = [r for r in data.get(("image", i), []) if begin <= float(r["t"]) <= end]
        image_rate = len(images) / (end - begin)
        altitude_rate = len(array(data.get(("altitude", i), []), begin, end)) / (end - begin)
        colour = {int(np.argmax([float(r[k]) for k in "xyz"])) for r in images}
        checks[f"camera {i}"] = (image_rate >= MIN_RATE and altitude_rate >= MIN_RATE and colour == {COLOURS[i]}
                                 and {r["extra"] for r in images} == {"960x720"})
        whole = array(data[("truth", i)], 0, np.inf)
        truth[i] = array(data[("truth", i)], begin, end)
        reached = pilot["reached"].get(str(i), 0)
        checks[f"flight {i}"] = bool(whole[:, 3].max() > 0.7 and whole[-1, 3] < 0.05 and reached == 6)
        rmse = worst = error = np.nan
        if str(i) in paths:
            distance = polyline_distance(truth[i][:, 1:], np.array(paths[str(i)]["points"]))
            rmse, worst = np.sqrt(np.mean(distance ** 2)), distance.max()
        estimate = array(data.get(("estimate", i), []), begin, end)
        if len(estimate):
            difference = estimate[:, 1:] - interpolate(truth[i], estimate[:, 0])
            error = np.sqrt(np.mean(np.sum(difference ** 2, axis=1)))
        checks[f"tracking {i}"] = bool(rmse <= MAX_RMSE)
        print(f"[demo] {i:5d} {letter:>6s} {reached:7d}/6 {image_rate:10.1f} {altitude_rate:12.1f} "
              f"{100 * rmse:14.1f} / {100 * worst:4.1f} {100 * error:24.1f}")
    times = truth[0][:, 0]
    tracks = {i: interpolate(truth[i], times) for i in truth}
    gaps = {f"{a}-{b}": float(np.linalg.norm(tracks[a] - tracks[b], axis=1).min()) for a, b in ((0, 1), (0, 2), (1, 2))}
    checks["separation"] = min(gaps.values()) >= MIN_DISTANCE
    print("[demo] smallest true distance during the letters (m): " + ", ".join(f"{k}: {v:.2f}" for k, v in gaps.items()))
    if os.environ.get("SCENARIO") == "dropout":
        poses = array(data[("slam", 1)], begin, end)[:, 0]
        k = int(np.argmax(np.diff(poses)))
        lost, back = poses[k], poses[k + 1]
        speed = array(data[("cmd_vel", 1)], lost, back)
        moving = speed[np.abs(speed[:, 1:]).max(axis=1) > 0]
        stopped = (moving[-1, 0] if len(moving) else lost) - lost
        checks["dropout"] = bool(back - lost > 2.5 and stopped <= STOP_WITHIN)
        print(f"[demo] drone 1 without poses for {back - lost:.2f} s; its last non-zero command came {stopped:.2f} s "
              "after the last pose")
    failed = [name for name, ok in checks.items() if not ok]
    print("[demo] stand-ins: fake drones and pose source. These are not flight results of the paper.")
    print("[demo] RESULT: " + ("PASS" if not failed else "FAIL (" + ", ".join(failed) + ")"))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
