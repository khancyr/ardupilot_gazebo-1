#!/usr/bin/env python3
"""
Compare the aircraft of a fly.py run, figure by figure.

  compare.py zephyr_aerobatics_out

Prints a table and writes figures.png, the flight paths seen from the side,
speed.png, the speed and throttle, and figures.csv into the same directory.
"""
import argparse
import csv
import glob
import math
import os
import sys

import matplotlib
import numpy as np
from pymavlink import mavutil

from fly import FIGURES, to_runway

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

STYLES = {"classic": ("#D85A30", "-", "LiftDrag"),
          "advanced": ("#185FA5", "--", "AdvancedLiftDrag")}
G = 9.80665


def load_poses(path):
    """Return time, position and quaternion arrays per aircraft."""
    rows = {}
    with open(path, newline="", encoding="utf-8") as poses:
        for r in csv.DictReader(poses):
            name = "advanced" if "advanced" in r["name"] else "classic"
            rows.setdefault(name, []).append(
                [float(r[k]) for k in
                 ("time", "x", "y", "z", "qw", "qx", "qy", "qz")])
    out = {}
    for name, values in rows.items():
        data = np.array(values)
        data = data[np.concatenate(([True], np.diff(data[:, 0]) > 0))]
        out[name] = data
    return out


def load_log(directory):
    """Return the figures flown and the telemetry of a dataflash log."""
    path = max(glob.glob(os.path.join(directory, "logs", "*.BIN")))
    log = mavutil.mavlink_connection(path)
    figures, series = [], {"error": [], "throttle": [], "speed": [],
                           "position": [], "load": []}
    while True:
        m = log.recv_match(type=["MSG", "AERT", "CTUN", "ARSP", "POSM",
                                 "IMU"])
        if m is None:
            break
        now, kind = m.TimeUS / 1e6, m.get_type()
        if kind == "MSG":
            if m.Message.startswith("Starting "):
                figures.append(
                    {"name": m.Message[9:].rstrip("!"), "start": now,
                     "end": math.nan, "ok": True})
            elif figures and "abort" in m.Message.lower():
                figures[-1]["ok"] = False
            elif figures and m.Message.startswith("Finishing"):
                figures[-1]["end"] = now
        elif kind == "AERT":
            series["error"].append((now, m.Perr))
        elif kind == "CTUN":
            series["throttle"].append((now, m.ThO))
        elif kind == "ARSP":
            series["speed"].append((now, m.Airspeed))
        elif kind == "POSM":
            series["position"].append((now, m.px, m.py, m.pz))
        elif kind == "IMU" and getattr(m, "I", 0) == 0:
            series["load"].append((now, -m.AccZ / G))
    return figures, {k: np.array(v) for k, v in series.items()}


def clock_offset(position, poses):
    """Return what to add to ArduPilot's clock to get Gazebo's."""
    def distance(offset):
        t = position[:, 0] + offset
        north = np.interp(t, poses[:, 0], poses[:, 2])
        up = np.interp(t, poses[:, 0], poses[:, 3])
        return np.median(np.hypot(north - position[:, 1],
                                  up - up.mean()
                                  + position[:, 3] - position[:, 3].mean()))

    best, step = 0.0, 0.5
    span = np.arange(-60, 60, step)
    while step > 0.001:
        best = min((best + s for s in span), key=distance)
        step /= 5
        span = np.arange(-8, 9) * step
    return best


def angle_of_attack(poses):
    """Return the angle of attack in degrees at each pose."""
    velocity = np.gradient(poses[:, 1:4], poses[:, 0], axis=0)
    w, x, y, z = poses[:, 4:8].T
    # The Zephyr's nose is along -y of its link, its top along z
    nose = -np.stack((2 * (x * y - w * z), 1 - 2 * (x * x + z * z),
                      2 * (y * z + w * x)), axis=1)
    top = np.stack((2 * (x * z + w * y), 2 * (y * z - w * x),
                    1 - 2 * (x * x + y * y)), axis=1)
    return np.degrees(np.arctan2(-(velocity * top).sum(1),
                                 (velocity * nose).sum(1)))


def within(series, start, end):
    """Return the values of a series between two times."""
    return series[(series[:, 0] >= start) & (series[:, 0] <= end)][:, 1]


def measure(name, directory, poses):
    """Return the figures of an aircraft with their measurements."""
    figures, series = load_log(os.path.join(directory, name))
    offset = clock_offset(series["position"], poses)
    alpha = np.column_stack((poses[:, 0], angle_of_attack(poses)))
    # The script's names do not tell the two loops apart
    figures = [f for f in figures if not math.isnan(f["end"])]
    for f, planned in zip(figures, FIGURES):
        f["name"] = planned[0]
    for f in figures:
        start, end = f["start"], f["end"]
        f["gz_start"], f["gz_end"] = start + offset, end + offset
        f["duration"] = end - start
        # The first error is left over from the previous figure
        f["error"] = within(series["error"], start + 0.1, end).max()
        speed = within(series["speed"], start, end)
        f["speed_min"], f["speed_max"] = speed.min(), speed.max()
        f["throttle"] = within(series["throttle"], start, end).mean()
        f["load"] = within(series["load"], start, end).max()
        f["alpha"] = np.abs(within(alpha, f["gz_start"], f["gz_end"])).max()
    for key in ("speed", "throttle"):
        series[key][:, 0] += offset
    return figures, series


COLUMNS = (  # key, title, format
    ("duration", "time s", "{:.1f}"), ("error", "path err m", "{:.1f}"),
    ("speed_min", "V min", "{:.1f}"), ("speed_max", "V max", "{:.1f}"),
    ("throttle", "thr %", "{:.0f}"), ("load", "load g", "{:.1f}"),
    ("alpha", "AoA deg", "{:.0f}"),
)


def print_table(flown, path):
    """Print and save the measurements."""
    names = list(flown)
    print(f"{'':20}" + "".join(f"{t:>14}" for _, t, _ in COLUMNS)
          + ("   start gap s" if len(names) == 2 else ""))
    print(f"{'':20}" + f"{' / '.join(names)} in each column")
    with open(path, "w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(["figure", "aircraft", "finished"]
                        + [k for k, _, _ in COLUMNS] + ["gz_start"])
        for row in zip(*flown.values()):
            cells = [" / ".join(fmt.format(f[key]) for f in row)
                     for key, _, fmt in COLUMNS]
            gap = ""
            if len(row) == 2:
                gap = f"{row[1]['gz_start'] - row[0]['gz_start']:14.2f}"
            failed = "" if all(f["ok"] for f in row) else "  aborted"
            print(f"{row[0]['name']:20}" + "".join(f"{c:>14}" for c in cells)
                  + gap + failed)
            for name, f in zip(names, row):
                writer.writerow(
                    [f["name"], name, f["ok"]]
                    + [round(float(f[k]), 3) for k, _, _ in COLUMNS]
                    + [round(f["gz_start"], 3)])


def print_distance(flown, poses):
    """Print how close the two aircraft came during the show."""
    a, b = (poses[name] for name in flown)
    start = min(f[0]["gz_start"] for f in flown.values())
    end = max(f[-1]["gz_end"] for f in flown.values())
    a = a[(a[:, 0] >= start) & (a[:, 0] <= end)]
    other = np.stack([np.interp(a[:, 0], b[:, 0], b[:, i])
                      for i in (1, 2, 3)], axis=1)
    distance = np.linalg.norm(a[:, 1:4] - other, axis=1)
    print(f"distance between the aircraft: {distance.min():.1f} to "
          f"{distance.max():.1f} m, median {np.median(distance):.1f} m")


def plot_figures(flown, poses, path):
    """Plot each figure from the side, from where it started."""
    count = min(len(f) for f in flown.values())
    columns = 4
    rows = math.ceil(count / columns)
    fig, axes = plt.subplots(rows, columns, figsize=(15, 3.7 * rows),
                             constrained_layout=True, squeeze=False)
    for i, ax in enumerate(axes.flat):
        if i >= count:
            ax.axis("off")
            continue
        for name, figures in flown.items():
            f, data = figures[i], poses[name]
            color, style, label = STYLES[name]
            part = data[(data[:, 0] >= f["gz_start"] - 1)
                        & (data[:, 0] <= f["gz_end"] + 1)]
            begin = np.argmin(np.abs(part[:, 0] - f["gz_start"]))
            along, _ = to_runway(part[:, 1], part[:, 2])
            forward = along - along[begin]
            if along[begin] < along[0]:
                forward = -forward
            ax.plot(forward, part[:, 3] - part[begin, 3], color=color,
                    ls=style, lw=1.8, label=label)
        ax.plot(0, 0, "o", color="0.3", ms=4)
        ax.set_title(flown[next(iter(flown))][i]["name"], fontsize=11)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.25)
    for ax in axes[-1]:
        ax.set_xlabel("forward [m]")
    for ax in axes[:, 0]:
        ax.set_ylabel("height [m]")
    axes[0, 0].legend(frameon=False, fontsize=9)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_speed(flown, series, path):
    """Plot speed and throttle over the whole show."""
    fig, axes = plt.subplots(2, 1, figsize=(15, 6), sharex=True,
                             constrained_layout=True)
    first = next(iter(flown.values()))
    start = first[0]["gz_start"]
    for name in flown:
        color, style, label = STYLES[name]
        for ax, key in zip(axes, ("speed", "throttle")):
            data = series[name][key]
            keep = ((data[:, 0] > start - 5)
                    & (data[:, 0] < first[-1]["gz_end"] + 10))
            ax.plot(data[keep, 0] - start, data[keep, 1], color=color,
                    ls=style, lw=1.3, label=label)
    for ax, title in zip(axes, ("airspeed [m/s]", "throttle [%]")):
        ax.set_ylabel(title)
        ax.grid(alpha=0.25)
        for f in first:
            ax.axvspan(f["gz_start"] - start, f["gz_end"] - start,
                       color="0.9", zorder=0)
    for f in first:
        axes[0].annotate(
            f["name"], ((f["gz_start"] + f["gz_end"]) / 2 - start, 1.02),
            xycoords=("data", "axes fraction"), ha="center", fontsize=9)
    axes[1].set_xlabel("time since the first figure [s]")
    axes[1].legend(frameon=False, loc="lower left")
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    """Compare the aircraft of a run."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory")
    args = parser.parse_args()
    poses = load_poses(os.path.join(args.directory, "poses.csv"))
    flown, series = {}, {}
    for name in STYLES:
        if name in poses:
            flown[name], series[name] = measure(
                name, args.directory, poses[name])
    if not flown or not all(flown.values()):
        sys.exit("no figure found in the logs")
    print_table(flown, os.path.join(args.directory, "figures.csv"))
    if len(flown) == 2:
        print_distance(flown, poses)
    plot_figures(flown, poses, os.path.join(args.directory, "figures.png"))
    plot_speed(flown, series, os.path.join(args.directory, "speed.png"))


if __name__ == "__main__":
    main()
