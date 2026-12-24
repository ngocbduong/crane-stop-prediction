"""Extract button releases and crane parameters from the public Ilmatar log.

Data: Ala-Laurinaho & Keski-Heikkila, "Driving Smart Crane with Various Loads",
https://zenodo.org/records/6907569 (CC-BY 4.0). Unzip it, then run:

    python ilmatar_dataset.py <unzipped folder> <stops csv> <load csv>

Each CSV row is one release after which the crane came to a full stop.
Needs numpy. Odd cycles have sway control on, even cycles off.
"""
import csv
import glob
import sys
from datetime import datetime

import numpy as np

DT = 0.05                # resampling step, s (the log itself has about 0.3 s)
HISTORY, AFTER = 280, 240  # samples kept before a release, needed after it
STILL, STILL_TIME = 0.002, 2.5  # standstill: below this speed (m/s) for this long (s)
LOAD_TIME = 7.0          # the load is watched this long after the stop, s
AXES = ("Bridge", "Trolley")


def load(root):
    """Return {cycle: {signal: array of (time, value)}} for the Status signals."""
    data = {}
    for folder in glob.glob(root + "/Raw data/Cycle*/log*"):
        folder = folder.replace("\\", "/")
        cycle = int(folder.split("Cycle")[-1].split("/")[0])
        names = {}
        with open(folder + "/tagconfig.txt") as f:
            for line in f:
                part = line.rstrip("\n").split("\t")
                if len(part) > 6:
                    names[part[0]] = part[6].split("DX_Custom_V.")[-1].strip()
        for path in glob.glob(folder + "/DataLogger*.csv"):
            with open(path) as f:
                for row in csv.DictReader(f):
                    name = names.get(row["PrimaryKey"], "")
                    if not name.startswith("Status."):
                        continue
                    value = {"true": 1.0, "false": 0.0}.get(row["Value"])
                    if value is None:
                        try:
                            value = float(row["Value"])
                        except ValueError:
                            continue
                    stamp = datetime.fromisoformat(row["SourceTimeStamp"].replace("Z", "+00:00")).timestamp()
                    data.setdefault(cycle, {}).setdefault(name, []).append((stamp, value))
    return {c: {k: np.array(sorted(set(v))) for k, v in d.items()} for c, d in data.items()}


def hold(series, t):
    i = np.searchsorted(series[:, 0], t, side="right") - 1
    return np.where(i >= 0, series[np.maximum(i, 0), 1], 0.0)


def signals(cycle_data, axis):
    """Resampled time, signed request (-1..1), speed feedback (m/s) and raw position."""
    get = lambda name: cycle_data[f"Status.{axis}.{name}"]
    pos = get("Position.Position_mm")
    t = np.arange(pos[0, 0] + 1, pos[-1, 0] - 1, DT)
    direction = hold(get("ControlSignals.Direction1_Request"), t) - hold(get("ControlSignals.Direction2_Request"), t)
    request = direction * hold(get("ControlSignals.SpeedRequest"), t) / 100
    speed = hold(get("ControlSignals.SpeedFeedback_mmin"), t) / 60
    return t, request, speed, pos


def sway(cycle_data, axis, t, v):
    """Return a function giving rope angle (rad) and its rate at a time index.

    The angle is positive when the load is ahead in the positive travel direction. The
    raw signal has that sign: it follows a pendulum driven by the measured speed.
    A sine at the pendulum frequency is fitted to the last 2.4 s, so only past
    samples are used; the sensor offset is the median angle at standstill.
    """
    raw = cycle_data[f"Status.{axis}.RopeAngle.Angle_rad"]
    angle = np.interp(t, raw[:, 0], raw[:, 1])
    rest = np.convolve(np.abs(v) > 0, np.ones(60), "same") == 0
    offset = np.median(angle[rest]) if rest.sum() > 100 else np.median(angle)

    def at(i, hook):
        s = raw[(raw[:, 0] <= t[i]) & (raw[:, 0] > t[i] - 2.4)]
        if len(s) < 5:
            return hold(raw, t[i:i + 1])[0] - offset, 0.0   # last known value
        w, tau = np.sqrt(9.81 / max(0.5, 4.4 - hook)), s[:, 0] - t[i]
        base = np.stack([np.cos(w * tau), np.sin(w * tau), np.ones(len(tau))], 1)
        c = np.linalg.lstsq(base, s[:, 1] - offset, rcond=None)[0]
        return c[0] + c[2], c[1] * w

    return at


def load_range(cycle_data, axis, t, v, hook, first, last):
    """Lowest and highest load position between two time indices, relative to the
    trolley (m, 1 % and 99 % quantiles), from the measured rope angle."""
    angle = hold(cycle_data[f"Status.{axis}.RopeAngle.Angle_rad"], t)
    rest = np.convolve(np.abs(v) > 0, np.ones(60), "same") == 0
    offset = np.median(angle[rest]) if rest.sum() > 100 else np.median(angle)
    swing = np.maximum(4.4 - hook[first:last], 0.5) * np.sin(angle[first:last] - offset)
    return np.quantile(swing, [0.01, 0.99])


def stops(data):
    rows, loads, still = [], [], int(STILL_TIME / DT)
    for cycle in sorted(data):
        for axis in AXES:
            t, u, v, pos = signals(data[cycle], axis)
            x = hold(pos, t) / 1000
            swing = sway(data[cycle], axis, t, v)
            hook = hold(data[cycle]["Status.Hoist.Position.Position_mm"], t) / 1000
            hoist = np.abs(hold(data[cycle]["Status.Hoist.ControlSignals.SpeedFeedback_mmin"], t))
            mass = hold(data[cycle]["Status.Hoist.Load.Load_t"], t) * 1000
            for i in np.where((u[:-1] != 0) & (u[1:] == 0))[0] + 1:
                if i < HISTORY or i + AFTER > len(t):
                    continue
                again = np.where(u[i:] != 0)[0]
                end = i + (again[0] if len(again) else len(t) - i)
                s = next((s for s in np.where(np.abs(v[i:end]) < STILL)[0]
                          if i + s + still <= end and np.all(np.abs(v[i + s:i + s + still]) < STILL)), None)
                if s is None:
                    continue
                travel = x[i + s + int(1 / DT)] - np.interp(t[i], pos[:, 0], pos[:, 1] / 1000)
                if abs(travel) < 0.003 and abs(v[i]) < 0.02:
                    continue
                rows.append([cycle, AXES.index(axis) + 1, cycle % 2, v[i], hook[i],
                             int(hoist[i - HISTORY:i + s].max() > 0.1), s * DT, travel, *swing(i, hook[i]), *u[i - HISTORY:i]])
                first, last = i + s, min(end, i + s + int(LOAD_TIME / DT))
                low, high = load_range(data[cycle], axis, t, v, hook, first, last)
                loads.append([cycle, travel + low, travel + high, (last - first) * DT, mass[i]])
    return rows, loads


def identify(data):
    """Print top speed, true/measured speed ratio and ramp of each axis."""
    for axis in AXES:
        ratio, up, down, top = [], [], [], []
        for cycle, d in data.items():
            s = d[f"Status.{axis}.ControlSignals.SpeedFeedback_mmin"]
            pos = d[f"Status.{axis}.Position.Position_mm"]
            t = np.arange(pos[0, 0] + 1, pos[-1, 0] - 1, 0.02)
            v = np.interp(t, s[:, 0], s[:, 1]) / 60
            v[hold(s, t) == 0] = 0
            x = np.interp(t, pos[:, 0], pos[:, 1]) / 1000
            for i in range(0, len(t) - 400, 400):
                if abs(x[i + 400] - x[i]) > 1.5:
                    ratio.append((x[i + 400] - x[i]) / (v[i:i + 400].sum() * 0.02))
            if cycle % 2 == 0:      # ramps are only visible without sway control
                top.append(np.percentile(np.abs(s[:, 1]) / 60, 99))
                T, V = s[:, 0], np.abs(s[:, 1]) / 60
                for i in range(len(T) - 3):
                    if 0.8 < T[i + 3] - T[i] < 1.0 and V[i:i + 4].min() > 0.05:
                        step, slope = np.diff(V[i:i + 4]), (V[i + 3] - V[i]) / (T[i + 3] - T[i])
                        if (step > 0.02).all():
                            up.append(slope)
                        elif (step < -0.02).all():
                            down.append(-slope)
        print(f"{axis}: top speed signal {np.median(top):.3f} m/s, position/speed ratio {np.median(ratio):.3f}, "
              f"acceleration {np.median(up):.3f}, braking {np.median(down):.3f} m/s^2")


if __name__ == "__main__":
    log = load(sys.argv[1])
    identify(log)
    table, loads = stops(log)
    header = "cycle,axis,sway_on,speed,hook_height,hoisting,stop_time,travel,sway_angle,sway_rate," + ",".join(f"u{i + 1}" for i in range(HISTORY))
    np.savetxt(sys.argv[2], np.array(table), delimiter=",", header=header, comments="", fmt="%.5g")
    np.savetxt(sys.argv[3], np.array(loads), delimiter=",", comments="", fmt="%.5g",
               header="cycle,load_low,load_high,watched,load_kg")
    print(f"{len(table)} stops written")
