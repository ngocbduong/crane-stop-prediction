"""How the real crane's sway control behaves after a release.

    python sway_control_law.py <unzipped folder> <ilmatar_stops.csv> <output csv>

Prints, with sway control on: how long the crane keeps moving after a release, and the gain k
in  speed = k * angle * sqrt(g * length)  once the shaped command is zero. Writes per real stop
(same rows as the stops csv): time of the last motion (s), sway amplitude after it with the sensor
noise filtered out (m), and whether the crane reversed (1/0). -1 = not observed long enough.
Needs numpy. Data: https://zenodo.org/records/6907569 (CC-BY 4.0).
"""
import sys

import numpy as np

from ilmatar_dataset import AXES, DT, hold, load, signals

G = 9.81
TOP = {"Bridge": 0.574, "Trolley": 0.427}      # speed signal at full request, m/s
SCALE = {"Bridge": 0.939, "Trolley": 1.012}    # true speed / speed signal
RAMP, LENGTH, NOISE = 0.12, 4.46, 0.0099       # m/s2, m (minus hook height), rad


def filtered_sway(t, speed, raw, length):
    """Kalman filter: pendulum driven by the measured speed, corrected by the angle sensor.
    Returns angle and rate; the third state is the sensor offset."""
    accel = np.gradient(np.convolve(speed, np.ones(5) / 5, "same"), DT)
    samples = dict(zip(np.searchsorted(t, raw[:, 0]), raw[:, 1]))
    x, p = np.array([0, 0, np.median(raw[:, 1])]), np.diag([0.01, 0.02, 1e-4])
    q, h = np.diag([1e-7, 4e-6, 1e-10]), np.array([1.0, 0, 1])
    out = np.zeros((len(t), 2))
    for i in range(len(t)):
        half = G / length[i] * DT * DT / 2
        a = np.array([[1 - half, DT, 0], [-G / length[i] * DT, 1 - 0.02 * DT - half, 0], [0, 0, 1]])
        x = a @ x - accel[i] / length[i] * np.array([DT * DT / 2, DT, 0])
        p = a @ p @ a.T + q
        if i in samples:
            gain = p @ h / (h @ p @ h + NOISE**2)
            x = x + gain * (samples[i] - h @ x)
            p = p - np.outer(gain, h @ p)
        out[i] = x[:2]
    return out.T


def analyse(cycle_data, axis):
    t, request, v, _ = signals(cycle_data, axis)
    hook = hold(cycle_data["Status.Hoist.Position.Position_mm"], t) / 1000
    length = np.maximum(LENGTH - hook, 1)
    s = cycle_data[f"Status.{axis}.ControlSignals.SpeedFeedback_mmin"]
    speed = np.interp(t, s[:, 0], s[:, 1]) / 60
    angle, rate = filtered_sway(t, speed * SCALE[axis], cycle_data[f"Status.{axis}.RopeAngle.Angle_rad"], length)
    ref, since = np.zeros(len(t)), np.full(len(t), 99.0)
    for i in range(1, len(t)):
        ref[i] = ref[i - 1] + np.clip(request[i] * TOP[axis] - ref[i - 1], -RAMP * DT, RAMP * DT)
        since[i] = 0 if request[i] else since[i - 1] + DT
    shaped = (ref + np.interp(t - np.pi * np.sqrt(length / G), t, ref)) / 2
    return dict(request=request, v=v, speed=speed, hook=hook, angle=angle, since=since, shaped=shaped,
                wave=np.sqrt(G * length), amplitude=length * np.hypot(angle, rate * np.sqrt(length / G)))


def after_release(a, i):
    if i + 190 > len(a["v"]) or a["request"][i:i + 180].any():
        return -1, -1, -1
    v = a["v"][i:i + 190]
    moving = np.where(np.abs(v) > 0.0005)[0]
    end = (moving[-1] + 1 if len(moving) else 0)
    reverses = (-np.sign(v[0]) * v[:160]).max() > 0.01
    return end * DT, a["amplitude"][min(i + end + 3, len(a["amplitude"]) - 1)], int(reverses)


if __name__ == "__main__":
    log = load(sys.argv[1])
    table = np.genfromtxt(sys.argv[2], delimiter=",", skip_header=1)
    rows = np.full((len(table), 3), -1.0)
    for number, axis in enumerate(AXES, 1):
        gains, times = [], []
        for cycle in sorted(log):
            a = analyse(log[cycle], axis)
            u = a["request"]
            releases = np.where((u[:-1] != 0) & (u[1:] == 0))[0] + 1
            for k in np.where((table[:, 0] == cycle) & (table[:, 1] == number))[0]:
                gap = np.abs(a["v"][releases] - table[k, 3]) + np.abs(a["hook"][releases] - table[k, 4])
                rows[k] = after_release(a, releases[np.argmin(gap)])
                assert gap.min() < 1e-4
            if cycle % 2 == 0:
                continue
            times += [r[0] for r in (after_release(a, i) for i in releases) if r[0] > 0]
            busy = np.convolve(np.abs(a["shaped"]) > 1e-6, np.ones(9), "same") > 0
            m = ~busy & (a["since"] > 0.3) & (a["since"] < {"Bridge": 6.6, "Trolley": 5.4}[axis])
            x = (a["angle"] * a["wave"])[m]
            gains.append(x @ a["speed"][m] / (x @ x))
        print(f"{axis}: last motion after release, s, 25/50/75 %: {np.percentile(times, [25, 50, 75]).round(2)}, "
              f"gain k per load cycle (0, 120, 500, 1000 kg): {np.round(gains, 3)}")
    np.savetxt(sys.argv[3], rows, delimiter=",", fmt="%.4g", header="last_motion,sway_after,reverses", comments="")
    for on in (1, 0):
        m = (table[:, 2] == on) & (rows[:, 0] >= 0)
        print(f"sway control {on}: {m.sum()} stops, last motion {np.median(rows[m, 0]):.2f} s, "
              f"sway after {100 * np.median(rows[m, 1]):.1f} cm, reverses {100 * rows[m, 2].mean():.0f} %")
