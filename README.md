# Stop prediction: real data and next measurement

| File | Purpose |
|---|---|
| `matlab/combined_stop_test.m` | Run this. Quality test of the combined prediction, about 20 s |
| `matlab/stop_zone.m` | What to show the operator: centre and half width of the load's stop zone, or "uncertain" |
| `matlab/plot_stop_zones.m` | Figure of measured load movement against the zones |
| `matlab/compare_stop_formulas.m` | Compares eight formulas on the real crane, about 5 s |
| `matlab/predict_stop_simple.m` | The simple formula, from the measured speed only |
| `matlab/stop_strategy_test.m` | Simulation of four ways to stop after the release; 300 releases take about 20 s |
| `matlab/prediction_time_test.m` | Calculation time of one prediction: at most 0.2 ms for every model |
| `matlab/check_sim_environment.m` | Compares the simulated crane with the real one, about 5 s |
| `matlab/check_stop_models.m` | Checks the models against hand-calculable cases and `ode45` |
| `matlab/fit_stop_model.m`, `run_stop_model.m` | Learn a crane from its earlier stops; predict with the result |
| `matlab/predict_stop_feedback.m` | Model for cranes that damp sway with feedback |
| `matlab/ilmatar_stop_test.m` | Shaping model alone on 314 real stops |
| `matlab/predict_stop.m` | Model for command shaping: travel after release, from the button history |
| `matlab/ilmatar_stops.csv` | Real stops, made by `analysis/ilmatar_dataset.py` |
| `matlab/ilmatar_load.csv` | Measured load position after the same stops, from the rope angle |
| `matlab/feedback_stops.csv` | 600 simulated stops, made with the v1 simulator of the team's `crane-sim` repository (LQR, noise) |
| `matlab/stop_prediction_test.m`, `parameter_sweep.m` | Earlier tests, simulation only |
| `logging/log_crane.py` | Records crane signals over OPC UA, read only |

Data: Ala-Laurinaho & Keski-Heikkilä, *Driving Smart Crane with Various Loads*,
https://zenodo.org/records/6907569, CC-BY 4.0. Cite it in reports.

## Model
Button request -> ramp of 0.12 m/s² -> with sway control on, two halves, the second
half a sway period later (ZV input shaping) -> travel. The bridge speed signal reads
about 6 % higher than the real movement; the trolley signal about 1 % lower.

## Which formula is used
Simple formula: `travel = v^2/(2a) + v*(sway period)/4`; the last term only with sway
control on. Eight formulas were tested on the real crane, each load cycle held out in
turn, no stop left out. Trolley error in cm; lower score is better:

| Formula | on: score | median / 95 % / max | off: score | median / 95 % / max |
|---|---|---|---|---|
| Simple formula | 8.81 | 1.6 / 7.4 / 12.4 | **2.72** | 0.4 / 3.9 / 8.3 |
| From the tables of T/CPARK 8-2020 | 12.63 | 1.5 / 12.6 / 43.6 | 2.72 | 0.4 / 3.9 / 8.3 |
| Simple, two gains fitted | 8.53 | 1.6 / 7.0 / 11.2 | 2.24 | 0.3 / 2.5 / 10.9 |
| Speed curve | 9.05 | 1.5 / 7.7 / 12.6 | 2.93 | 0.3 / 2.6 / 16.0 |
| Speed, mass and rope length | 9.53 | 1.7 / 7.0 / 20.2 | 3.30 | 0.4 / 3.7 / 17.0 |
| Simple + sway at release | 8.09 | 1.6 / 6.6 / 10.9 | 2.71 | 0.5 / 3.8 / 7.9 |
| Shaping model | 8.07 | 1.6 / 6.1 / 114.2 | 4.90 | 0.9 / 4.9 / 24.2 |
| **Blend** simple + shaping | **5.55** | 1.1 / 3.9 / 12.4 | 3.30 | 0.7 / 3.8 / 8.3 |

`fit_stop_model` chooses by cross-validation on earlier stops and keeps the simple
formula unless another one is at least 20 % better. In every held-out group it chose:
blend with sway control on, simple formula with it off, and the feedback model with
gains per axis for the simulated LQR crane (600 stops: 1.0 / 4.7 / 12.7 cm; the simple
formula has 19.4 / 104.4 / 131.3 there).

The blend is the mean of the two. If they disagree more than usual, the crane does not
follow the buttons and only the measured speed is used. That rule was added after
seeing one large miss in this data.

## Load stop zone (cm, real crane)
The operator needs to know where the load ends up, not only the trolley. The zone is
the predicted trolley stop +- a half width learned from earlier stops, so it holds both
the trolley error and the remaining sway. The load is watched up to 7 s after the stop;
stops with less than 3.6 s of standstill and flagged stops are left out.

| Sway control | stops | load farthest from prediction, median / 95 % | zone | load stayed inside |
|---|---|---|---|---|
| on | 88 | 7.2 / 15.0 | +-16 | 97 % |
| off | 178 | 20.2 / 41.2 | +-42 | 96 % |

The remaining sway is about 15 (on) and 55 (off) per mille of the rope length. The Chinese
standard T/CPARK 8-2020 asks for at most 5 per mille with manual control. Compare only
roughly: rope length is estimated here and the measuring method differs. A zone that
scales with the expected sway was tried and was not clearly narrower.

This zone is for the load's centre. Give `stop_zone` the load size (`S.size`, m along the
axis) and half of it is added on each side, so the zone holds the whole load.

The rope angle first had the wrong sign in `ilmatar_dataset.py`; the numbers here are from the
corrected data. The formula table did not change.

## Against the forward simulation in the team's `crane-sim` v1
Same real stops, each load cycle held out in turn. Median / 95 % / max, cm (Python):

| Predictor | Sway control on | off |
|---|---|---|
| Forward simulation, gains fitted to this crane | 1.4 / 6.5 / 100.6 | 0.9 / 6.9 / 46.6 |
| The same with the fallback rule of the blend | 1.0 / 4.6 / 12.4 | 0.6 / 4.0 / 8.3 |
| Blend | 0.9 / 4.1 / 12.4 | 0.6 / 4.0 / 8.4 |

In its own simulator (600 stops) the forward simulation is better: 0.3 / 1.1 / 5.1.

## Replay in the trainer
`analysis/replay_in_trainer.mjs <crane-trainer folder> <stops csv>` sends the logged button
presses through the trainer's cranes and prints the error in the travel.

## Changing the stop itself (simulation only)
300 random releases, `stop_strategy_test(300)`. Time from the release until the load stays
within 5 cm of its end, median / 95 %, s:

| Way to stop | first, assumed errors (`..., false`) | errors measured on the real crane |
|---|---|---|
| Ramp only | 24.4 / 25.0 | 24.6 / 25.0 (57 % not in 25 s) |
| Shaping (then follows the load, right column only) | 2.6 / 4.9 | 2.6 / 4.6 |
| Return to the release point | 8.4 / 14.2 | 6.7 / 12.9 |
| Short stop, no reverse | 1.9 / 4.1 | 2.0 / 4.1 |

With the measured errors "no reverse" is faster in 79 % of the releases, by 0.47 s in the
median (before: in all, by 0.74 s), and travels 10.2 cm less.

## Is the simulated crane like the real one?
`check_sim_environment` drives the simulated crane with the logged button presses.

| Quantity | Simulation | Real crane | Source |
|---|---|---|---|
| Top speed | 0.54 m/s | 0.54 bridge, 0.43 trolley | log; 32 m/min in Autiosalo et al. 2021, doi 10.3390/app11020683 |
| Acceleration | 0.12 m/s2 | 0.117-0.122 | log |
| Pendulum length | 4.4 m - hook height | 4.46 m - hook height | 97 free swings in the log |
| Sway decay (amplitude) | 0.015 1/s | 0.01 1/s, scattered | 64 long rests |
| Delay + drive lag | 0.15-0.35 s | about 0.1 s | log, one sample per 0.3 s |
| Rope angle error | 0.2 deg noise, 0.3 deg offset | 0.57 deg, up to 1 deg | log |
| Travel error, on / off, median | 3.2 / 2.4 cm; corrected 1.4 / 1.0 cm | - | replay |
| Time to stop, sway control off | error 0.2 s | - | replay |
| Last motion, sway control on | 2.2 s; with feedback 6.9 s | 6.8 s | replay |
| Sway left, sway control on, median / 95 % | 2.8 / 7.3 cm; with feedback 1.0 / 3.0 cm | 1.6 cm median | replay, sensor noise filtered out |
| Stops with a short reversal, control on | 4 %; with feedback 45 % | 79 % | replay |

### Feedback in the sway control
With sway control on the real crane keeps moving slowly after nearly every release. Once the
shaped command is zero, its speed follows the rope angle (`analysis/sway_control_law.py`):

    speed = k * angle * sqrt(g * length)     k = 0.30 bridge, 0.265 trolley

It explains 66 % (bridge) and 74 % (trolley) of this late motion on load cycles left out of the
fit, and k is about the same from 0 to 1000 kg, so the control moves the crane, not the pull of
the load. It ends about 7.0 s (bridge) or 5.85 s (trolley) after the release. These two times are
read from the log and set in the model, so the right last-motion time is no independent proof.

Travel is hardly affected: 1.4 / 8.1 cm error without, 1.5 / 7.4 cm with feedback (median / 95 %);
1.5 / 7.4 cm with the shaper length chosen on the other load cycles, largest 128 cm. Still open:
the model reverses too rarely, and the simulated load is within 10 cm after 4.1 s at 95 %, the
real one after 8.4 s (29 stops, raw angle).

"Return" ends at the release point but first passes it by the full braking distance and
then drives back without a button pressed. Both need access
to the crane's speed control, a rope angle signal and a safety review.

## Limits
- The zone is along one axis at a time and has one width for all speeds and loads.
- The measured sway includes noise of the angle sensor.
- Most stops are short. Only 6 long ones with sway control on: too few for a conclusion.
- The log has one sample per 0.3 s; at top speed that is about 16 cm of travel.
- The fitted delay is negative with sway control on. It absorbs something not yet
  understood (possibly log timing), so do not read it as a physical delay.
- The feedback model is confirmed only in simulation, not on a real crane.
- The method was developed on this same data set. Confirm it on a new recording.

## Next measurement
Needs permission and a safety-trained operator. The logger never sends commands.

1. Record at 50 ms or faster: `python logging/log_crane.py opc.tcp://HOST:PORT run1.csv --period 50`.
   Check the measured period printed at the end. If it stays near 300 ms, ask the
   crane contact whether the server allows faster sampling.
2. Keep hoisting still. Note load, hook height and sling length for each series.
3. Sway control on, for bridge and trolley, both directions, away from the end zones:

| Release | Repeats per axis |
|---|---|
| After 6 s at full speed | 10 |
| After 6 s at half speed | 5 |
| During acceleration (press 1, 2 and 3 s) | 5 each |
| Two presses, 1 s apart, then release | 5 |

   That is 35 per axis, 70 in total. After each release wait 10 s without pressing.
4. Repeat the full-speed series at a second hook height, at least 1 m different.
5. Keep one whole series unused for the final test.
