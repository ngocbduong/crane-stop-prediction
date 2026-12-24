// Replays the button history of the real stops through the measured crane of the trainer.
//   node replay_in_trainer.mjs <crane-trainer folder> <ilmatar_stops.csv>
import { readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";
const [folder, file] = process.argv.slice(2);
const load = (path) => import(pathToFileURL(`${folder}/src/sim/${path}`));
const { createAxis, stepAxis, predictStop } = await load("axis.js");
const { DRIVES } = await load("config.js");
const rows = readFileSync(file, "utf8").trim().split(/\r?\n/).slice(1).map((l) => l.split(",").map(Number));
const range = { min: -1e3, max: 1e3 };
const dt = 1 / 120;
const at = (v, q) => [...v].sort((a, b) => a - b)[Math.ceil(q * v.length) - 1];
for (const [name, drive] of Object.entries(DRIVES)) for (const on of [1, 0]) {
  const errors = [], times = []; let back = 0;
  for (const r of rows.filter((r) => r[2] === on)) {
    const [, axisNo, , , hook, , , travel] = r;
    const mode = { antiSway: on === 1, braking: false, drive };
    const axis = createAxis(0, axisNo === 1 ? "bridge" : "trolley"), history = r.slice(10), length = Math.max(0.3, 4.4 - hook);
    const fast = axisNo === 1 ? drive.bridge : drive.trolley;
    const steps = Math.round(history.length * 0.05 / dt);
    for (let i = 0; i < steps; i++) stepAxis(axis, history[Math.min(history.length - 1, Math.floor((i * dt) / 0.05))] * fast, range, length, 0, mode, dt);
    const start = axis.x;
    let last = 0, reverse = 0;
    for (let i = 0; i < 18 / dt; i++) {
      stepAxis(axis, 0, range, length, 0, mode, dt);
      if (Math.abs(axis.v) > 0.0005) last = (i + 1) * dt;
      reverse = Math.max(reverse, -Math.sign(r[3]) * axis.v);
    }
    times.push(last); if (reverse > 0.01) back++;
    errors.push(100 * Math.abs(axis.x - start - travel));
  }
  console.log(`${name.padEnd(9)} sway control ${on ? "on " : "off"} ${errors.length} stops, error cm: median ${at(errors, 0.5).toFixed(1)}, 95 % ${at(errors, 0.95).toFixed(1)}, max ${at(errors, 1).toFixed(1)}; last motion ${at(times, 0.5).toFixed(1)} s, reverses ${((100 * back) / times.length).toFixed(0)} %`);
}
