const test = require("node:test");
const assert = require("node:assert");
const { simulate, metrics, simc } = require("../sim.js");
const base = { kp: 3, ti: 20, td: 0, gain: 1, tau: 20, theta: 3, setpoint: 50, load: 0, noise: 0, time: 200, antiWindup: true };

test("P only leaves the textbook offset", () => {
  const r = simulate({ ...base, ti: 0, kp: 1.5 });
  assert.ok(Math.abs(r.pv.at(-1) - (50 * 1.5) / 2.5) < 0.01);
});
test("I removes the offset, also after a load change", () => {
  const r = simulate({ ...base, load: 20 });
  assert.ok(Math.abs(r.pv.at(-1) - 50) < 0.1);
});
test("SIMC settings settle with little overshoot", () => {
  for (const plant of [{ gain: 1, tau: 20, theta: 3 }, { gain: 2, tau: 10, theta: 2 }, { gain: 0.8, tau: 40, theta: 5 }]) {
    const p = { ...base, ...plant, time: 400 };
    const m = metrics(simulate({ ...p, ...simc(p) }), 50);
    assert.ok(m.overshoot < 10 && m.settling !== null, JSON.stringify([plant, m]));
  }
});
test("too much gain oscillates and is reported as not settled", () => {
  assert.strictEqual(metrics(simulate({ ...base, kp: 15 }), 50).settling, null);
});
test("anti-windup lowers the overshoot when the output saturates", () => {
  const p = { ...base, setpoint: 85, ti: 8 };
  const on = metrics(simulate(p), 85), off = metrics(simulate({ ...p, antiWindup: false }), 85);
  assert.ok(on.overshoot < off.overshoot - 3, JSON.stringify([on, off]));
});
test("output stays inside 0-100", () => {
  const r = simulate({ ...base, kp: 15, td: 5, noise: 2 });
  assert.ok(Math.min(...r.out) >= 0 && Math.max(...r.out) <= 100);
});
