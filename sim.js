// Closed loop of a PID and a first-order process with dead time. Pure functions, no DOM.
(function (root) {
  function simulate(p) {
    const dt = 0.1, n = Math.round(p.time / dt), delay = Math.round(p.theta / dt);
    const line = new Array(delay + 1).fill(0);
    const t = [], pv = [], out = [], sp = [];
    let y = 0, i = 0, d = 0, last = 0, seed = 1;
    const rand = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647 - 0.5; };
    for (let k = 0; k < n; k++) {
      const now = k * dt, r = now >= 1 ? p.setpoint : 0;
      const meas = y + p.noise * 2 * rand();
      const e = r - meas;
      // Derivative on the measurement, filtered: no kick when the setpoint moves.
      const tf = Math.max(dt, p.td / 10);
      d += ((-p.kp * p.td * (meas - last)) / dt - d) * (dt / (tf + dt));
      last = meas;
      const di = p.ti > 0 ? (p.kp * e * dt) / p.ti : 0;
      const want = p.kp * e + i + di + d;
      const u = Math.min(100, Math.max(0, want));
      const pushing = (want > u && di > 0) || (want < u && di < 0);
      if (!p.antiWindup || !pushing) i += di;
      line.push(u);
      const load = now >= p.time / 2 ? p.load : 0;
      y += ((p.gain * (line.shift() - load) - y) * dt) / p.tau;
      t.push(now); pv.push(y); out.push(u); sp.push(r);
    }
    return { t, pv, out, sp };
  }

  // Judged on the setpoint step only, before the load change at half time.
  function metrics(r, setpoint) {
    const half = Math.floor(r.t.length / 2), y = r.pv.slice(0, half);
    const over = Math.max(0, (Math.max(...y) / setpoint - 1) * 100);
    let k = half - 1;
    while (k >= 0 && Math.abs(y[k] - setpoint) <= 0.02 * setpoint) k--;
    return { overshoot: over, settling: k === half - 1 ? null : Math.max(0, r.t[k + 1] - 1) };
  }

  // SIMC PI rule with the closed-loop time constant equal to the dead time.
  function simc(p) {
    const th = Math.max(p.theta, 0.5);
    return { kp: p.tau / (p.gain * 2 * th), ti: Math.min(p.tau, 8 * th), td: 0 };
  }
  const api = { simulate, metrics, simc };
  if (typeof module !== "undefined") module.exports = api; else root.PidSim = api;
})(this);
