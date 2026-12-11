export const FAILURES = ['lifted', 'pinched', 'dropped', 'disturbed', 'timed_out'];
// a try that ends in a diverged simulation (MuJoCo reset itself); no verdict on the player
export const PHYSICS_ERROR = 'physics_error';
export const OUTCOMES = ['success', ...FAILURES];

// The rule settings of a scene (meta.config.rules) when a key is missing.
export const RULE_DEFAULTS = {
  try_s: 60, pos_tol: 0.05, yaw_tol: 0.1, flat_tol: 0.2, hold_s: 0.5, rest_speed: 0.02, rest_spin: 0.3,
  lift_dz: 0.015, pinch_cos: -0.5, disturb_m: 0.03, table_hit_force: 75,
};

/** cos(x) by its Taylor series: only + - * /, so every JavaScript engine gives the same bits (Math.cos may not). */
export function cosSeries(x) {
  const x2 = x * x;
  let term = 1, sum = 1;
  for (let k = 1; k <= 30; k++) {
    term = (-term * x2) / ((2 * k - 1) * (2 * k));
    sum += term;
  }
  return sum;
}

export function ruleSettings(rules) {
  const out = {};
  for (const [k, d] of Object.entries(RULE_DEFAULTS)) {
    const v = rules && rules[k] !== undefined && rules[k] !== null ? Number(rules[k]) : d;
    if (!Number.isFinite(v)) throw new Error(`rules.${k} must be a number`);
    out[k] = v;
  }
  return out;
}

/** Where the target stands against its goal, from one tick (`s.pos`, `s.mat`, `s.vel`) and the scene's `meta.push`:
 * `dx`, `dy` (the target's reference point minus the goal, m), `yawCos` (the cosine of `sym` x the yaw error, from
 * exact arithmetic), `up` (the z of the target's up axis, 1 = lying as at the start), `v2`, `w2` (squared linear and
 * angular speed). */
export function goalState(s, P) {
  const X = s.mat, c = P.ref, a = P.axis, u = P.up, g = P.goal;
  const rx = s.pos[0] + X[0] * c[0] + X[1] * c[1] + X[2] * c[2];
  const ry = s.pos[1] + X[3] * c[0] + X[4] * c[1] + X[5] * c[2];
  const ax = X[0] * a[0] + X[1] * a[1] + X[2] * a[2], ay = X[3] * a[0] + X[4] * a[1] + X[5] * a[2];
  // z = (ax + i ay) * conj(goal), raised to the symmetry order: its angle is sym x the yaw error
  const zr = ax * g.cos + ay * g.sin, zi = ay * g.cos - ax * g.sin;
  let wr = zr, wi = zi;
  for (let k = 1; k < P.sym; k++) { const r = wr * zr - wi * zi; wi = wr * zi + wi * zr; wr = r; }
  const wn = Math.sqrt(wr * wr + wi * wi);
  const up = X[6] * u[0] + X[7] * u[1] + X[8] * u[2];
  const v = s.vel;
  return { dx: rx - g.x, dy: ry - g.y, yawCos: wn > 0 ? wr / wn : -1, up, wn,
           v2: v[0] * v[0] + v[1] * v[1] + v[2] * v[2], w2: v[3] * v[3] + v[4] * v[4] + v[5] * v[5] };
}

/** The verdict of one try, tick by tick. Failures are checked first, in this order: physics_error, pinched, lifted,
 * dropped, disturbed; then success; then timed_out at the time limit (or when the player gives up). */
export class PushMonitor {
  constructor(first, o) {
    this.o = o;
    this.target = o.target;
    this.P = o.push;
    if (!this.P) throw new Error('the scene has no push settings (meta.push)');
    if (this.target !== this.P.target) throw new Error(`the try's target ${this.target} is not the scene's ${this.P.target}`);
    const r = (this.r = ruleSettings(o.rules));
    this.tryS = Number.isFinite(o.tryS) ? o.tryS : r.try_s;
    const n = first.onTable.length;
    this.n = n;
    this.com0 = Float64Array.from(first.com);
    this.z0 = first.com[3 * this.target + 2];
    this.resets0 = first.resets || 0;
    const sym = Math.max(1, this.P.sym | 0);
    // the yaw test: sym x error within sym x yaw_tol (any yaw passes once sym x yaw_tol reaches pi)
    this.yawAny = sym * r.yaw_tol >= Math.PI;
    this.yawCos = this.yawAny ? -1 : cosSeries(sym * r.yaw_tol);
    this.upCos = r.flat_tol >= Math.PI ? -1 : cosSeries(r.flat_tol);
    this.okSince = null;
    this.lastTcp = first.tcp ? first.tcp.slice() : null;
    this.lastQ = first.q ? Float64Array.from(first.q) : null;
    this.tcpPath = 0;
    this.jointPath = 0;
    this.tableHits = 0;
    this.maxMove = 0;
    this.maxLift = 0;
    this.last = null;
  }

  update(s) {
    const o = this.o, r = this.r, T = this.target, n = this.n;
    if (s.tcp && this.lastTcp) {
      const a = this.lastTcp, b = s.tcp;
      this.tcpPath += Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    }
    if (s.tcp) this.lastTcp = s.tcp.slice();
    if (s.q && this.lastQ) for (let k = 0; k < 6; k++) this.jointPath += Math.abs(s.q[k] - this.lastQ[k]);
    if (s.q) this.lastQ = Float64Array.from(s.q);
    if (s.tableF > o.tableHitForce) this.tableHits++;
    const lift = s.com[3 * T + 2] - this.z0;
    if (lift > this.maxLift) this.maxLift = lift;
    let moved = -1, move2 = 0;
    for (let i = 0; i < n; i++) {
      if (i === T) continue;
      const dx = s.com[3 * i] - this.com0[3 * i], dy = s.com[3 * i + 1] - this.com0[3 * i + 1], dz = s.com[3 * i + 2] - this.com0[3 * i + 2];
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 > move2) { move2 = d2; moved = i; }
    }
    const move = Math.sqrt(move2);
    if (move > this.maxMove) this.maxMove = move;
    const g = (this.last = goalState(s, this.P));

    if ((s.resets || 0) !== this.resets0) return this._end(s, PHYSICS_ERROR, T, 'the simulation diverged and was reset');
    if (s.left && s.right && s.squeeze <= r.pinch_cos) return this._end(s, 'pinched', T, 'both finger pads pressed the target from opposite sides');
    if (lift > r.lift_dz) return this._end(s, 'lifted', T, `the target rose ${Math.round(1000 * lift)} mm`);
    for (let i = 0; i < n; i++) if (!s.onTable[i]) return this._end(s, 'dropped', i, i === T ? 'the target fell off the table' : `part ${i} fell off the table`);
    if (moved >= 0 && move2 > r.disturb_m * r.disturb_m)
      return this._end(s, 'disturbed', moved, `part ${moved} moved ${Math.round(1000 * move)} mm`);

    const at = g.dx * g.dx + g.dy * g.dy <= r.pos_tol * r.pos_tol && (this.yawAny || g.yawCos >= this.yawCos)
      && g.up >= this.upCos && g.v2 <= r.rest_speed * r.rest_speed && g.w2 <= r.rest_spin * r.rest_spin;
    if (at) {
      if (this.okSince === null) this.okSince = s.t;
      if (s.t - this.okSince >= r.hold_s - 1e-9) return this._end(s, 'success', T, 'the target rests on its goal');
    } else this.okSince = null;
    if (s.giveUp) return this._end(s, 'timed_out', T, 'gave up');
    if (s.t >= this.tryS - 1e-9) return this._end(s, 'timed_out', T, `${this.tryS} s`);
    return null;
  }

  _end(s, outcome, part, detail) {
    return { outcome, t: s.t, part: part === undefined ? null : part, detail, ...this.metrics() };
  }

  /** Per-try metrics: the tool point's path (m), the sum of |dq| of the 6 arm joints (rad), ticks of table hits, the
   * largest move of another part (m), the target's largest rise (m) and, at the last tick, its distance (m) and
   * yaw error (rad, modulo its symmetry) to the goal. */
  metrics() {
    const g = this.last, sym = Math.max(1, this.P.sym | 0);
    return { tcp_path_m: r6(this.tcpPath), joint_path_rad: r6(this.jointPath), table_hits: this.tableHits,
             max_move_m: r6(this.maxMove), max_lift_m: r6(Math.max(0, this.maxLift)),
             goal_dist_m: g ? r6(Math.sqrt(g.dx * g.dx + g.dy * g.dy)) : null,
             goal_yaw_rad: g && g.wn > 0 ? r6(Math.abs(Math.atan2(Math.sqrt(Math.max(0, 1 - g.yawCos * g.yawCos)), g.yawCos)) / sym) : null };
  }
}

function r6(x) { return Math.round(x * 1e6) / 1e6; }
