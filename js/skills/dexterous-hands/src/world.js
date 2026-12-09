// The simulated world of one scene: the operator-sized hand as a physical proxy, and the task's objects.
//
// The palm follows its target pose through a force- and torque-capped spring-damper applied as an external wrench;
// the fingers follow joint targets through force-limited position servos. The hand never passes through objects: when
// the tracked hand goes "inside" an object, the simulated hand stops at the surface and the gap becomes a bounded
// squeezing force. There is no grasp assist of any kind.
//
// A tick is 20 ms (10 physics steps of 2 ms). Its input is one row of 28 numbers: palm position (3), palm quaternion
// [w, x, y, z] (4) and the 21 finger joint targets. Between two rows the targets move linearly (the quaternion by a
// normalised linear blend). Every number this file computes from a row uses + - * / and square roots only, or runs
// inside MuJoCo, so a row log replays bit for bit on every machine with the same MuJoCo build.

import { fnv64 } from './hash.js';
import { NQ, PREFIX } from './hand.js';

export const TICK_S = 0.02;
export const SUBSTEPS = 10;
export const ROW = 3 + 4 + NQ; // 28
export const PALM = { kp: 400, fmax: 25, kr: 6, tmax: 1.5 };
const STATE = 'mjSTATE_PHYSICS';
const COS25 = 0.9063077870366499;
export const HOLD_TICKS = 25; // relocate: the can stays inside the target for 0.5 s

export class HandWorld {
  /** perturb: { friction, mass } multipliers (1 = the scene as drawn). */
  constructor(mj, xml, scene, perturb = null) {
    this.mj = mj;
    this.scene = scene;
    this.xml = xml;
    const m = (this.m = mj.MjModel.from_xml_string(xml));
    const id = (type, name) => mj.mj_name2id(m, mj.mjtObj[type].value, name);
    this.palm = id('mjOBJ_BODY', `${PREFIX}palm`);
    const root = id('mjOBJ_JOINT', `${PREFIX}root`);
    if (this.palm < 0 || root < 0) throw new Error('the scene has no hand');
    if (m.nu !== NQ) throw new Error(`the hand has ${m.nu} actuators, not ${NQ}`);
    this.rootQ = m.jnt_qposadr[root];
    this.rootV = m.jnt_dofadr[root];
    this.handQ = Array.from({ length: NQ }, (_, a) => m.jnt_qposadr[m.actuator_trnid[2 * a]]);
    this.obj = id('mjOBJ_BODY', 'obj');
    this.door = id('mjOBJ_BODY', 'door');
    this.target = id('mjOBJ_SITE', 'target');
    const jq = (n) => { const j = id('mjOBJ_JOINT', n); return j < 0 ? -1 : m.jnt_qposadr[j]; };
    this.objFreeV = (() => { const j = id('mjOBJ_JOINT', 'obj_free'); return j < 0 ? -1 : m.jnt_dofadr[j]; })();
    this.doorQ = jq('door_hinge');
    this.handleQ = jq('handle_hinge');
    this.latch = id('mjOBJ_EQUALITY', 'latch');
    // hand bodies and geoms
    const isHand = new Uint8Array(m.nbody);
    for (let b = 1; b < m.nbody; b++) { let x = b; while (x > 0) { if (x === this.palm) { isHand[b] = 1; break; } x = m.body_parentid[x]; } }
    this.isHandBody = isHand;
    this.isHandGeom = new Uint8Array(m.ngeom);
    for (let g = 0; g < m.ngeom; g++) this.isHandGeom[g] = isHand[m.geom_bodyid[g]];
    if (perturb) this._perturb(perturb);
    let mass = 0;
    for (let b = 0; b < m.nbody; b++) if (isHand[b]) mass += m.body_mass[b];
    const I = m.body_inertia, p3 = 3 * this.palm;
    const inertia = Math.max(I[p3], I[p3 + 1], I[p3 + 2]) + 0.0015;
    this.kd = 2 * Math.sqrt(PALM.kp * mass);
    this.kdr = 2 * Math.sqrt(PALM.kr * inertia);
    this.lo = Array.from({ length: NQ }, (_, a) => m.actuator_ctrlrange[2 * a]);
    this.hi = Array.from({ length: NQ }, (_, a) => m.actuator_ctrlrange[2 * a + 1]);
    this.d = new mj.MjData(m);
    this.qneg = new mj.DoubleBuffer(4);
    this.qerr = new mj.DoubleBuffer(4);
    this.vel = new mj.DoubleBuffer(3);
    this.spec = mj.mjtState[STATE].value;
    this.stateBuf = new mj.DoubleBuffer(mj.mj_stateSize(m, this.spec));
    this.reset();
  }

  _perturb({ friction = 1, mass = 1 }) {
    const m = this.m;
    for (let g = 0; g < m.ngeom; g++) m.geom_friction[3 * g] *= friction;
    for (const b of [this.obj, this.door]) {
      if (b < 0) continue;
      m.body_mass[b] *= mass;
      for (let k = 0; k < 3; k++) m.body_inertia[3 * b + k] *= mass;
    }
  }

  dispose() {
    for (const x of [this.qneg, this.qerr, this.vel, this.stateBuf, this.d, this.m]) x.delete();
  }

  reset() {
    const { mj, m, d } = this, s = this.scene.start;
    mj.mj_resetData(m, d);
    for (let k = 0; k < 3; k++) d.qpos[this.rootQ + k] = s.pos[k];
    for (let k = 0; k < 4; k++) d.qpos[this.rootQ + 3 + k] = s.quat[k];
    for (let a = 0; a < NQ; a++) { d.qpos[this.handQ[a]] = 0; d.ctrl[a] = 0; }
    mj.mj_forward(m, d);
    this.row = [...s.pos, ...s.quat, ...Array(NQ).fill(0)];
    this.ticks = 0;
    this.unstable = false;
    this.maxPen = 0;
    this.tickPen = 0;
    this.hold = 0;
  }

  /** The start row (the hand as the scene places it). */
  startRow() { const s = this.scene.start; return [...s.pos, ...s.quat, ...Array(NQ).fill(0)]; }

  /** Palm position and quaternion now. */
  palmPose() {
    const d = this.d, b = this.palm;
    return { pos: [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]], quat: [d.xquat[4 * b], d.xquat[4 * b + 1], d.xquat[4 * b + 2], d.xquat[4 * b + 3]] };
  }

  /** A row as the world takes it (cleaning a clean row changes nothing): finite, unit quaternion, finger targets clamped to their ranges. Null if not finite. */
  cleanRow(row) {
    if (!row || row.length !== ROW) return null;
    for (let k = 0; k < ROW; k++) if (typeof row[k] !== 'number' || !Number.isFinite(row[k])) return null;
    const out = Array.from(row);
    const n = Math.sqrt(out[3] * out[3] + out[4] * out[4] + out[5] * out[5] + out[6] * out[6]);
    if (!(n > 0.5 && n < 2)) return null;
    if (Math.abs(n - 1) > 1e-9) for (let k = 3; k < 7; k++) out[k] /= n; // a clean row stays as it is

    for (let a = 0; a < NQ; a++) out[7 + a] = Math.min(this.hi[a], Math.max(this.lo[a], out[7 + a]));
    return out;
  }

  _wrench(p, q) {
    const { mj, d } = this, b = this.palm, v0 = this.rootV;
    let fx = PALM.kp * (p[0] - d.xpos[3 * b]) - this.kd * d.qvel[v0];
    let fy = PALM.kp * (p[1] - d.xpos[3 * b + 1]) - this.kd * d.qvel[v0 + 1];
    let fz = PALM.kp * (p[2] - d.xpos[3 * b + 2]) - this.kd * d.qvel[v0 + 2];
    let n = Math.sqrt(fx * fx + fy * fy + fz * fz);
    if (n > PALM.fmax) { const k = PALM.fmax / n; fx *= k; fy *= k; fz *= k; }
    const xq = [d.xquat[4 * b], d.xquat[4 * b + 1], d.xquat[4 * b + 2], d.xquat[4 * b + 3]];
    mj.mju_negQuat(this.qneg, xq);
    mj.mju_mulQuat(this.qerr, q, Array.from(this.qneg.GetView()));
    const e = Array.from(this.qerr.GetView());
    if (e[0] < 0) for (let k = 0; k < 4; k++) e[k] = -e[k];
    mj.mju_quat2Vel(this.vel, e, 1.0);
    const ax = this.vel.GetView();
    // angular velocity: qvel holds it in the body frame; rotate it to the world with xmat (row-major)
    const R = d.xmat, r = 9 * b, wl = [d.qvel[v0 + 3], d.qvel[v0 + 4], d.qvel[v0 + 5]];
    const w = [R[r] * wl[0] + R[r + 1] * wl[1] + R[r + 2] * wl[2], R[r + 3] * wl[0] + R[r + 4] * wl[1] + R[r + 5] * wl[2],
      R[r + 6] * wl[0] + R[r + 7] * wl[1] + R[r + 8] * wl[2]];
    let tx = PALM.kr * ax[0] - this.kdr * w[0], ty = PALM.kr * ax[1] - this.kdr * w[1], tz = PALM.kr * ax[2] - this.kdr * w[2];
    n = Math.sqrt(tx * tx + ty * ty + tz * tz);
    if (n > PALM.tmax) { const k = PALM.tmax / n; tx *= k; ty *= k; tz *= k; }
    const x = d.xfrc_applied, o = 6 * b;
    x[o] = fx; x[o + 1] = fy; x[o + 2] = fz; x[o + 3] = tx; x[o + 4] = ty; x[o + 5] = tz;
  }

  _mechanisms() {
    if (this.latch < 0) return;
    const d = this.d, locked = d.qpos[this.handleQ] < 0.35 && d.qpos[this.doorQ] < 0.03;
    d.eq_active[this.latch] = locked ? 1 : 0;
  }

  /** One tick toward `row` (already cleaned). Returns the deepest penetration of the tick (m). */
  step(row) {
    const { mj, m, d } = this, r0 = this.row;
    let pen = 0;
    for (let i = 0; i < SUBSTEPS; i++) {
      const a = (i + 1) / SUBSTEPS;
      const p = [r0[0] + a * (row[0] - r0[0]), r0[1] + a * (row[1] - r0[1]), r0[2] + a * (row[2] - r0[2])];
      let s = r0[3] * row[3] + r0[4] * row[4] + r0[5] * row[5] + r0[6] * row[6] < 0 ? -1 : 1;
      const q = [0, 0, 0, 0];
      for (let k = 0; k < 4; k++) q[k] = r0[3 + k] + a * (s * row[3 + k] - r0[3 + k]);
      const qn = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
      for (let k = 0; k < 4; k++) q[k] /= qn;
      for (let j = 0; j < NQ; j++) d.ctrl[j] = r0[7 + j] + a * (row[7 + j] - r0[7 + j]);
      this._wrench(p, q);
      this._mechanisms();
      mj.mj_step(m, d);
      const w = d.warning.get(mj.mjtWarning.mjWARN_BADQACC.value);
      if (w.number > 0) this.unstable = true;
      w.delete();
      const pn = this.penetration();
      if (pn > pen) pen = pn;
    }
    this.row = row;
    this.ticks++;
    if (this.target >= 0) this.hold = this._dist() < 0.05 ? this.hold + 1 : 0;
    this.tickPen = pen;
    if (pen > this.maxPen) this.maxPen = pen;
    return pen;
  }

  /** Deepest contact penetration now (m, 0 when none). */
  penetration() {
    const d = this.d, n = d.ncon;
    if (!n) return 0;
    let min = 0;
    const con = d.contact;
    try {
      for (let k = 0; k < n; k++) { const c = con.get(k); if (c.dist < min) min = c.dist; c.delete(); }
    } finally { con.delete(); }
    return -min;
  }

  /** Hand-object contacts now: [{ geom, other, force }] for the display (force: normal force, N). */
  handContacts(buf) {
    const { mj, m, d } = this, out = [], n = d.ncon;
    if (!n) return out;
    const con = d.contact;
    try {
      for (let k = 0; k < n; k++) {
        const c = con.get(k), g1 = c.geom1, g2 = c.geom2;
        c.delete();
        const h1 = this.isHandGeom[g1], h2 = this.isHandGeom[g2];
        if (h1 === h2) continue;
        mj.mj_contactForce(m, d, k, buf);
        out.push({ geom: h1 ? g1 : g2, other: h1 ? g2 : g1, force: Math.abs(buf.GetView()[0]) });
      }
    } finally { con.delete(); }
    return out;
  }

  /** The task's progress now: { success, ...measures }. */
  progress() {
    const d = this.d, task = this.scene.task;
    if (task === 'relocate') return { success: this.hold >= HOLD_TICKS, dist: this._dist(), hold: this.hold };
    if (task === 'flip_mug') {
      const up = d.xmat[9 * this.obj + 8], v = this.objFreeV;
      const speed = Math.sqrt(d.qvel[v] * d.qvel[v] + d.qvel[v + 1] * d.qvel[v + 1] + d.qvel[v + 2] * d.qvel[v + 2]);
      const low = d.xpos[3 * this.obj + 2] < 0.02;
      return { success: up > COS25 && speed < 0.05 && low, up };
    }
    const angle = d.qpos[this.doorQ];
    return { success: angle > 0.6, angle, handle: d.qpos[this.handleQ] };
  }

  _dist() {
    const d = this.d, o = 3 * this.obj, t = 3 * this.target;
    const dx = d.xpos[o] - d.site_xpos[t], dy = d.xpos[o + 1] - d.site_xpos[t + 1], dz = d.xpos[o + 2] - d.site_xpos[t + 2];
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }

  /** The physics state now (time, qpos, qvel, act, ...) as a copy. */
  state() {
    this.mj.mj_getState(this.m, this.d, this.stateBuf, this.spec);
    return Float64Array.from(this.stateBuf.GetView());
  }

  hash() { return fnv64([this.state()]); }

  /** qpos copy (for drawing). */
  qpos() { return Float64Array.from(this.d.qpos); }
}
