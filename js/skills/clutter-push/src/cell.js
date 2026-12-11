import { fnv64 } from './hash.js';

const STATE = 'mjSTATE_INTEGRATION';
// crate_hits: a tick counts when a robot-vs-crate/table contact pushes harder than this (N), unless rules.crate_hit_force
export const CRATE_HIT_FORCE = 75;

/** The crate's yaw cosine and sine from its quaternion with exact arithmetic (no Math.cos). */
export function yawCosSin(c) {
  const q = c.quat;
  if (Array.isArray(q) && q.length === 4 && q.every(Number.isFinite) && q[1] === 0 && q[2] === 0) {
    const n = q[0] * q[0] + q[3] * q[3];
    if (n > 0.5 && n < 2) return [(q[0] * q[0] - q[3] * q[3]) / n, (2 * q[0] * q[3]) / n];
  }
  if (!c.yaw) return [1, 0];
  return [Math.cos(c.yaw), Math.sin(c.yaw)];
}

/** The arm's joint speed limits (rad/s, 6 numbers) of a scene config, from `control.max_joint_speed` (6 numbers, or one
 * for every joint); null when the config has none (no limit). */
export function jointSpeeds(cfg) {
  const v = (cfg && cfg.control || {}).max_joint_speed;
  if (v === undefined || v === null) return null;
  const a = Array.isArray(v) ? v.map(Number) : Array(6).fill(Number(v));
  if (a.length !== 6 || !a.every((x) => Number.isFinite(x) && x > 0)) throw new Error(`control.max_joint_speed must be a number above 0 or 6 of them, got ${JSON.stringify(v)}`);
  return a;
}

/** A row's 6 arm targets as a speed-limited arm takes them: each clamped to its `ranges[k]` ([lo, hi] or null), then
 * at most `speeds[k] * tickS` from `prev[k]` (the targets in force). The grip and anything after it are unchanged. */
export function limitTargets(prev, row, speeds, tickS, ranges) {
  const out = Array.from(row);
  for (let k = 0; k < 6; k++) {
    const r = ranges && ranges[k];
    let x = r ? Math.min(r[1], Math.max(r[0], out[k])) : out[k];
    const dq = speeds[k] * tickS;
    x = Math.min(prev[k] + dq, Math.max(prev[k] - dq, x));
    out[k] = x === 0 ? 0 : x;
  }
  return out;
}

/** The clutter-push cell: the UR10e arm with its 2-finger gripper, the table, the crate and one layer of parts, one of
 * them the target (`meta.push`). */
export class Cell {
  constructor(mj, model, scene) {
    this.mj = mj;
    this.m = model;
    this.d = new mj.MjData(model);
    this.scene = scene;
    const M = (this.meta = scene.meta);
    this.cfg = M.config;
    this.R = M.robot;
    this.push = M.push || null;
    this.n = M.parts.length;
    this.active = new Uint8Array(this.n);
    this.stateSpec = mj.mjtState[STATE].value;
    this.nstate = mj.mj_stateSize(model, this.stateSpec);
    this.stateBuf = new mj.DoubleBuffer(this.nstate);
    this.bodyPart = new Int32Array(M.nbody).fill(-1);
    for (const p of M.parts) this.bodyPart[p.body] = p.i;
    this.isLeft = new Uint8Array(M.nbody);
    this.isRight = new Uint8Array(M.nbody);
    this.isGrip = new Uint8Array(M.nbody);
    for (const b of this.R.pad_left) this.isLeft[b] = 1;
    for (const b of this.R.pad_right) this.isRight[b] = 1;
    for (const b of this.R.gripper_bodies) this.isGrip[b] = 1;
    const m = model;
    this.hulls = M.parts.map((p) => p.hull_geoms.map((g) => {
      const mesh = m.geom_dataid[g];
      const a = m.mesh_vertadr[mesh], k = m.mesh_vertnum[mesh];
      return { g, v: Float32Array.from(m.mesh_vert.subarray(3 * a, 3 * (a + k))) };
    }));
    const c = M.crate, [cs, sn] = yawCosSin(c);
    this.crate = { kind: 'bin', x: c.pos[0], y: c.pos[1], cos: cs, sin: sn,
                   ix: c.inner_half[0], iy: c.inner_half[1], floor: c.floor_z, rim: c.rim_z };
    this.ticks = 0;
    this.floorGeom = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, 'table');
    this.crateBody = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, 'crate');
    this.isRobot = new Uint8Array(M.nbody);
    for (const b of this.R.robot_bodies || []) this.isRobot[b] = 1;
    this.forceBuf = new mj.DoubleBuffer(6);
    for (let i = 0; i < this.n; i++) this._setPart(i, false);
  }

  static create(mj, files, scene) {
    const vfs = new mj.MjVFS();
    const entries = files instanceof Map ? files.entries() : Object.entries(files);
    for (const [p, bytes] of entries) if (p.endsWith('.stl')) vfs.addBuffer(p, bytes);
    const model = mj.MjModel.from_xml_string(scene.xml, vfs);
    vfs.delete();
    return new Cell(mj, model, scene);
  }

  dispose() {
    this.forceBuf.delete();
    this.stateBuf.delete();
    this.d.delete();
    this.m.delete();
  }

  reset() {
    const { mj, m, d, R } = this;
    mj.mj_resetData(m, d);
    R.arm_joints_qpos.forEach((a, k) => { d.qpos[a] = R.q0[k]; });
    for (let i = 0; i < this.n; i++) this._setPart(i, false);
    this.setCtrl([...R.q0, 0]);
    this.ticks = 0;
    mj.mj_forward(m, d);
  }

  setCtrl(ctrl) {
    const { d, R } = this;
    for (let k = 0; k < 6; k++) d.ctrl[R.arm_actuators[k]] = ctrl[k];
    d.ctrl[R.gripper_actuator] = ctrl[6] * this.cfg.control.gripper_ctrl_max;
  }

  ctrl() {
    const { d, R } = this;
    return [...R.arm_actuators.map((a) => d.ctrl[a]), d.ctrl[R.gripper_actuator] / this.cfg.control.gripper_ctrl_max];
  }

  /** The actuator ranges of the 6 arm targets ([lo, hi], or null where the actuator is not limited). */
  armRanges() {
    const { m, R } = this, cr = m.actuator_ctrlrange, on = m.actuator_ctrllimited;
    return R.arm_actuators.map((a) => (on[a] ? [cr[2 * a], cr[2 * a + 1]] : null));
  }

  // A row's arm targets move at most control.max_joint_speed x tick_s from the targets in force (limitTargets). Scenes
  // without the setting take the row as it is.
  limitRow(ctrl) {
    if (this._speeds === undefined) this._speeds = jointSpeeds(this.cfg);
    if (!this._speeds) return ctrl;
    const { d, R } = this;
    return limitTargets(R.arm_actuators.map((a) => d.ctrl[a]), ctrl, this._speeds, this.meta.tick_s, this.armRanges());
  }

  step(ctrl) {
    if (ctrl) this.setCtrl(this.limitRow(ctrl));
    const { mj, m, d } = this;
    // resets: MuJoCo's automatic reset on a diverged state (time jumps back); a try ends in physics_error on one
    for (let k = 0; k < this.meta.substeps; k++) {
      const t0 = d.time;
      mj.mj_step(m, d);
      if (!(d.time > t0)) this.resets = (this.resets || 0) + 1;
    }
    this.ticks++;
  }

  _setPart(i, on) {
    const { m } = this;
    const p = this.meta.parts[i];
    for (const g of p.hull_geoms) { m.geom_contype[g] = on ? 1 : 0; m.geom_conaffinity[g] = on ? 1 : 0; }
    m.body_contype[p.body] = on ? 1 : 0;
    m.body_conaffinity[p.body] = on ? 1 : 0;
    m.body_gravcomp[p.body] = on ? 0 : 1;
    this.active[i] = on ? 1 : 0;
  }

  spawn(i, pos, quat, forward = true) {
    const { d } = this;
    const p = this.meta.parts[i];
    this._setPart(i, true);
    for (let k = 0; k < 3; k++) d.qpos[p.qpos + k] = pos[k];
    for (let k = 0; k < 4; k++) d.qpos[p.qpos + 3 + k] = quat[k];
    for (let k = 0; k < 6; k++) d.qvel[p.dof + k] = 0;
    if (forward) this.mj.mj_forward(this.m, this.d);
  }

  maxPartSpeed() {
    const v = this.d.qvel, P = this.meta.parts;
    let m2 = 0;
    for (let i = 0; i < this.n; i++) {
      if (!this.active[i]) continue;
      const k = P[i].dof, s2 = v[k] * v[k] + v[k + 1] * v[k + 1] + v[k + 2] * v[k + 2];
      if (s2 > m2) m2 = s2;
    }
    return Math.sqrt(m2);
  }

  snapshot() {
    this.mj.mj_getState(this.m, this.d, this.stateBuf, this.stateSpec);
    return { state: Float64Array.from(this.stateBuf.GetView()), active: Uint8Array.from(this.active), ticks: this.ticks };
  }

  restore(s) {
    const { mj, m, d } = this;
    for (let i = 0; i < this.n; i++) this._setPart(i, !!s.active[i]);
    mj.mj_setState(m, d, s.state, this.stateSpec);
    this.ticks = s.ticks;
    mj.mj_forward(m, d);
  }

  hash() {
    this.mj.mj_getState(this.m, this.d, this.stateBuf, this.stateSpec);
    const st = this.stateBuf.GetView();
    return fnv64([new Uint8Array(st.buffer, st.byteOffset, st.byteLength), this.active]);
  }

  partZ(i) { return this.d.xpos[3 * this.meta.parts[i].body + 2]; }

  /** True while part i's centre is inside the crate's walls, from the floor (-0.01 m) to rim + rules.inside_above_rim. */
  inside(i) {
    const b = this.meta.parts[i].body, x = this.d.xpos, c = this.crate, r = this.cfg.rules;
    const dx = x[3 * b] - c.x, dy = x[3 * b + 1] - c.y, z = x[3 * b + 2];
    const lx = c.cos * dx + c.sin * dy, ly = -c.sin * dx + c.cos * dy;
    return Math.abs(lx) <= c.ix && Math.abs(ly) <= c.iy && z >= c.floor - 0.01 && z <= c.rim + r.inside_above_rim;
  }

  bottomZ(i) {
    const { d } = this;
    let lo = Infinity;
    for (const { g, v } of this.hulls[i]) {
      const p = 3 * g, R = 9 * g;
      const x2 = d.geom_xmat[R + 6], y2 = d.geom_xmat[R + 7], z2 = d.geom_xmat[R + 8], oz = d.geom_xpos[p + 2];
      for (let k = 0; k < v.length; k += 3) {
        const z = oz + x2 * v[k] + y2 * v[k + 1] + z2 * v[k + 2];
        if (z < lo) lo = z;
      }
    }
    return lo;
  }

  /** Contacts of one tick. `touch[i]`: part i touches a gripper body. For the part `target`: `left`, `right` (a left or
   * right finger pad touches it) and `squeeze`, the cosine between the pads' contact normals pointing into it (-1:
   * pressed from opposite sides, 1: from the same side; 1 when a side has no contact). `crateF`: the largest normal
   * force (N) of a robot-vs-crate/table contact. */
  contacts(target = -1) {
    const { m, d, n } = this;
    const touch = new Uint8Array(n), rob = this.isRobot, crate = this.crateBody, table = this.floorGeom;
    const L = [0, 0, 0], R = [0, 0, 0];
    let left = false, right = false, crateF = 0;
    const con = d.contact;
    try {
      for (let k = 0, nc = d.ncon; k < nc; k++) {
        const c = con.get(k);
        const g1 = c.geom1, g2 = c.geom2, b1 = m.geom_bodyid[g1], b2 = m.geom_bodyid[g2], ea = c.efc_address;
        const i1 = this.bodyPart[b1], i2 = this.bodyPart[b2];
        let nrm = null;
        if (target >= 0 && ((i1 === target && (this.isLeft[b2] || this.isRight[b2])) || (i2 === target && (this.isLeft[b1] || this.isRight[b1])))) {
          // frame[0..2]: the normal from geom1 to geom2; turned to point into the target
          const f = c.frame, sg = i2 === target ? 1 : -1;
          nrm = [sg * f[0], sg * f[1], sg * f[2]];
        }
        c.delete();
        if (ea >= 0 && ((rob[b1] && (b2 === crate || g2 === table)) || (rob[b2] && (b1 === crate || g1 === table)))) {
          this.mj.mj_contactForce(m, d, k, this.forceBuf);
          const fz = Math.abs(this.forceBuf.GetView()[0]);
          if (fz > crateF) crateF = fz;
        }
        if (i1 >= 0 && this.active[i1] && this.isGrip[b2]) touch[i1] = 1;
        if (i2 >= 0 && this.active[i2] && this.isGrip[b1]) touch[i2] = 1;
        if (nrm) {
          const pad = i1 === target ? b2 : b1;
          const acc = this.isLeft[pad] ? L : R;
          if (this.isLeft[pad]) left = true; else right = true;
          acc[0] += nrm[0]; acc[1] += nrm[1]; acc[2] += nrm[2];
        }
      }
    } finally {
      con.delete();
    }
    let squeeze = 1;
    if (left && right) {
      const a = Math.sqrt(L[0] * L[0] + L[1] * L[1] + L[2] * L[2]), b = Math.sqrt(R[0] * R[0] + R[1] * R[1] + R[2] * R[2]);
      if (a > 0 && b > 0) squeeze = (L[0] * R[0] + L[1] * R[1] + L[2] * R[2]) / (a * b);
    }
    return { touch, left, right, squeeze, crateF };
  }

  gripClosed() {
    return this.d.qpos[this.R.driver_qpos] >= this.cfg.control.closed_driver;
  }

  /** What the rules read in one tick (`t`: try time, s). `com`: every part's centre of mass (3 per part, world);
   * `inside`; for the target `T`: its body position `pos`, rotation `mat` (row-major 3x3) and velocity `vel` (6:
   * linear in world, angular in the body frame); the gripper contacts (`contacts(T)`); the tool point, the arm joints
   * and MuJoCo's reset count. */
  tick(t, T = -1, giveUp = false) {
    const { n, d } = this, P = this.meta.parts;
    const com = new Float64Array(3 * n), inside = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      const b = 3 * P[i].body;
      com[3 * i] = d.xipos[b]; com[3 * i + 1] = d.xipos[b + 1]; com[3 * i + 2] = d.xipos[b + 2];
      inside[i] = this.active[i] && this.inside(i) ? 1 : 0;
    }
    const k = this.contacts(T);
    let pos = null, mat = null, vel = null;
    if (T >= 0) {
      const b = P[T].body, dof = P[T].dof;
      pos = Array.from(d.xpos.subarray(3 * b, 3 * b + 3));
      mat = Array.from(d.xmat.subarray(9 * b, 9 * b + 9));
      vel = Array.from(d.qvel.subarray(dof, dof + 6));
    }
    const R = this.R, s3 = 3 * R.tcp_site, q = new Float64Array(6);
    for (let j = 0; j < 6; j++) q[j] = d.qpos[R.arm_joints_qpos[j]];
    const tcp = [d.site_xpos[s3], d.site_xpos[s3 + 1], d.site_xpos[s3 + 2]];
    return { t, com, inside, pos, mat, vel, touch: k.touch, left: k.left, right: k.right, squeeze: k.squeeze,
             crateF: k.crateF, giveUp, tcp, q, resets: this.resets || 0 };
  }

  proprio() {
    const { d, R } = this;
    return { q: R.arm_joints_qpos.map((a) => d.qpos[a]), grip: Math.min(1, Math.max(0, d.qpos[R.driver_qpos] / 0.8)) };
  }

  tcp() {
    const s = this.R.tcp_site, d = this.d;
    return { pos: Array.from(d.site_xpos.subarray(3 * s, 3 * s + 3)), mat: Array.from(d.site_xmat.subarray(9 * s, 9 * s + 9)) };
  }

  activeParts() {
    const out = [];
    for (let i = 0; i < this.n; i++) if (this.active[i]) out.push(i);
    return out;
  }

  monitorOptions(target) {
    const r = this.cfg.rules;
    return { target, push: this.push, rules: r, tryS: r.try_s,
             crateHitForce: Number.isFinite(r.crate_hit_force) ? r.crate_hit_force : CRATE_HIT_FORCE };
  }
}
