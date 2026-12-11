import { PushMonitor } from './rules.js';
import { f64ToB64, b64ToF64, b64encode, b64decode } from './hash.js';

export const CTRL = 7;

const FILL_DEFAULTS = { settle_max_ticks: 120, rest_speed: 0.01, rest_ticks: 6 };

/** The fill schedule of a scene (`meta.fill`, mode `place`): every part put at its pose at once, then the cell settles
 * until the parts are slower than `rest_speed` for `rest_ticks` ticks, or `settle_max_ticks` passed. */
export function fillPlan(meta) {
  const F = meta.fill || {}, S = F.spawns;
  const bad = () => new Error('scene fill schedule is malformed: recompose the scene with this vector-sim');
  if (F.mode !== 'place' || !Array.isArray(S)) throw bad();
  const seen = new Uint8Array(meta.parts.length);
  for (const s of S) {
    const ok = s && Number.isInteger(s.part) && s.part >= 0 && s.part < meta.parts.length && !seen[s.part]
      && Array.isArray(s.quat) && s.quat.length === 4 && Array.isArray(s.pos) && s.pos.length === 3
      && [...s.quat, ...s.pos].every(Number.isFinite);
    if (!ok) throw bad();
    seen[s.part] = 1;
  }
  const out = { mode: 'place', spawns: S };
  for (const [k, d] of Object.entries(FILL_DEFAULTS)) {
    const v = F[k] === undefined || F[k] === null ? d : F[k];
    if (!Number.isFinite(v)) throw new Error(`scene meta.fill.${k} is not a number`);
    out[k] = v;
  }
  out.settle_max_ticks = Math.min(1200, Math.max(1, Math.floor(out.settle_max_ticks)));
  out.rest_ticks = Math.min(out.settle_max_ticks, Math.max(1, Math.floor(out.rest_ticks)));
  return out;
}

/** One scene: the fill (scene generation), the checkpoint after it, and tries from that checkpoint. */
export class Episode {
  constructor(cell) {
    this.cell = cell;
    this.tries = 0;
    this.cur = null;
    this.lastTry = null;
    this.base = null;
    this.phase = 'new';
  }

  checkpoint() {
    if (!this.base) throw new Error('the scene is not filled yet');
    const { snap, tries } = this.base;
    return { state: f64ToB64(snap.state), active: b64encode(snap.active), ticks: snap.ticks, tries };
  }

  restoreCheckpoint(cp) {
    const snap = { state: b64ToF64(cp.state), active: Uint8Array.from(b64decode(cp.active)), ticks: cp.ticks };
    if (snap.state.length !== this.cell.nstate) throw new Error('checkpoint state size');
    if (snap.active.length !== this.cell.n) throw new Error('checkpoint active size');
    if (!Number.isInteger(cp.tries) || cp.tries < 0) throw new Error('checkpoint tries');
    if (cp.asleep !== undefined) throw new Error('checkpoint sleep state: this cell has no sleeping');
    this.cell.restore(snap);
    this.tries = cp.tries;
    this.cur = this.lastTry = null;
    this.base = { snap, tries: cp.tries };
    this.phase = 'ready';
    return this;
  }

  static restoreCheckpoint(cell, cp) {
    return new Episode(cell).restoreCheckpoint(cp);
  }

  beginFill() {
    const c = this.cell;
    c.reset();
    this.fill = { k: 0, rest: 0, F: fillPlan(c.meta), done: false, hold: [...c.meta.robot.q0, 0], outside: [] };
    this.tries = 0;
    this.phase = 'fill';
  }

  // One tick of the fill; true once it is done (`fill.outside`: the parts that ended outside the crate).
  fillStep() {
    const f = this.fill, c = this.cell, F = f.F;
    if (f.k === 0) {
      for (const s of F.spawns) c.spawn(s.part, s.pos, s.quat, false);
      c.mj.mj_forward(c.m, c.d);
    }
    c.step(f.hold);
    f.k++;
    f.rest = c.maxPartSpeed() < F.rest_speed ? f.rest + 1 : 0;
    if (f.rest < F.rest_ticks && f.k < F.settle_max_ticks) return false;
    for (let i = 0; i < c.n; i++) if (c.active[i] && !c.inside(i)) f.outside.push(i);
    f.hash = c.hash();
    f.done = true;
    this.phase = 'setup';
    return true;
  }

  sealSetup() {
    if (this.phase !== 'setup') return;
    const c = this.cell, snap = c.snapshot();
    c.restore(snap);
    this.base = { snap, tries: this.tries };
    this.phase = 'ready';
  }

  beginTry(target) {
    if (this.phase === 'setup') this.sealSetup();
    if (this.phase !== 'ready') throw new Error(`a try cannot start now (${this.phase})`);
    const c = this.cell;
    if (!(Number.isInteger(target) && target >= 0 && target < c.n && c.active[target])) throw new Error('the target is not a part in the crate');
    const first = c.tick(0, target);
    this.cur = { i: this.tries++, target, ticks: 0, verdict: null, mon: new PushMonitor(first, c.monitorOptions(target)) };
    this.phase = 'try';
    return this.cur;
  }

  stepTry(ctrl, giveUp = false) {
    const c = this.cell, cur = this.cur;
    if (!cur) throw new Error('no try under way');
    c.step(ctrl);
    cur.ticks++;
    const s = c.tick(cur.ticks * c.meta.tick_s, cur.target, giveUp);
    const v = cur.mon.update(s);
    if (v) {
      cur.verdict = { ...v, tick: cur.ticks };
      this.lastTry = cur;
      this.cur = null;
      this.phase = 'done';
    }
    return v;
  }
}
