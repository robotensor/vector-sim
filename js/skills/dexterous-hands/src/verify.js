// Checks a play log: the replay must give the same world, every row must be the row its tracking frames give, and the
// play must hold up when friction and object mass change. Pure function of the job (no clock, no randomness).

import { Play, LOG_FORMAT, LIMIT_TICKS, PEN_MAX, AFTER_SUCCESS_TICKS } from './play.js';
import { FRAME } from './mapping.js';
import { ROW } from './world.js';
import { sceneProblem } from './tasks.js';
import { shapeProblem, shapeLength, NQ } from './hand.js';
import { b64ToF32, b64ToF64, b64ToI32, f32ToB64 } from './hash.js';

export const PERTURBS = [{ friction: 0.9, mass: 0.9 }, { friction: 0.9, mass: 1.1 }, { friction: 1.1, mass: 0.9 }, { friction: 1.1, mass: 1.1 }];
export const TOL = { pos: 1e-3, quat: 5e-3, joint: 0.02 };
export const RULES = { tracked_min: 0.8, robust_min: 0, pen_max: PEN_MAX, frame_ahead_ms: 120, frame_late_ms: 1500 };

const fail = (error, extra = {}) => ({ ok: false, error, ...extra });

/** Why a play's setup is unusable, or null. */
export function setupProblem(job) {
  const p = sceneProblem(job.scene);
  if (p) return p;
  const s = shapeProblem(job.shape);
  if (s) return s;
  if (typeof job.hand_length !== 'number' || Math.abs(shapeLength(job.shape) - job.hand_length) > 2e-4) return 'hand length does not match the hand shape';
  if (job.chirality !== 'right' && job.chirality !== 'left') return 'bad chirality';
  const c = job.cam;
  if (!c || !Number.isInteger(c.w) || !Number.isInteger(c.h) || c.w < 160 || c.h < 120 || c.w > 4096 || c.h > 4096) return 'bad camera size';
  // focal length of a 30..120 degree horizontal field of view
  const lo = (c.w / 2) / Math.tan(Math.PI / 3), hi = (c.w / 2) / Math.tan(Math.PI / 12);
  if (typeof c.f !== 'number' || !(c.f >= lo && c.f <= hi)) return 'bad camera focal length';
  return null;
}

function decode(log) {
  if (!log || log.format !== LOG_FORMAT) return { error: 'unknown log format' };
  const frames = typeof log.frames === 'string' ? b64ToF32(log.frames) : null;
  const nf = typeof log.nf === 'string' ? b64ToI32(log.nf) : null;
  const rows = typeof log.rows === 'string' ? b64ToF64(log.rows) : null;
  if (!frames || !nf || !rows) return { error: 'log arrays are not readable' };
  if (frames.length % FRAME) return { error: 'frames size' };
  const ticks = nf.length;
  if (!ticks) return { error: 'no ticks' };
  if (rows.length !== ROW * ticks) return { error: 'rows size' };
  if (!Array.isArray(log.events)) return { error: 'no clutch events' };
  return { frames, nf, rows, ticks, events: log.events };
}

function sameBits(a, b) {
  for (let k = 0; k < a.length; k++) if (!Object.is(a[k], b[k])) return false;
  return true;
}

/**
 * job: { scene, shape, hand_length, chirality, cam: { w, h, f }, log, limit_ticks?, rules?, tol?, perturbs?, qpos_every? }
 * Returns { ok, error, ...verdict } where verdict = { ticks, success, success_tick, max_pen_mm, unstable, tracked, hash,
 * robust: { passed, of }, accepted, reasons, qpos? }. ok means the log is genuine (it replays and matches its tracking);
 * accepted means the play also passed every quality rule.
 */
export function verify(mj, job) {
  const rules = { ...RULES, ...(job.rules || {}) }, tol = { ...TOL, ...(job.tol || {}) };
  const limit = job.limit_ticks || LIMIT_TICKS;
  const sp = setupProblem(job);
  if (sp) return fail(sp);
  const L = decode(job.log);
  if (L.error) return fail(L.error);
  const { frames, nf, rows, ticks, events } = L;
  if (ticks > limit) return fail(`the play is longer than ${limit} ticks`);
  const nFrames = frames.length / FRAME;
  // frames: times in order and in step with the ticks that took them
  let prevT = -Infinity;
  for (let i = 0; i < nFrames; i++) {
    const t = frames[i * FRAME], pr = frames[i * FRAME + 1];
    if (!Number.isFinite(t) || t < 0 || t < prevT || Math.round(t) !== t) return fail(`frame ${i} has a bad time`);
    if (pr !== 0 && pr !== 1) return fail(`frame ${i} has a bad hand flag`);
    for (let k = 2; k < FRAME; k++) if (!Number.isFinite(frames[i * FRAME + k])) return fail(`frame ${i} has a bad number`);
    prevT = t;
  }
  let prev = 0;
  for (let j = 0; j < ticks; j++) {
    if (nf[j] < prev || nf[j] > nFrames) return fail(`tick ${j} takes frames out of order`);
    for (let i = prev; i < nf[j]; i++) {
      const t = frames[i * FRAME], now = (j + 1) * 20;
      if (t > now + rules.frame_ahead_ms) return fail(`frame ${i} is ahead of tick ${j}`);
      if (t < now - rules.frame_late_ms) return fail(`frame ${i} came too late to tick ${j}`);
    }
    prev = nf[j];
  }
  if (prev !== nFrames) return fail('frames after the last tick');
  let on = false, lastTick = -1;
  for (const e of events) {
    if (!e || !Number.isInteger(e.tick) || e.tick < 0 || e.tick >= ticks || e.tick <= lastTick || typeof e.on !== 'boolean' || e.on === on) return fail('bad clutch events');
    on = e.on; lastTick = e.tick;
  }

  const setup = { scene: job.scene, shape: job.shape, handLength: job.hand_length, chirality: job.chirality, cam: job.cam, limitTicks: limit };
  const play = new Play(mj, setup);
  const qpos = [], every = job.qpos_every || 0;
  let out;
  try {
    play.frames = frames; // the replay reads the logged frames as they are
    let ei = 0;
    for (let j = 0; j < ticks; j++) {
      if (play.done) return fail(`the play ended at tick ${j}, the log goes on to ${ticks}`);
      while (ei < events.length && events[ei].tick === j) play._clutch(events[ei++].on);
      const r = rows.subarray(ROW * j, ROW * j + ROW);
      const clean = play.world.cleanRow(r);
      if (!clean || !sameBits(clean, r)) return fail(`row ${j} is not a clean row`);
      const from = j ? nf[j - 1] : 0;
      const got = play._tick(j, from, nf[j], Array.from(r));
      const w = got.want;
      for (let k = 0; k < 3; k++) if (Math.abs(w[k] - r[k]) > tol.pos) return fail(`row ${j}: the palm position does not follow the tracking`);
      for (let k = 3; k < 7; k++) if (Math.abs(w[k] - r[k]) > tol.quat) return fail(`row ${j}: the palm rotation does not follow the tracking`);
      for (let k = 7; k < ROW; k++) if (Math.abs(w[k] - r[k]) > tol.joint) return fail(`row ${j}: the fingers do not follow the tracking`);
      if (every && j % every === 0) qpos.push(...play.world.qpos());
    }
    if (!play.done) return fail('the play stopped before it ended');
    out = play.summary();
  } finally {
    play.dispose();
  }
  const claim = job.log.summary || {};
  for (const k of ['ticks', 'success_tick', 'hash']) if (claim[k] !== out[k]) return fail(`the replay differs from the log (${k})`, out);

  // robustness: the same rows, open loop, in worlds with other friction and object mass
  const perturbs = job.perturbs || PERTURBS;
  let passed = 0;
  if (out.success) {
    for (const p of perturbs) {
      const pp = new Play(mj, { ...setup, perturb: p, xml: play.xml });
      let done = false;
      try {
        for (let j = 0; j < ticks && !done; j++) {
          pp.world.step(Array.from(rows.subarray(ROW * j, ROW * j + ROW)));
          done = pp.world.progress().success;
        }
      } finally { pp.dispose(); }
      if (done) passed++;
    }
  }
  const reasons = [];
  if (!out.success) reasons.push('task not done');
  if (out.unstable) reasons.push('simulation unstable');
  if (out.max_pen_mm > rules.pen_max * 1000) reasons.push('objects pressed into each other');
  if (out.tracked < rules.tracked_min) reasons.push('the hand was out of view too long');
  if (out.success && rules.robust_min > 0 && passed < rules.robust_min) reasons.push('the play does not hold up when friction or weight change');
  const verdict = { ok: true, error: null, ...out, robust: { passed, of: perturbs.length }, accepted: reasons.length === 0, reasons,
    after_success_ticks: AFTER_SUCCESS_TICKS, nq: NQ };
  if (every) verdict.qpos = f32ToB64(qpos);
  return verdict;
}
