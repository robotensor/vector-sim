import test from 'node:test';
import assert from 'node:assert/strict';
import { mujoco, bundleFiles } from '../src/node.js';
import { Cell, Episode, PushMonitor, OUTCOMES, FAILURES, PHYSICS_ERROR, cosSeries, goalState, replayRows, decodeRows } from '../src/index.js';
import { ASSETS, SKIP, scene, log, sceneOf } from './helpers.js';

const CASES = ['success', 'lifted', 'pinched', 'dropped', 'disturbed', 'timed_out'];

async function cellOf(sc) {
  const mj = await mujoco();
  return Cell.create(mj, bundleFiles(ASSETS, sc).files, sc);
}

test('the outcomes', () => {
  assert.deepEqual(OUTCOMES, ['success', 'lifted', 'pinched', 'dropped', 'disturbed', 'timed_out']);
  assert.deepEqual(FAILURES, OUTCOMES.slice(1));
  assert.equal(PHYSICS_ERROR, 'physics_error');
});

test('cosSeries is cos', () => {
  for (const x of [0, 0.1, 0.2, 0.6, 1, 2, Math.PI]) assert.ok(Math.abs(cosSeries(x) - Math.cos(x)) < 1e-14, String(x));
});

for (const name of CASES) {
  test(`each rule fires on its recorded log: ${name}`, { skip: SKIP }, async () => {
    const l = log(name), sc = sceneOf(l), cell = await cellOf(sc);
    try {
      const r = replayRows(cell, { checkpoint: sc.checkpoint, target: sc.target }, l.rows, { every: 10 });
      assert.equal(r.outcome, name);
      assert.equal(r.tick, l.tick);
      assert.equal(r.extra, 0);
      assert.equal(r.part, l.part);
      assert.equal(r.hash, l.state_hash);
      assert.deepEqual(r.marks, l.marks);
    } finally {
      cell.dispose();
    }
  });
}

test('the success log reaches only its crafted goal, not the scene\'s', { skip: SKIP }, async () => {
  const l = log('success'), sc = scene(l.seed), cell = await cellOf(sc);
  try {
    cell.cfg.rules.try_s = 10;
    const r = replayRows(cell, { checkpoint: sc.checkpoint, target: sc.target }, l.rows, { every: 0, hold: true });
    assert.equal(r.outcome, 'timed_out');
    assert.ok(r.goal_dist_m > 0.05);
  } finally {
    cell.dispose();
  }
});

test('the rule settings come from meta.config.rules', { skip: SKIP }, async () => {
  // a disturb distance above the recorded move: the same rows no longer disturb
  const l = log('disturbed'), sc = sceneOf(l);
  sc.meta.config.rules.disturb_m = 0.2;
  sc.meta.config.rules.try_s = 8;
  const cell = await cellOf(sc);
  try {
    const r = replayRows(cell, { checkpoint: sc.checkpoint, target: sc.target }, l.rows, { every: 0, hold: true });
    assert.notEqual(r.outcome, 'disturbed');
    assert.ok(r.max_move_m > 0.03);
  } finally {
    cell.dispose();
  }
});

test('physics_error when MuJoCo resets a diverged state', { skip: SKIP }, async () => {
  const sc = scene(), cell = await cellOf(sc);
  try {
    const ep = Episode.restoreCheckpoint(cell, sc.checkpoint);
    ep.beginTry(sc.target);
    const row = cell.ctrl();
    assert.equal(ep.stepTry(row), null);
    cell.resets = (cell.resets || 0) + 1;
    const v = ep.stepTry(row);
    assert.equal(v.outcome, PHYSICS_ERROR);
  } finally {
    cell.dispose();
  }
});

test('a try runs only on the scene\'s target', { skip: SKIP }, async () => {
  const sc = scene(), cell = await cellOf(sc);
  try {
    const ep = Episode.restoreCheckpoint(cell, sc.checkpoint);
    assert.throws(() => ep.beginTry((sc.target + 1) % cell.n), /not the scene's/);
  } finally {
    cell.dispose();
  }
});

// The monitor on synthetic ticks: two parts, part 0 the target at the origin, lying as at the start.
const P = { target: 0, ref: [0, 0, 0], axis: [1, 0, 0], up: [0, 0, 1], sym: 1, goal: { x: 0, y: 0, cos: 1, sin: 0 } };
const I = [1, 0, 0, 0, 1, 0, 0, 0, 1];
function tick(t, o = {}) {
  return { t, com: Float64Array.from(o.com || [0, 0, 0.01, 0.2, 0, 0.01]), onTable: Uint8Array.from(o.onTable || [1, 1]),
           pos: o.pos || [0, 0, 0.01], mat: o.mat || I, vel: o.vel || [0, 0, 0, 0, 0, 0], left: !!o.left, right: !!o.right,
           squeeze: o.squeeze ?? 1, tableF: o.tableF || 0, giveUp: !!o.giveUp, tcp: [0, 0, 0.5], q: new Float64Array(6), resets: 0 };
}
const mon = (rules = {}, push = P) => new PushMonitor(tick(0), { target: 0, push, rules: { try_s: 5, ...rules }, tryS: 5, tableHitForce: 75 });
const rot = (a) => [Math.cos(a), -Math.sin(a), 0, Math.sin(a), Math.cos(a), 0, 0, 0, 1];

test('success: on the goal, at rest, for hold_s', () => {
  const m = mon();
  // in place from the first tick (0.05 s) on: the hold ends hold_s later
  for (let k = 1; k <= 10; k++) assert.equal(m.update(tick(k * 0.05)), null);
  assert.equal(m.update(tick(11 * 0.05)).outcome, 'success');
  const far = mon();
  for (let k = 1; k <= 20; k++) assert.equal(far.update(tick(k * 0.05, { pos: [0.051, 0, 0.01] })), null);
  const moving = mon();
  for (let k = 1; k <= 20; k++) assert.equal(moving.update(tick(k * 0.05, { vel: [0.03, 0, 0, 0, 0, 0] })), null);
  const tilted = mon();
  for (let k = 1; k <= 20; k++) assert.equal(tilted.update(tick(k * 0.05, { mat: [1, 0, 0, 0, Math.cos(0.3), -Math.sin(0.3), 0, Math.sin(0.3), Math.cos(0.3)] })), null);
});

test('success: the yaw within yaw_tol, modulo the symmetry', () => {
  const near = mon();
  for (let k = 1; k <= 10; k++) near.update(tick(k * 0.05, { mat: rot(0.09) }));
  assert.equal(near.last.yawCos >= near.yawCos, true);
  const off = mon();
  let v = null;
  for (let k = 1; k <= 20 && !v; k++) v = off.update(tick(k * 0.05, { mat: rot(0.11) }));
  assert.equal(v, null);
  const turned = mon({}, { ...P, sym: 2 });
  for (let k = 1; k <= 20 && !v; k++) v = turned.update(tick(k * 0.05, { mat: rot(Math.PI - 0.05) }));
  assert.equal(v.outcome, 'success');
  const plain = mon();
  v = null;
  for (let k = 1; k <= 20 && !v; k++) v = plain.update(tick(k * 0.05, { mat: rot(Math.PI - 0.05) }));
  assert.equal(v, null);
});

test('pinched: both pads from opposite sides; the same side is a push', () => {
  assert.equal(mon().update(tick(0.05, { left: true, right: true, squeeze: 0.9 })), null);
  assert.equal(mon().update(tick(0.05, { left: true, squeeze: -1 })), null);
  assert.equal(mon().update(tick(0.05, { left: true, right: true, squeeze: -0.6 })).outcome, 'pinched');
});

test('lifted, dropped, disturbed, timed_out', () => {
  assert.equal(mon().update(tick(0.05, { com: [0, 0, 0.0249, 0.2, 0, 0.01] })), null);
  assert.equal(mon().update(tick(0.05, { com: [0, 0, 0.0251, 0.2, 0, 0.01] })).outcome, 'lifted');
  assert.equal(mon().update(tick(0.05, { com: [0.5, 0, 0.01, 0.229, 0, 0.01] })), null);
  const d = mon().update(tick(0.05, { com: [0, 0, 0.01, 0.231, 0, 0.01] }));
  assert.deepEqual([d.outcome, d.part], ['disturbed', 1]);
  const o = mon().update(tick(0.05, { onTable: [0, 1] }));
  assert.deepEqual([o.outcome, o.part, o.detail], ['dropped', 0, 'the target fell off the table']);
  const f = mon().update(tick(0.05, { onTable: [1, 0], com: [0, 0, 0.01, 0.5, 0, -0.2] }));
  assert.deepEqual([f.outcome, f.part, f.detail], ['dropped', 1, 'part 1 fell off the table']);
  const m = mon();
  assert.equal(m.update(tick(0.05, { tableF: 80 })), null);
  assert.equal(m.update(tick(0.1, { tableF: 10 })), null);
  assert.equal(m.metrics().table_hits, 1);
  const t = mon();
  let v = null;
  for (let k = 1; !v; k++) v = t.update(tick(k * 0.05, { pos: [0.2, 0, 0.01] }));
  assert.equal(v.outcome, 'timed_out');
  assert.ok(Math.abs(v.t - 5) < 1e-9);
  assert.equal(mon().update(tick(0.05, { pos: [0.2, 0, 0.01], giveUp: true })).detail, 'gave up');
});

test('goalState measures the reference point and the yaw', () => {
  const g = goalState(tick(0, { pos: [0.1, 0.2, 0.01], mat: rot(0.5) }), { ...P, ref: [0.01, 0, 0] });
  assert.ok(Math.abs(g.dx - (0.1 + 0.01 * Math.cos(0.5))) < 1e-15);
  assert.ok(Math.abs(g.dy - (0.2 + 0.01 * Math.sin(0.5))) < 1e-15);
  assert.ok(Math.abs(g.yawCos - Math.cos(0.5)) < 1e-12);
  assert.equal(decodeRows(log('timed_out').rows).length, 7 * log('timed_out').n);
});
