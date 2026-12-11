import test from 'node:test';
import assert from 'node:assert/strict';
import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { mujoco, bundleFiles, simPin, PIN_FILES, SKILL } from '../src/node.js';
import { Cell, Episode, replayRows, probe, rowsHash, chainSeed, chainNext, flatRows, fillPlan } from '../src/index.js';
import { ASSETS, SKIP, SEEDS, scene, log } from './helpers.js';

const SRC = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'src');

async function cellOf(sc) {
  const mj = await mujoco();
  return Cell.create(mj, bundleFiles(ASSETS, sc).files, sc);
}

test('the fill settles each fixture scene to its checkpoint and state hash', { skip: SKIP }, async () => {
  for (const seed of SEEDS) {
    const sc = scene(seed), cell = await cellOf(sc);
    try {
      const ep = new Episode(cell);
      ep.beginFill();
      while (!ep.fillStep());
      ep.sealSetup();
      assert.deepEqual(ep.fill.outside, [], `seed ${seed}`);
      assert.equal(cell.hash(), sc.state_hash, `seed ${seed}`);
      assert.deepEqual(ep.checkpoint(), sc.checkpoint, `seed ${seed}`);
      const again = Episode.restoreCheckpoint(cell, sc.checkpoint);
      assert.equal(cell.hash(), sc.state_hash);
      assert.equal(again.phase, 'ready');
    } finally {
      cell.dispose();
    }
  }
});

test('the goal marker does not collide and the push settings are whole', { skip: SKIP }, async () => {
  const sc = scene(), cell = await cellOf(sc), mj = cell.mj;
  try {
    const g = mj.mj_name2id(cell.m, mj.mjtObj.mjOBJ_GEOM.value, 'goal_marker');
    assert.ok(g >= 0);
    assert.equal(cell.m.geom_contype[g], 0);
    assert.equal(cell.m.geom_conaffinity[g], 0);
    const P = sc.meta.push;
    assert.equal(P.target, sc.target);
    for (const k of ['ref', 'axis', 'up']) assert.equal(P[k].length, 3);
    assert.ok([1, 2, 4, 6].includes(P.sym));
    assert.equal(fillPlan(sc.meta).mode, 'place');
  } finally {
    cell.dispose();
  }
});

test('a recorded log replays to the same marks in two cells', { skip: SKIP }, async () => {
  const l = log('disturbed'), sc = scene(l.seed);
  const runs = [];
  for (let k = 0; k < 2; k++) {
    const cell = await cellOf(scene(l.seed));
    try {
      runs.push(replayRows(cell, { checkpoint: sc.checkpoint, target: sc.target }, l.rows, { every: 1 }));
    } finally {
      cell.dispose();
    }
  }
  assert.equal(runs[0].marks.length, l.tick);
  assert.deepEqual(runs[0].marks, runs[1].marks);
  assert.equal(runs[0].hash, l.state_hash);
  for (const [t, h] of l.marks) assert.equal(runs[0].marks[t - 1][1], h, `tick ${t}`);
});

test('the probe is the same motion and hashes on every run', { skip: SKIP }, async () => {
  const sc = scene(), cell = await cellOf(sc);
  try {
    const a = probe(cell, sc.checkpoint), b = probe(cell, sc.checkpoint);
    assert.deepEqual(a, b);
    assert.equal(a.start, sc.state_hash);
    assert.equal(cell.hash(), sc.state_hash);
  } finally {
    cell.dispose();
  }
});

test('row hashes and the console chain are vector-actions/1 and vector-console/1', () => {
  const rows = flatRows([[0.5, -1.25, 3.0, -0.0, 1e-300, 2.5e10, 1.0], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0]]);
  assert.equal(rowsHash(rows), '8110603038cb9e9a');
  assert.equal(rowsHash([]), 'cbf29ce484222325');
  const s = chainSeed('n0nce', 's1', 'scene-a');
  assert.equal(s, 'a84b0246363373a6');
  assert.equal(chainNext(s, 0, 0, 2, '0123456789abcdef', rows), '84e03fe56edce983');
});

test('simPin() names the skill and the pinned files', () => {
  assert.deepEqual(PIN_FILES, ['actions.js', 'cell.js', 'episode.js', 'hash.js', 'rules.js']);
  const h = crypto.createHash('sha256');
  for (const f of PIN_FILES) h.update(`${f}\0`).update(fs.readFileSync(path.join(SRC, f))).update('\0');
  const pin = simPin();
  assert.equal(pin.skill, SKILL);
  assert.equal(SKILL, 'clutter-push');
  assert.equal(pin.code, h.digest('hex'));
  assert.match(pin.wasm, /^[0-9a-f]{64}$/);
});

test('a scene without its table does not load', { skip: SKIP }, async () => {
  const sc = scene();
  delete sc.meta.table;
  const mj = await mujoco();
  assert.throws(() => Cell.create(mj, bundleFiles(ASSETS, sc).files, sc), /no table/);
});
