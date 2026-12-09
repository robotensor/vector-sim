import test from 'node:test';
import assert from 'node:assert/strict';
import { mujoco, simPin, PIN_FILES } from '../src/node.js';
import {
  drawScene, sceneProblem, sceneXml, TASKS, canonicalShape, shapeProblem, shapeLength, scaleShapeForTest, fk, HandFitter,
  HandWorld, Play, LOG_FORMAT, verify, placeHand, focal, calibrate, FRAME, NQ, f32ToB64, i32ToB64, f64ToB64, b64ToF64, b64ToF32, ROW,
} from './helpers.js';

const mj = await mujoco();
const CAM = { w: 640, h: 480, f: focal(640, 60) };

test('scenes are the draw of their seed', () => {
  for (const t of TASKS) {
    const a = drawScene(t, 'x1'), b = drawScene(t, 'x1');
    assert.deepEqual(a, b);
    assert.equal(sceneProblem(a), null);
    assert.notDeepEqual(drawScene(t, 'x2').params, a.params);
    const bad = structuredClone(a);
    bad.start.pos[2] += 0.01;
    assert.equal(sceneProblem(bad), 'the scene is not the draw of its seed');
  }
});

test('every scene builds a model with the hand', () => {
  const shape = canonicalShape(0.18);
  for (const t of TASKS) {
    const w = new HandWorld(mj, sceneXml(drawScene(t, 1), shape), drawScene(t, 1));
    assert.equal(w.m.nu, NQ);
    assert.equal(w.progress().success, false);
    w.dispose();
  }
});

test('hand shapes: canonical passes, out-of-range ones are refused', () => {
  const s = canonicalShape(0.185);
  assert.equal(shapeProblem(s), null);
  assert.ok(Math.abs(shapeLength(s) - 0.185) < 1e-4);
  assert.match(shapeProblem(canonicalShape(0.25)), /hand length/);
  const long = structuredClone(s);
  long.index.seg = long.index.seg.map((v) => v * 1.5);
  assert.match(shapeProblem(long), /index is out of proportion/);
  const lopsided = structuredClone(s);
  const t = lopsided.middle.seg.reduce((x, y) => x + y);
  lopsided.middle.seg = [0.7 * t, 0.2 * t, 0.1 * t];
  assert.match(shapeProblem(lopsided), /middle bone 1 is out of proportion/);
  // bone parts as a camera tracker measures an open hand (short first bones, long tips), each finger at its length
  const tracked = structuredClone(s);
  const parts = { thumb: [3.6, 2.6, 2.4], index: [2.2, 2.2, 2.6], middle: [2.8, 2.8, 3.2], ring: [1.9, 2.9, 2.4], pinky: [2.2, 2.4, 1.7] };
  for (const [f, p] of Object.entries(parts)) {
    const len = tracked[f].seg.reduce((x, y) => x + y), sum = p.reduce((x, y) => x + y);
    tracked[f].seg = p.map((v) => (v / sum) * len);
  }
  assert.equal(shapeProblem(tracked), null);
  const moved = structuredClone(s);
  moved.ring.base[1] += 0.05;
  assert.match(shapeProblem(moved), /knuckle/);
  assert.equal(shapeProblem(scaleShapeForTest(s, 1)), null);
});

test('the same rows give the same world, bit for bit', () => {
  const scene = drawScene('flip_mug', 3), shape = canonicalShape(0.19), xml = sceneXml(scene, shape);
  const run = () => {
    const w = new HandWorld(mj, xml, scene);
    const row = w.startRow();
    for (let j = 0; j < 150; j++) {
      const r = [...row];
      r[2] -= 0.0006 * j;
      for (let k = 7; k < ROW; k++) r[k] = Math.min(1.2, 0.01 * j);
      w.step(w.cleanRow(r));
    }
    const h = w.hash();
    w.dispose();
    return h;
  };
  assert.equal(run(), run());
});

test('the depth solve places a projected hand exactly', () => {
  const shape = canonicalShape(0.18), lm = fk(shape, Array(NQ).fill(0.2));
  const at = [0.03, -0.02, 0.55];
  const pts = lm.map((p) => [p[0] + at[0], p[1] + at[1], p[2] + at[2]]);
  const img = pts.map((p) => [CAM.f * p[0] / p[2] + CAM.w / 2, CAM.f * p[1] / p[2] + CAM.h / 2]);
  const mean = [0, 1, 2].map((k) => pts.reduce((s, p) => s + p[k], 0) / 21);
  const world = pts.map((p) => p.map((v, k) => (v - mean[k]) * 0.9)); // the tracker's scale is not the hand's
  const got = placeHand({ img, world }, CAM, shapeLength(shape));
  for (let k = 0; k < 21; k++) for (let a = 0; a < 3; a++) assert.ok(Math.abs(got[k][a] - pts[k][a]) < 1e-9);
});

test('the finger fit recovers joint angles', () => {
  const shape = canonicalShape(0.185);
  const q = [0.2, 0.5, 0.1, 0.4, 0.6, ...Array(4).fill([0.05, 0.9, 1.1, 0.6]).flat()];
  const f = new HandFitter(shape);
  let got;
  for (let i = 0; i < 6; i++) got = f.fit(fk(shape, q));
  const err = fk(shape, got).reduce((s, p, k) => Math.max(s, Math.hypot(...p.map((v, a) => v - fk(shape, q)[k][a]))), 0);
  assert.ok(err < 1e-3, `fit error ${err}`);
});

// A still, open hand in front of the camera (no task is done): enough to check the log and its replay.
function stillPlay(scene, ticks = 120) {
  const shape = canonicalShape(0.185);
  const lm = fk(shape, Array(NQ).fill(0.05));
  // palm down, fingers toward the camera (away from the operator): palm x -> camera -z, y -> +x, z -> -y
  const pts = lm.map((p) => [p[1], 0.05 - p[2], 0.5 - p[0]]);
  const img = pts.map((p) => [(CAM.f * p[0] / p[2] + CAM.w / 2) / CAM.w, (CAM.f * p[1] / p[2] + CAM.h / 2) / CAM.h].map(Math.fround));
  const mean = [0, 1, 2].map((k) => pts.reduce((s, p) => s + p[k], 0) / 21);
  const world = pts.map((p) => p.map((v, k) => Math.fround(v - mean[k])));
  const cal = [];
  for (let i = 0; i < 12; i++) {
    const f = new Float32Array(FRAME); f[0] = i * 33; f[1] = 1;
    img.forEach((p, k) => { f[2 + 2 * k] = p[0]; f[3 + 2 * k] = p[1]; });
    world.forEach((p, k) => p.forEach((v, a) => { f[44 + 3 * k + a] = v; }));
    cal.push(...f);
  }
  const c = calibrate(Float32Array.from(cal), CAM, 0.185);
  assert.equal(c.chirality, 'right');
  const play = new Play(mj, { scene, shape: c.shape, handLength: 0.185, chirality: c.chirality, cam: CAM, limitTicks: ticks });
  play.clutch(true);
  let t = 0;
  while (!play.done) {
    while (t <= play.tick * 20) { play.addFrame(t, img, world); t += 33; }
    play.step();
  }
  const job = { scene, shape: c.shape, hand_length: 0.185, chirality: c.chirality, cam: CAM, limit_ticks: ticks,
    log: { format: LOG_FORMAT, frames: f32ToB64(play.frames), nf: i32ToB64(play.nf), rows: f64ToB64(play.rows), events: play.events, summary: play.summary() } };
  play.dispose();
  return job;
}

test('a play log replays and follows its tracking', () => {
  const job = stillPlay(drawScene('relocate', 5));
  const v = verify(mj, job);
  assert.equal(v.ok, true, v.error);
  assert.equal(v.accepted, false);
  assert.deepEqual(v.reasons, ['task not done']);
  assert.equal(v.tracked, 1);
});

test('a forged row, frame or claim is refused', () => {
  const job = stillPlay(drawScene('open_door', 2));
  const rows = b64ToF64(job.log.rows);
  const r1 = rows.slice(); r1[ROW * 60 + 2] += 0.01;
  assert.match(verify(mj, { ...job, log: { ...job.log, rows: f64ToB64(r1) } }).error, /does not follow the tracking/);
  const r2 = rows.slice(); r2[ROW * 60 + 12] += 0.2;
  assert.match(verify(mj, { ...job, log: { ...job.log, rows: f64ToB64(r2) } }).error, /fingers do not follow/);
  const frames = b64ToF32(job.log.frames);
  const f1 = frames.slice(); f1[FRAME * 40] = 99999;
  assert.match(verify(mj, { ...job, log: { ...job.log, frames: f32ToB64(f1) } }).error, /frame/);
  assert.match(verify(mj, { ...job, log: { ...job.log, summary: { ...job.log.summary, hash: '0' } } }).error, /differs from the log/);
  assert.match(verify(mj, { ...job, hand_length: 0.2 }).error, /hand length/);
  assert.match(verify(mj, { ...job, log: { ...job.log, events: [{ tick: 0, on: true }, { tick: 0, on: false }] } }).error, /clutch/);
});

test('the pin covers every file that decides a verdict', () => {
  const p = simPin();
  assert.match(p.code, /^[0-9a-f]{64}$/);
  assert.ok(PIN_FILES.includes('verify.js') && PIN_FILES.includes('world.js') && PIN_FILES.includes('mapping.js'));
});
