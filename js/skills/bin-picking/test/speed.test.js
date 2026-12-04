import test from 'node:test';
import assert from 'node:assert/strict';
import { mujoco, bundleFiles } from '../src/node.js';
import { Cell, Episode, jointSpeeds, limitTargets } from '../src/index.js';
import { compose, BUNDLE, SKIP } from './helpers.js';

const UR10E = [2.0944, 2.0944, 3.1416, 3.1416, 3.1416, 3.1416];

async function settled(speed) {
  const mj = await mujoco();
  const sc = compose();
  if (speed !== undefined) sc.meta.config = { ...sc.meta.config, control: { ...sc.meta.config.control, max_joint_speed: speed } };
  const cell = Cell.create(mj, bundleFiles(BUNDLE, sc).files, sc);
  const ep = new Episode(cell);
  ep.beginFill();
  while (!ep.fillStep());
  ep.sealSetup();
  return cell;
}

const arm = (cell) => cell.R.arm_actuators.map((a) => cell.d.ctrl[a]);

test('jointSpeeds reads one number or six, null when absent, and refuses anything else', () => {
  assert.equal(jointSpeeds({ control: {} }), null);
  assert.deepEqual(jointSpeeds({ control: { max_joint_speed: 2 } }), [2, 2, 2, 2, 2, 2]);
  assert.deepEqual(jointSpeeds({ control: { max_joint_speed: UR10E } }), UR10E);
  for (const bad of [0, -1, [1, 2], 'x', [1, 1, 1, 1, 1, 0]]) assert.throws(() => jointSpeeds({ control: { max_joint_speed: bad } }));
});

test('limitTargets clamps to the range, then to speed x tick from the targets in force; the grip is untouched', () => {
  const out = limitTargets([0, 0, 0, 0, 0, 0], [1, -1, 0.01, 9, 0, -0, 0.7], [2, 2, 2, 2, 2, 2], 0.05,
    [null, null, null, [-0.05, 0.05], null, null]);
  assert.deepEqual(out, [0.1, -0.1, 0.01, 0.05, 0, 0, 0.7]);
  assert.ok(Object.is(out[5], 0));
});

test('control.max_joint_speed moves each arm target at most its speed x tick_s per row', { skip: SKIP }, async () => {
  const cell = await settled(UR10E);
  const tk = cell.meta.tick_s, q0 = arm(cell), row = [...cell.ctrl()];
  row[0] += 1.0; row[1] -= 0.04; row[2] -= 1.0;
  cell.step(row);
  const q1 = arm(cell);
  assert.ok(Math.abs(q1[0] - (q0[0] + UR10E[0] * tk)) < 1e-12, 'base: 120 deg/s');
  assert.ok(Math.abs(q1[2] - (q0[2] - UR10E[2] * tk)) < 1e-12, 'elbow: 180 deg/s');
  assert.ok(Math.abs(q1[1] - (q0[1] - 0.04)) < 1e-12, 'a step within the limit is taken as it is');
  for (let k = 0; k < 40; k++) cell.step(row);
  assert.ok(Math.abs(arm(cell)[0] - row[0]) < 1e-12, 'the target is reached in the end');
  const j = cell.R.arm_joints_qpos[0], c2 = await settled(UR10E), r2 = [...c2.ctrl()];
  r2[0] += 1.5;
  let vmax = 0;
  for (let k = 0, prev = c2.d.qpos[j]; k < 30; k++) {
    c2.step(r2);
    vmax = Math.max(vmax, Math.abs(c2.d.qpos[j] - prev) / c2.meta.tick_s);
    prev = c2.d.qpos[j];
  }
  assert.ok(vmax < UR10E[0] * 1.1, `base joint at ${vmax} rad/s`);
});

test('a scene without max_joint_speed takes the row as it is', { skip: SKIP }, async () => {
  const cell = await settled();
  const row = [...cell.ctrl()];
  row[0] += 1.0;
  cell.step(row);
  assert.equal(arm(cell)[0], row[0]);
});
