import test from 'node:test';
import assert from 'node:assert/strict';
import { mujoco, bundleFiles } from '../src/node.js';
import { Cell, Episode } from '../src/index.js';
import { compose, BUNDLE, SKIP } from './helpers.js';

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

test('control.max_joint_speed moves the arm targets at most speed x tick_s per row', { skip: SKIP }, async () => {
  const cell = await settled(Math.PI);
  const dq = Math.PI * cell.meta.tick_s, q0 = arm(cell), row = [...cell.ctrl()];
  row[0] += 1.0; row[1] -= 0.04; row[2] -= 1.0;
  cell.step(row);
  const q1 = arm(cell);
  assert.ok(Math.abs(q1[0] - (q0[0] + dq)) < 1e-12 && Math.abs(q1[2] - (q0[2] - dq)) < 1e-12);
  assert.ok(Math.abs(q1[1] - (q0[1] - 0.04)) < 1e-12, 'a step within the limit is taken as it is');
  for (let k = 0; k < 40; k++) cell.step(row);
  assert.ok(Math.abs(arm(cell)[0] - row[0]) < 1e-12, 'the target is reached in the end');
  let vmax = 0;
  const j = cell.R.arm_joints_qpos[0], c2 = await settled(Math.PI), r2 = [...c2.ctrl()];
  r2[0] += 1.5;
  for (let k = 0, prev = c2.d.qpos[j]; k < 30; k++) {
    c2.step(r2);
    vmax = Math.max(vmax, Math.abs(c2.d.qpos[j] - prev) / c2.meta.tick_s);
    prev = c2.d.qpos[j];
  }
  assert.ok(vmax < Math.PI * 1.1, `base joint at ${vmax} rad/s`);
});

test('a scene without max_joint_speed takes the row as it is', { skip: SKIP }, async () => {
  const cell = await settled();
  const row = [...cell.ctrl()];
  row[0] += 1.0;
  cell.step(row);
  assert.equal(arm(cell)[0], row[0]);
});
