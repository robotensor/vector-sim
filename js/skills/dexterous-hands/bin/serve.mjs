#!/usr/bin/env node
// One JSON request per stdin line, one JSON answer per stdout line, in order:
//   { cmd: 'pin' }                                   -> { ok, pin }
//   { cmd: 'draw', task, seed }                      -> { ok, scene }
//   { cmd: 'setup', job }                            -> { ok, problem }       (scene, shape, hand length, camera)
//   { cmd: 'xml', scene, shape }                     -> { ok, xml }
//   { cmd: 'verify', job }                           -> { ok, verdict }
// A request that fails answers { ok: false, error }.
import readline from 'node:readline';
import { mujoco, simPin } from '../src/node.js';
import { verify, setupProblem } from '../src/verify.js';
import { drawScene, sceneXml } from '../src/tasks.js';

const mj = await mujoco();
const rl = readline.createInterface({ input: process.stdin, crlfDelay: Infinity, terminal: false });
for await (const line of rl) {
  if (!line.trim()) continue;
  let out;
  try {
    const q = JSON.parse(line);
    const t0 = performance.now();
    if (q.cmd === 'pin') out = { ok: true, pin: simPin() };
    else if (q.cmd === 'draw') out = { ok: true, scene: drawScene(q.task, q.seed) };
    else if (q.cmd === 'setup') out = { ok: true, problem: setupProblem(q.job) };
    else if (q.cmd === 'xml') out = { ok: true, xml: sceneXml(q.scene, q.shape) };
    else if (q.cmd === 'verify') {
      const pin = simPin();
      const v = q.job.pin && (q.job.pin.code !== pin.code || q.job.pin.wasm !== pin.wasm)
        ? { ok: false, error: 'the play ran on another engine' } : verify(mj, q.job);
      v.replay_s = Math.round(performance.now() - t0) / 1000;
      out = { ok: true, verdict: v };
    } else out = { ok: false, error: `unknown command ${q.cmd}` };
  } catch (e) {
    out = { ok: false, error: e.message };
  }
  process.stdout.write(JSON.stringify(out) + '\n');
}
