#!/usr/bin/env node
// Reads one verify job (JSON) from stdin, prints the verdict (JSON) to stdout.
import { mujoco, simPin } from '../src/node.js';
import { verify } from '../src/verify.js';

const chunks = [];
for await (const c of process.stdin) chunks.push(c);
const t0 = performance.now();
let out;
try {
  const job = JSON.parse(Buffer.concat(chunks).toString('utf8'));
  const pin = simPin();
  if (job.pin && (job.pin.code !== pin.code || job.pin.wasm !== pin.wasm)) out = { ok: false, error: 'the play ran on another engine' };
  else out = verify(await mujoco(), job);
} catch (e) {
  out = { ok: false, error: `verifier error: ${e.message}` };
}
out.replay_s = Math.round(performance.now() - t0) / 1000;
process.stdout.write(JSON.stringify(out));
