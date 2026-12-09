// Node only: the MuJoCo module and the engine pin of this skill.
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import load from '@mujoco/mujoco';

let _mj = null;
export async function mujoco() { return (_mj ||= await load()); }

/** Every file whose code decides rows, states or verdicts. */
export const PIN_FILES = ['hand.js', 'hash.js', 'mapping.js', 'play.js', 'tasks.js', 'verify.js', 'world.js'];

let _pin = null;
/** { sim, code, mujoco, wasm }: package version, sha256 of the pinned files, MuJoCo version, sha256 of its wasm. */
export function simPin() {
  if (_pin) return _pin;
  const src = path.dirname(fileURLToPath(import.meta.url));
  const code = crypto.createHash('sha256');
  for (const f of PIN_FILES) code.update(`${f}\0`).update(fs.readFileSync(path.join(src, f))).update('\0');
  const req = createRequire(import.meta.url);
  const wasmPath = req.resolve('@mujoco/mujoco/mujoco.wasm');
  const wasm = crypto.createHash('sha256').update(fs.readFileSync(wasmPath)).digest('hex');
  const sim = JSON.parse(fs.readFileSync(path.join(src, '..', '..', '..', 'package.json'), 'utf8')).version;
  const mujoco = JSON.parse(fs.readFileSync(path.join(path.dirname(wasmPath), 'package.json'), 'utf8')).version;
  return (_pin = { sim, code: code.digest('hex'), mujoco, wasm });
}
