import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { findBundle, MISSING } from '../src/bundle.js';

const HERE = path.dirname(fileURLToPath(import.meta.url));
export const ASSETS = findBundle();
export const SKIP = ASSETS ? false : MISSING;
const FIXTURES = JSON.parse(fs.readFileSync(path.join(HERE, 'fixtures', 'scenes.json'), 'utf8'));
export const SEEDS = Object.keys(FIXTURES.scenes).map(Number);

/** A fixture scene (made by vector-env's clutter-push generator from its seed), a fresh copy. */
export function scene(seed = SEEDS[0]) {
  const sc = FIXTURES.scenes[String(seed)];
  if (!sc) throw new Error(`no fixture scene for seed ${seed}`);
  return JSON.parse(JSON.stringify(sc));
}

let LOGS = null;

/** A recorded log of rows on a fixture scene: { seed, rows (base64 of float64), marks, outcome, tick, state_hash,
 * goal (a goal that replaces the scene's, for a crafted scene), try_s }. */
export function log(name) {
  LOGS ??= JSON.parse(fs.readFileSync(path.join(HERE, 'fixtures', 'logs.json'), 'utf8')).logs;
  const l = LOGS[name];
  if (!l) throw new Error(`no recorded log ${name}`);
  return JSON.parse(JSON.stringify(l));
}

/** The scene a log was recorded on, with the log's crafted goal and time limit when it has them. */
export function sceneOf(l) {
  const sc = scene(l.seed);
  if (l.goal) Object.assign(sc.meta.push.goal, l.goal);
  if (l.try_s) sc.meta.config.rules.try_s = l.try_s;
  return sc;
}
