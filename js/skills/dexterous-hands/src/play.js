// One play of a scene: tracking frames and clutch events in, one row per 20 ms tick out, the world stepped by the row.
//
// The log of a play holds everything needed to replay it: the scene, the hand (shape, length, chirality), the camera
// (width, height, focal length), every tracking frame (flat float32 array), the clutch events, and per tick the number
// of frames taken so far and the row the world was stepped with. A replay steps the world with the logged rows (bit
// for bit), and checks every row against the rows the tracking frames give (within a tolerance, because the tracking
// fit uses sin and cos, which may differ in the last bits between JavaScript engines).

import { Mapper, FRAME } from './mapping.js';
import { HandWorld, ROW, TICK_S } from './world.js';
import { sceneXml } from './tasks.js';
import { fnvText } from './hash.js';

export const LOG_FORMAT = 'dexterous-play/1';
export const LIMIT_TICKS = 2000; // 40 s
export const AFTER_SUCCESS_TICKS = 25; // the play goes on 0.5 s after the task is done, then ends
export const TRACKED_WINDOW = 8; // a tick is tracked when a hand frame came within the last 8 ticks
export const PEN_MAX = 0.0015; // m

/** The live play: the browser runs it tick by tick; the replay runs it from a log. */
export class Play {
  constructor(mj, { scene, shape, handLength, chirality, cam, limitTicks = LIMIT_TICKS, perturb = null, xml = null }) {
    this.xml = xml || sceneXml(scene, shape);
    this.world = new HandWorld(mj, this.xml, scene, perturb);
    this.mapper = new Mapper(shape, handLength, cam, chirality);
    Object.assign(this, { scene, shape, handLength, chirality, cam, limitTicks });
    this.frames = [];      // flat float32 values, FRAME per frame
    this.nf = [];          // frames taken after each tick
    this.rows = [];        // the rows, ROW per tick
    this.events = [];      // [{ tick, on }]
    this.successTick = -1;
    this.trackedTicks = 0;
    this.activeTicks = 0;  // ticks from the first engage on
    this.firstEngage = -1;
    this.done = false;
  }

  get tick() { return this.nf.length; }
  get xmlHash() { return fnvText(this.xml); }

  /** Adds one tracking frame: t (ms since the play started), null landmarks when no hand is seen. */
  addFrame(t, img = null, world = null) {
    const f = new Float32Array(FRAME);
    f[0] = Math.round(t);
    if (img && world) {
      f[1] = 1;
      for (let k = 0; k < 21; k++) { f[2 + 2 * k] = img[k][0]; f[3 + 2 * k] = img[k][1]; }
      for (let k = 0; k < 21; k++) for (let a = 0; a < 3; a++) f[44 + 3 * k + a] = world[k][a];
    }
    for (const v of f) this.frames.push(v);
  }

  /** Clutch in (on) or out at the next tick. */
  clutch(on) { this.pending = on; }

  /** Runs one tick: clutch, the new frames, the row, the world. Returns the progress, or null once the play ended. */
  step() {
    if (this.done) return null;
    const j = this.tick;
    if (this.pending !== undefined && this.pending !== this.mapper.engaged) {
      this.events.push({ tick: j, on: this.pending });
      this._clutch(this.pending);
    }
    this.pending = undefined;
    const nf = Math.floor(this.frames.length / FRAME), from = j ? this.nf[j - 1] : 0;
    return this._tick(j, from, nf, null);
  }

  _clutch(on) {
    if (on) { this.mapper.engage(this.world.palmPose().pos); if (this.firstEngage < 0) this.firstEngage = this.tick; }
    else this.mapper.release();
  }

  _tick(j, from, nf, rowIn) {
    const fr = this.frames;
    for (let i = from; i < nf; i++) this.mapper.frame(fr, i);
    const want = this.world.cleanRow(this.mapper.out || this.world.row);
    const row = rowIn || want;
    this.world.step(row);
    this.nf.push(nf);
    for (const v of row) this.rows.push(v);
    if (this.firstEngage >= 0) {
      this.activeTicks++;
      if (this.mapper.lastPresent >= 0 && nf - 1 >= 0 && this._recent(j, nf)) this.trackedTicks++;
    }
    const pr = this.world.progress();
    if (pr.success && this.successTick < 0) this.successTick = j;
    if ((this.successTick >= 0 && j >= this.successTick + AFTER_SUCCESS_TICKS) || j + 1 >= this.limitTicks) this.done = true;
    return { ...pr, want, row };
  }

  // A hand frame was taken within the last TRACKED_WINDOW ticks.
  _recent(j, nf) {
    const lo = j - TRACKED_WINDOW + 1 > 0 ? this.nf[j - TRACKED_WINDOW] : 0;
    return this.mapper.lastPresent >= lo && this.mapper.lastPresent < nf;
  }

  /** The play's verdict as the log claims it. */
  summary() {
    const w = this.world;
    return {
      ticks: this.tick, success: this.successTick >= 0, success_tick: this.successTick, max_pen_mm: Math.round(w.maxPen * 1e6) / 1e3,
      unstable: w.unstable, tracked: this.activeTicks ? Math.round((1000 * this.trackedTicks) / this.activeTicks) / 1000 : 0,
      hash: w.hash(),
    };
  }

  dispose() { this.world.dispose(); }
}

export { FRAME, ROW, TICK_S };
