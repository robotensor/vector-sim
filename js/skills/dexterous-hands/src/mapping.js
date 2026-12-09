// Camera tracking -> simulated hand targets, without a depth sensor.
//
// A frame of the 21-point hand tracker holds image landmarks (normalised to the picture) and metric, hand-centred 3D
// landmarks in camera axes. Depth comes from the hand's own size: the 3D landmarks are scaled to the operator's hand
// length and the translation that projects them onto the image landmarks is solved by linear least squares.
//
// The wrist moves relative to a clutch: while engaged, the simulated palm moves from where it was at engage by the
// operator's wrist motion since engage. Orientation is absolute (camera-congruent). Fingers always follow.
//
// Camera axes: x right, y down, z forward (away from the camera, toward the operator). World axes (the view over the
// operator's shoulder): +x the operator's right, +y away from the operator, +z up.

import { HandFitter, palmFrame, shapeFromLandmarks, fk, mulMtV, mat2quat, sub, norm, NQ } from './hand.js';

export const FRAME = 2 + 42 + 63; // t (ms), present, image landmarks (x, y in 0..1), world landmarks (m)
// camera -> world: world = [-x, -z, -y]
const R_WC = [[-1, 0, 0], [0, 0, -1], [0, -1, 0]]; // columns: images of the camera x, y, z axes
const BOX = { lo: [-0.42, -0.42, -0.005], hi: [0.42, 0.52, 0.55] }; // the palm target stays above the table

export class OneEuro {
  constructor(minCutoff = 1.0, beta = 0.3, dCutoff = 1.0) {
    Object.assign(this, { minCutoff, beta, dCutoff, x: null, dx: null, t: null });
  }

  static alpha(cutoff, dt) { const tau = 1 / (2 * Math.PI * cutoff); return 1 / (1 + tau / dt); }

  filter(x, t) {
    if (this.x === null) { this.x = [...x]; this.dx = Array(x.length).fill(0); this.t = t; return [...x]; }
    const dt = Math.max(t - this.t, 1e-3), aD = OneEuro.alpha(this.dCutoff, dt);
    for (let i = 0; i < x.length; i++) {
      this.dx[i] = aD * ((x[i] - this.x[i]) / dt) + (1 - aD) * this.dx[i];
      const a = OneEuro.alpha(this.minCutoff + this.beta * Math.abs(this.dx[i]), dt);
      this.x[i] = a * x[i] + (1 - a) * this.x[i];
    }
    this.t = t;
    return [...this.x];
  }
}

/** Focal length (pixels) of a camera `w` pixels wide with horizontal field of view `hfovDeg`. */
export const focal = (w, hfovDeg) => (w / 2) / Math.tan((hfovDeg * Math.PI) / 360);

/** One frame of the flat frame array: { t, present, img: [[u, v] px], world: [[x, y, z]] }, mirrored if left-handed. */
export function readFrame(frames, i, cam, chirality) {
  const o = i * FRAME, t = frames[o], present = frames[o + 1] > 0.5;
  if (!present) return { t, present };
  const img = [], world = [], mir = chirality === 'left';
  for (let k = 0; k < 21; k++) {
    const u = frames[o + 2 + 2 * k] * cam.w, v = frames[o + 3 + 2 * k] * cam.h;
    img.push([mir ? cam.w - u : u, v]);
    const x = frames[o + 44 + 3 * k], y = frames[o + 45 + 3 * k], z = frames[o + 46 + 3 * k];
    world.push([mir ? -x : x, y, z]);
  }
  return { t, present, img, world };
}

/** Hand length as the tracker's 3D landmarks measure it (wrist to middle tip along the bones). */
export function trackerLength(world) {
  const ch = [0, 9, 10, 11, 12];
  let s = 0;
  for (let i = 0; i < 4; i++) s += norm(sub(world[ch[i + 1]], world[ch[i]]));
  return s;
}

/** Camera-frame metric landmarks of a frame: the 3D landmarks scaled to `handLength`, placed by the image landmarks. */
export function placeHand(fr, cam, handLength) {
  const s = handLength / Math.max(trackerLength(fr.world), 1e-6);
  const W = fr.world.map((p) => [p[0] * s, p[1] * s, p[2] * s]);
  const f = cam.f, cx = cam.w / 2, cy = cam.h / 2;
  // normal equations of the 2n x 3 system: f tx - u tz = u Z - f X ; f ty - v tz = v Z - f Y
  const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], b = [0, 0, 0];
  for (let k = 0; k < 21; k++) {
    const u = fr.img[k][0] - cx, v = fr.img[k][1] - cy, [X, Y, Z] = W[k];
    const r1 = [f, 0, -u], b1 = u * Z - f * X, r2 = [0, f, -v], b2 = v * Z - f * Y;
    for (let i = 0; i < 3; i++) { b[i] += r1[i] * b1 + r2[i] * b2; for (let j = 0; j < 3; j++) A[i][j] += r1[i] * r1[j] + r2[i] * r2[j]; }
  }
  const t = solve3(A, b);
  return W.map((p) => [p[0] + t[0], p[1] + t[1], p[2] + t[2]]);
}

function solve3(A, b) {
  const [a, bb, c] = A[0], [d, e, f] = A[1], [g, h, i] = A[2];
  const det = a * (e * i - f * h) - bb * (d * i - f * g) + c * (d * h - e * g);
  if (Math.abs(det) < 1e-30) return [0, 0, 0.5];
  const x = (b[0] * (e * i - f * h) - bb * (b[1] * i - f * b[2]) + c * (b[1] * h - e * b[2])) / det;
  const y = (a * (b[1] * i - f * b[2]) - b[0] * (d * i - f * g) + c * (d * b[2] - b[1] * g)) / det;
  const z = (a * (e * b[2] - b[1] * h) - bb * (d * b[2] - b[1] * g) + b[0] * (d * h - e * g)) / det;
  return [x, y, z];
}

/**
 * Hand shape and chirality from calibration frames (flat frame array, open hand facing the camera is best).
 * Returns { shape, chirality, residual } or throws when there are too few frames with a hand.
 */
export function calibrate(frames, cam, handLength) {
  const n = Math.floor(frames.length / FRAME), res = {}, worlds = {};
  for (const chir of ['right', 'left']) {
    const ws = [];
    for (let i = 0; i < n; i++) { const fr = readFrame(frames, i, cam, chir); if (fr.present) ws.push(fr.world); }
    if (ws.length < 10) throw new Error('hold your open hand in view to calibrate');
    const shape = shapeFromLandmarks(ws, handLength);
    const fitter = new HandFitter(shape);
    let err = 0;
    const some = ws.slice(0, 8);
    for (const w of some) {
      const s = handLength / trackerLength(w), lm = w.map((p) => [p[0] * s, p[1] * s, p[2] * s]);
      const { o, R } = palmFrame(lm), lp = lm.map((p) => mulMtV(R, sub(p, o)));
      const q = fitter.fit(lp), got = fk(shape, q);
      let e = 0;
      for (let k = 0; k < 21; k++) e += norm(sub(got[k], lp[k]));
      err += e / 21;
    }
    res[chir] = err / some.length;
    worlds[chir] = ws;
  }
  const chirality = res.left < res.right ? 'left' : 'right';
  return { shape: shapeFromLandmarks(worlds[chirality], handLength), chirality, residual: res[chirality] };
}

/** Tracking frames -> rows (palm position, palm quaternion, 21 finger targets). */
export class Mapper {
  /** cam: { w, h, f } ; chirality: 'right' | 'left'. */
  constructor(shape, handLength, cam, chirality, { gain = 1, depthGain = 1, minCutoff = 1.0, beta = 0.3 } = {}) {
    Object.assign(this, { shape, handLength, cam, chirality, gain, depthGain });
    this.fitter = new HandFitter(shape);
    this.filt = new OneEuro(minCutoff, beta);
    this.engaged = false;
    this.anchorCam = null;
    this.anchorSim = null;
    this.out = null; // last row, or null before the first engage
    this.q = Array(NQ).fill(0);
    this.rw = null;
    this.lastPresent = -1;
  }

  /** Clutch in at the simulated palm's position `pos`: wrist motion from the next hand frame on moves the palm. */
  engage(pos) { this.engaged = true; this.anchorCam = null; this.anchorSim = [...pos]; }

  release() { this.engaged = false; }

  /** Takes frame i of the flat frame array. */
  frame(frames, i) {
    const fr = readFrame(frames, i, this.cam, this.chirality);
    if (!fr.present) return;
    this.lastPresent = i;
    const lm0 = placeHand(fr, this.cam, this.handLength);
    const flat = this.filt.filter(lm0.flat(), fr.t / 1000);
    const lm = [];
    for (let k = 0; k < 21; k++) lm.push([flat[3 * k], flat[3 * k + 1], flat[3 * k + 2]]);
    const { o, R } = palmFrame(lm);
    this.q = this.fitter.fit(lm.map((p) => mulMtV(R, sub(p, o))));
    if (this.out === null && !this.engaged) return;
    let pos, rw;
    if (this.engaged) {
      if (this.anchorCam === null) this.anchorCam = o;
      const dc = [(o[0] - this.anchorCam[0]) * this.gain, (o[1] - this.anchorCam[1]) * this.gain,
        (o[2] - this.anchorCam[2]) * this.gain * this.depthGain];
      const dw = [-dc[0], -dc[2], -dc[1]];
      pos = [0, 1, 2].map((k) => Math.min(BOX.hi[k], Math.max(BOX.lo[k], this.anchorSim[k] + dw[k])));
      // palm frame columns in world axes
      rw = R.map((col) => [-col[0], -col[2], -col[1]]);
    } else {
      pos = this.out.slice(0, 3);
      rw = this.rw;
    }
    this.rw = rw;
    this.out = [...pos, ...mat2quat(rw), ...this.q];
  }
}

export { R_WC };
