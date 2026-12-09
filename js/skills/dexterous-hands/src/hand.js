// The human hand: kinematics shared by the tracking fit (joint angles from landmarks) and the simulated hand (MJCF).
//
// Palm frame (right hand): origin at the wrist landmark, +x toward the middle-finger knuckle, +y toward the index and
// thumb side, +z = x cross y (back of the hand). Fingers flex toward -z. Landmark ids follow the 21-point hand model:
// 0 wrist; thumb 1-4; index 5-8; middle 9-12; ring 13-16; pinky 17-20.
//
// The model XML is built with arithmetic and square roots only, so every JavaScript engine builds the same text.

export const FINGERS = ['thumb', 'index', 'middle', 'ring', 'pinky'];
export const FINGER_LM = { thumb: [1, 2, 3, 4], index: [5, 6, 7, 8], middle: [9, 10, 11, 12], ring: [13, 14, 15, 16], pinky: [17, 18, 19, 20] };
const THUMB_JOINTS = [['cmc_abd', 2], ['cmc_flex', 1], ['cmc_twist', 0], ['mcp', 1], ['ip', 1]];
const FINGER_JOINTS = [['abd', 2], ['mcp', 1], ['pip', 1], ['dip', 1]];
export const JOINTS = Object.fromEntries(FINGERS.map((f) => [f, f === 'thumb' ? THUMB_JOINTS : FINGER_JOINTS]));
// segment k (proximal, middle, distal) follows joint SEG_AFTER[f][k]
const SEG_AFTER = Object.fromEntries(FINGERS.map((f) => [f, f === 'thumb' ? [2, 3, 4] : [1, 2, 3]]));
const THUMB_RANGES = [[-0.6, 0.9], [-0.4, 1.2], [-0.9, 0.9], [-0.3, 1.2], [-0.4, 1.5]];
const FINGER_RANGES = [[-0.45, 0.45], [-0.4, 1.65], [0.0, 1.9], [-0.1, 1.6]];
export const RANGES = Object.fromEntries(FINGERS.map((f) => [f, f === 'thumb' ? THUMB_RANGES : FINGER_RANGES]));
export const JOINT_NAMES = FINGERS.flatMap((f) => JOINTS[f].map(([j]) => `${f}_${j}`));
export const NQ = JOINT_NAMES.length; // 21
export const LIMITS = FINGERS.flatMap((f) => RANGES[f]);

export const HAND_LENGTH = { min: 0.15, max: 0.22, default: 0.185 };

// Canonical right hand in the palm frame, metres (wrist to middle tip about 0.193 m before scaling).
export const CANON = [
  [0.000, 0.000, 0.000],
  [0.025, 0.030, -0.010], [0.050, 0.052, -0.010], [0.075, 0.068, -0.008], [0.098, 0.078, -0.006],
  [0.090, 0.024, 0.000], [0.135, 0.028, 0.000], [0.160, 0.030, 0.000], [0.180, 0.031, 0.000],
  [0.093, 0.000, 0.000], [0.142, 0.000, 0.000], [0.171, 0.000, 0.000], [0.193, 0.000, 0.000],
  [0.087, -0.020, 0.000], [0.132, -0.024, 0.000], [0.160, -0.026, 0.000], [0.180, -0.027, 0.000],
  [0.078, -0.038, 0.000], [0.112, -0.046, 0.000], [0.132, -0.050, 0.000], [0.150, -0.053, 0.000],
];

// ---- small vector helpers ------------------------------------------------------------------------------------------
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const scl = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const norm = (a) => Math.sqrt(dot(a, a));
export const unit = (a) => { const n = norm(a) + 1e-12; return [a[0] / n, a[1] / n, a[2] / n]; };
const median = (xs) => { const s = [...xs].sort((a, b) => a - b), n = s.length; return n % 2 ? s[(n - 1) / 2] : (s[n / 2 - 1] + s[n / 2]) / 2; };
const r5 = (x) => { const v = Math.round(x * 1e5) / 1e5; return v === 0 ? 0 : v; };

/** Matrix as 3 columns [x, y, z]; apply: R v. */
export const mulMV = (R, v) => [R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2], R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
  R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2]];
/** R^T v (coordinates of v in the frame R). */
export const mulMtV = (R, v) => [dot(R[0], v), dot(R[1], v), dot(R[2], v)];

/** Palm frame of 21 landmarks ([x, y, z] each): { o, R } with R = [x, y, z] columns. */
export function palmFrame(lm) {
  const o = lm[0];
  const x = unit(sub(lm[9], o));
  const v = sub(lm[5], lm[17]);
  const y = unit(sub(v, scl(x, dot(v, x))));
  return { o, R: [x, y, cross(x, y)] };
}

/** Finger base rotation: x along the rest direction d (palm frame), z close to palm +z. */
export function baseFrame(d) {
  const x = unit(d);
  let z = [0, 0, 1];
  z = unit(sub(z, scl(x, dot(z, x))));
  return [x, cross(z, x), z];
}

/** Quaternion [w, x, y, z] of a rotation given as 3 columns. */
export function mat2quat(R) {
  const m00 = R[0][0], m11 = R[1][1], m22 = R[2][2];
  const m01 = R[1][0], m10 = R[0][1], m02 = R[2][0], m20 = R[0][2], m12 = R[2][1], m21 = R[1][2];
  const tr = m00 + m11 + m22;
  let q;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s];
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s];
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s];
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
  }
  if (q[0] < 0) q = q.map((v) => -v);
  const n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  return q.map((v) => v / n);
}

/** Rotation (3 columns) of a unit quaternion [w, x, y, z]. */
export function quat2mat(q) {
  const [w, x, y, z] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
    [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
    [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
  ];
}

// ---- hand shape ------------------------------------------------------------------------------------------------------

/** Length of a shape: wrist to the middle fingertip along the bones. */
export function shapeLength(shape) {
  const b = shape.middle.base, s = shape.middle.seg;
  return norm(b) + s[0] + s[1] + s[2];
}

export function scaleShape(shape, k) {
  return Object.fromEntries(FINGERS.map((f) => [f, {
    base: shape[f].base.map((v) => r5(v * k)), rest: [...shape[f].rest], seg: shape[f].seg.map((v) => r5(v * k)),
  }]));
}

/**
 * A hand shape from one or many frames of 21 landmarks (metres, any pose; an open hand is best).
 * Bone lengths and knuckle positions do not depend on the pose, so medians over frames are robust.
 * The result is scaled so its length is `handLength` and rounded to 0.01 mm.
 */
export function shapeFromLandmarks(frames, handLength) {
  const local = frames.map((lm) => { const { o, R } = palmFrame(lm); return lm.map((p) => mulMtV(R, sub(p, o))); });
  const med = (i, k) => median(local.map((l) => l[i][k]));
  const bone = (a, b) => median(frames.map((lm) => norm(sub(lm[a], lm[b]))));
  const shape = {};
  for (const f of FINGERS) {
    const [a, b, c, d] = FINGER_LM[f];
    const base = [med(a, 0), med(a, 1), med(a, 2)];
    let rest;
    if (f === 'thumb') rest = unit(sub(CANON[2], CANON[1]));
    else rest = unit([base[0], base[1], 0]);
    shape[f] = { base, rest: rest.map(r5), seg: [bone(a, b), bone(b, c), bone(c, d)] };
  }
  return scaleShape(shape, handLength / shapeLength(shape));
}

export const canonicalShape = (handLength = HAND_LENGTH.default) => shapeFromLandmarks([CANON], handLength);

/** A finger's length over the canonical finger's (open bounds), and a bone's part of its finger. */
export const FINGER_RATIO = [0.7, 1.35];
export const BONE_PART = [0.15, 0.55];

/**
 * Why a shape cannot drive the hand, or null. Bounds: the length; each finger's length near the canonical finger's;
 * each bone's part of its finger (a tracker's 3D landmarks do not keep anatomical bone ratios); each knuckle near the
 * canonical one.
 */
export function shapeProblem(shape) {
  if (!shape || typeof shape !== 'object') return 'no hand shape';
  for (const f of FINGERS) {
    const s = shape[f];
    if (!s || !Array.isArray(s.base) || s.base.length !== 3 || !Array.isArray(s.rest) || s.rest.length !== 3
      || !Array.isArray(s.seg) || s.seg.length !== 3) return `hand shape: ${f} is malformed`;
    if (![...s.base, ...s.rest, ...s.seg].every((v) => typeof v === 'number' && Number.isFinite(v))) return `hand shape: ${f} has a bad number`;
  }
  const L = shapeLength(shape);
  if (!(L >= HAND_LENGTH.min - 1e-9 && L <= HAND_LENGTH.max + 1e-9)) return `hand length ${L.toFixed(3)} m is outside ${HAND_LENGTH.min}-${HAND_LENGTH.max} m`;
  const ref = canonicalShape(L), k = L / HAND_LENGTH.default;
  for (const f of FINGERS) {
    const s = shape[f], c = ref[f];
    const fl = s.seg[0] + s.seg[1] + s.seg[2], r = fl / (c.seg[0] + c.seg[1] + c.seg[2]);
    if (!(r > FINGER_RATIO[0] && r < FINGER_RATIO[1])) return `hand shape: ${f} is out of proportion`;
    for (let i = 0; i < 3; i++) {
      const q = s.seg[i] / fl;
      if (!(q > BONE_PART[0] && q < BONE_PART[1])) return `hand shape: ${f} bone ${i + 1} is out of proportion`;
    }
    if (norm(sub(s.base, c.base)) > 0.03 * k) return `hand shape: ${f} knuckle is out of place`;
    const rn = norm(s.rest);
    if (!(rn > 0.999 && rn < 1.001)) return `hand shape: ${f} rest direction is not a unit vector`;
    if (f === 'thumb') { if (norm(sub(s.rest, c.rest)) > 1e-4) return 'hand shape: thumb rest direction differs'; }
    else if (s.rest[2] !== 0 || dot(s.rest, c.rest) < 0.9) return `hand shape: ${f} rest direction is out of place`;
  }
  return null;
}

// ---- forward kinematics (used by the tracking fit) -------------------------------------------------------------------

function rotCols(R, axis, a) {
  // R * rot(axis, a), R given as columns
  const c = Math.cos(a), s = Math.sin(a);
  const [X, Y, Z] = R;
  if (axis === 0) return [X, add(scl(Y, c), scl(Z, s)), add(scl(Y, -s), scl(Z, c))];
  if (axis === 1) return [add(scl(X, c), scl(Z, -s)), Y, add(scl(X, s), scl(Z, c))];
  return [add(scl(X, c), scl(Y, s)), add(scl(X, -s), scl(Y, c)), Z];
}

/** Palm-frame positions of the 3 distal landmarks of finger f for its joint angles q. */
export function fingerFk(shape, f, q, R0 = null) {
  let R = R0 || baseFrame(shape[f].rest);
  let p = shape[f].base;
  const out = [];
  const after = SEG_AFTER[f], J = JOINTS[f];
  let k = 0;
  for (let j = 0; j < J.length; j++) {
    R = rotCols(R, J[j][1], q[j]);
    while (k < 3 && after[k] === j) { p = add(p, scl(R[0], shape[f].seg[k])); out.push(p); k++; }
  }
  return out;
}

/** All 21 landmarks in the palm frame for the 21 joint angles q. */
export function fk(shape, q) {
  const lm = Array(21);
  lm[0] = [0, 0, 0];
  let i = 0;
  for (const f of FINGERS) {
    const n = JOINTS[f].length, ids = FINGER_LM[f];
    lm[ids[0]] = shape[f].base;
    const pts = fingerFk(shape, f, q.slice(i, i + n));
    for (let k = 0; k < 3; k++) lm[ids[k + 1]] = pts[k];
    i += n;
  }
  return lm;
}

function solveSym(A, b) {
  // Gaussian elimination with partial pivoting; A is n x n (array of rows), b length n.
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-18) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < n; r++) {
      const k = M[r][c] / M[c][c];
      for (let j = c; j <= n; j++) M[r][j] -= k * M[c][j];
    }
  }
  const x = Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let j = r + 1; j < n; j++) s -= M[r][j] * x[j];
    x[r] = s / M[r][r];
  }
  return x;
}

/** Fits the 21 joint angles to palm-frame landmarks, finger by finger, warm-started from the last fit. */
export class HandFitter {
  constructor(shape, smooth = 0.02) {
    this.shape = shape;
    this.smooth = smooth;
    this.q = Array(NQ).fill(0);
    this.base = Object.fromEntries(FINGERS.map((f) => [f, baseFrame(shape[f].rest)]));
  }

  fit(lmPalm) {
    const q = [...this.q];
    let i = 0;
    for (const f of FINGERS) {
      const n = JOINTS[f].length, ids = FINGER_LM[f].slice(1), lim = RANGES[f];
      const target = ids.map((k) => lmPalm[k]);
      const q0 = this.q.slice(i, i + n);
      const res = (x) => {
        const p = fingerFk(this.shape, f, x, this.base[f]);
        const r = [];
        for (let k = 0; k < 3; k++) for (let a = 0; a < 3; a++) r.push(p[k][a] - target[k][a]);
        for (let k = 0; k < n; k++) r.push(this.smooth * (x[k] - q0[k]));
        return r;
      };
      const clip = (x) => x.map((v, k) => Math.min(lim[k][1], Math.max(lim[k][0], v)));
      let x = clip(q0), r = res(x), cost = dot2(r), lam = 1e-3;
      for (let it = 0; it < 15; it++) {
        const J = [];
        for (let k = 0; k < n; k++) {
          const h = 1e-6, xp = [...x];
          xp[k] += h;
          const rp = res(xp);
          J.push(rp.map((v, m) => (v - r[m]) / h));
        }
        const A = Array.from({ length: n }, (_, a) => Array.from({ length: n }, (_, b) => dotv(J[a], J[b])));
        const g = J.map((col) => -dotv(col, r));
        let step = null, xn = null, rn = null, cn = Infinity;
        for (let tries = 0; tries < 6; tries++) {
          const Al = A.map((row, a) => row.map((v, b) => (a === b ? v * (1 + lam) + 1e-9 : v)));
          step = solveSym(Al, g);
          if (!step) { lam *= 10; continue; }
          xn = clip(x.map((v, k) => v + step[k]));
          rn = res(xn);
          cn = dot2(rn);
          if (cn < cost) break;
          lam *= 10;
        }
        if (!(cn < cost)) break;
        const moved = Math.max(...xn.map((v, k) => Math.abs(v - x[k])));
        x = xn; r = rn; cost = cn; lam = Math.max(1e-7, lam / 10);
        if (moved < 1e-6) break;
      }
      for (let k = 0; k < n; k++) q[i + k] = x[k];
      i += n;
    }
    this.q = q;
    return q;
  }
}
const dotv = (a, b) => { let s = 0; for (let i = 0; i < a.length; i++) s += a[i] * b[i]; return s; };
const dot2 = (a) => dotv(a, a);

// ---- MJCF --------------------------------------------------------------------------------------------------------------

export const PREFIX = 'h_';
const KP = { abd: 2.0, mcp: 3.0, pip: 2.0, dip: 1.2, cmc_abd: 3.0, cmc_flex: 3.0, cmc_twist: 2.0, ip: 1.5 };
const FMAX = { abd: 0.6, mcp: 0.9, pip: 0.6, dip: 0.35, cmc_abd: 0.9, cmc_flex: 0.9, cmc_twist: 0.5, ip: 0.45 };
const RADIUS = [0.0100, 0.0090, 0.0080]; // proximal, middle, distal at hand length 0.185

/** A number as XML text: fixed decimals, no negative zero. */
export const fx = (x, d) => { const s = x.toFixed(d); return /^-0\.?0*$/.test(s) ? s.slice(1) : s; };
const v6 = (v) => v.map((x) => fx(x, 6)).join(' ');

/** Body and actuator XML of the operator-sized hand. The root body `h_palm` has the free joint `h_root`. */
export function handXml(shape) {
  const P = PREFIX, k = shapeLength(shape) / 0.185;
  const rad = RADIUS.map((r) => r * k);
  const mcps = FINGERS.slice(1).map((f) => shape[f].base);
  const palmLen = mcps.reduce((s, b) => s + b[0], 0) / mcps.length;
  const ys = mcps.map((b) => b[1]), ymin = Math.min(...ys), ymax = Math.max(...ys);
  const th = 0.011 * k;
  const body = [`<body name="${P}palm" pos="0 0 0" gravcomp="1">`, `<freejoint name="${P}root"/>`,
    `<geom name="${P}palm_box" class="hand" type="box" size="${fx(palmLen / 2 * 0.92, 4)} ${fx((ymax - ymin) / 2 + rad[0] * 0.6, 4)} ${fx(th, 4)}" pos="${fx(palmLen / 2, 4)} ${fx((ymax + ymin) / 2, 4)} 0"/>`,
    `<site name="${P}palm_center" pos="${fx(palmLen * 0.6, 4)} 0 ${fx(-th, 4)}" size="0.004"/>`];
  for (const f of FINGERS.slice(1)) {
    const b = shape[f].base;
    body.push(`<geom name="${P}${f}_meta" class="hand" type="capsule" size="${fx(rad[0] * 0.9, 4)}" fromto="${fx(palmLen * 0.15, 4)} ${fx(b[1] * 0.5, 4)} 0 ${v6(b)}"/>`);
  }
  const acts = [];
  for (const f of FINGERS) {
    const J = JOINTS[f], rng = RANGES[f], first = f === 'thumb' ? 3 : 2, L = shape[f].seg;
    const names = J.map(([j]) => `${P}${f}_${j}`);
    const jxml = (i) => `<joint name="${names[i]}" class="hand" axis="${['1 0 0', '0 1 0', '0 0 1'][J[i][1]]}" range="${rng[i][0]} ${rng[i][1]}"/>`;
    body.push(`<body name="${P}${f}_1" pos="${v6(shape[f].base)}" quat="${v6(mat2quat(baseFrame(shape[f].rest)))}" gravcomp="1">`);
    for (let i = 0; i < first; i++) body.push(jxml(i));
    body.push(`<geom name="${P}${f}_g1" class="hand" type="capsule" size="${fx(rad[0], 4)}" fromto="0 0 0 ${fx(L[0], 5)} 0 0"/>`);
    body.push(`<body name="${P}${f}_2" pos="${fx(L[0], 5)} 0 0" gravcomp="1">`, jxml(first));
    body.push(`<geom name="${P}${f}_g2" class="hand" type="capsule" size="${fx(rad[1], 4)}" fromto="0 0 0 ${fx(L[1], 5)} 0 0"/>`);
    body.push(`<body name="${P}${f}_3" pos="${fx(L[1], 5)} 0 0" gravcomp="1">`, jxml(first + 1));
    body.push(`<geom name="${P}${f}_tip" class="hand_tip" type="capsule" size="${fx(rad[2], 4)}" fromto="0 0 0 ${fx(L[2] - rad[2], 5)} 0 0"/>`);
    body.push(`<site name="${P}${f}_tip" pos="${fx(L[2], 5)} 0 0" size="0.003"/>`, '</body></body></body>');
    J.forEach(([j], i) => acts.push(`<position name="${names[i]}" joint="${names[i]}" kp="${KP[j]}" dampratio="1" forcelimited="true" forcerange="${-FMAX[j]} ${FMAX[j]}" ctrlrange="${rng[i][0]} ${rng[i][1]}"/>`));
  }
  body.push('</body>');
  return { body: body.join('\n'), actuators: acts.join('\n') };
}
