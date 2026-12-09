// Scenes: a task (relocate, flip_mug, open_door) with drawn parameters, its world XML and its success rule.
// A scene is plain JSON: { format, task, seed, params, start: { pos, quat } }. Its XML is built with arithmetic only.

import { rng } from './hash.js';
import { handXml, fx } from './hand.js';

export const SCENE_FORMAT = 'dexterous-scene/1';
export const TASKS = ['relocate', 'flip_mug', 'open_door'];

// Palm down, fingers pointing away from the operator (+y), back of the hand up: 90 degrees about z.
const START_QUAT = [0.7071067811865476, 0, 0, 0.7071067811865476];
const START = { relocate: [0, -0.24, 0.2], flip_mug: [0, -0.24, 0.2], open_door: [0, -0.05, 0.2] };

const r4 = (x) => { const v = Math.round(x * 1e4) / 1e4; return v === 0 ? 0 : v; };

/** Task facts shown to the player (one line each). */
export const TASK_TEXT = {
  relocate: 'Pick up the can and hold it inside the green ball for half a second.',
  flip_mug: 'Stand the mug upright on its base.',
  open_door: 'Turn the handle down and pull the door open.',
};

/** Draws a scene of `task` from a text seed. Same seed, same scene, on every machine. */
export function drawScene(task, seed) {
  if (!TASKS.includes(task)) throw new Error(`unknown task ${task}`);
  const u = rng(`${task}:${seed}`);
  const U = (a, b) => r4(a + (b - a) * u());
  let params;
  if (task === 'relocate') {
    params = { obj: [U(-0.06, 0.06), U(-0.02, 0.06)], target: [U(-0.12, 0.12), U(0.0, 0.12), U(0.12, 0.22)],
      radius: U(0.029, 0.036), half: U(0.05, 0.068), mass: U(0.2, 0.4) };
  } else if (task === 'flip_mug') {
    params = { obj: [U(-0.04, 0.04), U(0.0, 0.05)], mass: U(0.12, 0.2) };
  } else {
    params = { door: [U(-0.03, 0.03), U(0.18, 0.22)], spring: U(0.5, 0.8) };
  }
  return { format: SCENE_FORMAT, task, seed: String(seed), params, start: { pos: [...START[task]], quat: [...START_QUAT] } };
}

/** Why a scene cannot be played, or null. */
export function sceneProblem(scene) {
  if (!scene || scene.format !== SCENE_FORMAT) return 'unknown scene format';
  if (!TASKS.includes(scene.task)) return `unknown task ${scene.task}`;
  let want;
  try { want = drawScene(scene.task, scene.seed); } catch (e) { return e.message; }
  if (JSON.stringify(want) !== JSON.stringify(scene)) return 'the scene is not the draw of its seed';
  return null;
}

const WALLS = [['0.0380', '0.0000', '0.0000'], ['0.0307', '0.0223', '0.6283'], ['0.0117', '0.0361', '1.2566'],
  ['-0.0117', '0.0361', '1.8850'], ['-0.0307', '0.0223', '2.5133'], ['-0.0380', '0.0000', '3.1416'],
  ['-0.0307', '-0.0223', '3.7699'], ['-0.0117', '-0.0361', '4.3982'], ['0.0117', '-0.0361', '5.0265'],
  ['0.0307', '-0.0223', '5.6549']];

function worldXml(scene) {
  const p = scene.params;
  if (scene.task === 'relocate') {
    const o = p.obj, t = p.target;
    return { body: `
<body name="obj" pos="${fx(o[0], 4)} ${fx(o[1], 4)} ${fx(p.half + 0.001, 4)}">
  <freejoint name="obj_free"/>
  <geom name="obj_g" class="object" type="cylinder" size="${fx(p.radius, 4)} ${fx(p.half, 4)}" mass="${fx(p.mass, 4)}" rgba="0.85 0.35 0.2 1"/>
</body>
<site name="target" pos="${fx(t[0], 4)} ${fx(t[1], 4)} ${fx(t[2], 4)}" size="0.025" rgba="0.2 0.9 0.3 0.35" type="sphere"/>`, eq: '' };
  }
  if (scene.task === 'flip_mug') {
    const o = p.obj, wall = fx(p.mass * 0.1, 5);
    const walls = WALLS.map(([x, y, a]) => `<geom class="object" type="box" size="0.0045 0.0115 0.045" pos="${x} ${y} 0.045" euler="0 0 ${a}" mass="${wall}" rgba="0.3 0.5 0.85 1"/>`).join('\n  ');
    // The mug lies on its side (axis along world -x), handle toward the operator (-y).
    return { body: `
<body name="obj" pos="${fx(o[0], 4)} ${fx(o[1], 4)} 0.044" xyaxes="0 -1 0 0 0 1">
  <freejoint name="obj_free"/>
  <geom name="obj_g" class="object" type="cylinder" size="0.042 0.004" pos="0 0 0.004" mass="${fx(p.mass * 0.25, 5)}" rgba="0.3 0.5 0.85 1"/>
  ${walls}
  <geom class="object" type="capsule" size="0.006" fromto="0.042 0 0.075 0.068 0 0.065" mass="0.01" rgba="0.3 0.5 0.85 1"/>
  <geom class="object" type="capsule" size="0.006" fromto="0.068 0 0.065 0.068 0 0.025" mass="0.01" rgba="0.3 0.5 0.85 1"/>
  <geom class="object" type="capsule" size="0.006" fromto="0.068 0 0.025 0.042 0 0.018" mass="0.01" rgba="0.3 0.5 0.85 1"/>
</body>`, eq: '' };
  }
  const d = p.door;
  return { body: `
<body name="frame" pos="${fx(d[0], 4)} ${fx(d[1], 4)} 0">
  <geom class="fixture" type="box" size="0.01 0.01 0.16" pos="-0.17 0 0.16"/>
  <geom class="fixture" type="box" size="0.01 0.01 0.16" pos="0.17 0 0.16"/>
  <geom class="fixture" type="box" size="0.18 0.01 0.01" pos="0 0 0.33"/>
  <body name="door" pos="0.155 0 0.16">
    <joint name="door_hinge" type="hinge" axis="0 0 1" range="-0.05 1.7" damping="0.3" frictionloss="0.05"/>
    <geom name="obj_g" class="object" type="box" size="0.15 0.008 0.15" pos="-0.152 0 0" mass="0.6" rgba="0.65 0.5 0.3 1"/>
    <body name="handle" pos="-0.26 -0.03 0.0">
      <joint name="handle_hinge" type="hinge" axis="0 1 0" range="-0.05 1.2" damping="0.02" stiffness="${fx(p.spring, 4)}" springref="0"/>
      <geom class="object" type="cylinder" size="0.008 0.02" pos="0 0.012 0" euler="1.5708 0 0" mass="0.02" rgba="0.8 0.8 0.8 1"/>
      <geom class="object" type="capsule" size="0.009" fromto="0 -0.008 0 0.075 -0.008 0" mass="0.03" rgba="0.8 0.8 0.8 1"/>
    </body>
  </body>
</body>`, eq: '<equality><joint name="latch" joint1="door_hinge" polycoef="0 0 0 0 0" active="true"/></equality>' };
}

/** The whole MJCF of a scene with the operator's hand (shape) in it. */
export function sceneXml(scene, shape) {
  const h = handXml(shape), w = worldXml(scene);
  return `<mujoco model="dexterous_${scene.task}">
<compiler angle="radian" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
<visual><global offwidth="1280" offheight="960"/><quality shadowsize="2048"/><map znear="0.01"/></visual>
<default>
  <geom solref="0.005 1" solimp="0.95 0.99 0.001"/>
  <default class="hand"><geom contype="2" conaffinity="1" friction="1.0 0.02 0.001" density="1000" rgba="0.93 0.76 0.65 1"/>
    <joint armature="0.002" damping="0.03"/></default>
  <default class="hand_tip"><geom contype="2" conaffinity="1" condim="4" friction="1.2 0.02 0.001" density="1000" rgba="0.93 0.76 0.65 1"/></default>
  <default class="object"><geom contype="1" conaffinity="3" condim="4" friction="1.0 0.02 0.001"/></default>
  <default class="fixture"><geom contype="1" conaffinity="3" rgba="0.5 0.5 0.55 1"/></default>
</default>
<asset>
  <texture name="grid" type="2d" builtin="checker" rgb1=".82 .82 .80" rgb2=".74 .74 .72" width="512" height="512"/>
  <material name="table" texture="grid" texrepeat="8 8" reflectance="0.05"/>
</asset>
<worldbody>
  <light name="top" pos="0 0 1.2" dir="0 0 -1" directional="true" diffuse="0.7 0.7 0.7" castshadow="true"/>
  <light name="fill" pos="0.5 -0.6 0.8" dir="-0.5 0.6 -0.8" diffuse="0.3 0.3 0.3" castshadow="false"/>
  <geom name="table" type="box" size="0.45 0.45 0.02" pos="0 0.05 -0.02" material="table" contype="1" conaffinity="3"/>
  <geom name="floor" type="plane" size="3 3 0.1" pos="0 0 -0.75" rgba="0.3 0.3 0.32 1" contype="1" conaffinity="3"/>
  <camera name="front" pos="0 -0.62 0.42" xyaxes="1 0 0 0 0.55 0.83" fovy="50"/>
  <camera name="side" pos="0.55 0.0 0.12" xyaxes="0 1 0 -0.2 0 1" fovy="50"/>
  ${h.body}
  ${w.body}
</worldbody>
${w.eq}
<actuator>
${h.actuators}
</actuator>
</mujoco>`;
}
