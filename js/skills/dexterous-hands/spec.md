# vector-sim: dexterous-hands engine spec

The dexterous-hands engine: a person's hand, tracked by an ordinary camera, drives an operator-sized simulated hand
that manipulates virtual objects in `@mujoco/mujoco` (single-thread wasm). The browser runs a play; a replay of its log
gives the same world, bit for bit, on any machine with the same MuJoCo build. No asset bundle: every scene is built
from primitives.

## 1. Files

| path | content |
|---|---|
| `src/hand.js` | hand kinematics (21 joints), hand shapes, the finger fit, the hand's MJCF |
| `src/tasks.js` | scenes: draw from a seed, problems, world MJCF, task text |
| `src/world.js` | `HandWorld`: one scene's physics, the 20 ms tick, progress and success |
| `src/mapping.js` | tracking frames → rows: depth from hand size, filter, clutch, calibration |
| `src/play.js` | `Play`: frames and clutch events in, one row per tick, the log and its summary |
| `src/verify.js` | `verify(mj, job)`: replay of a log, checks, verdict |
| `src/hash.js` | fnv64, base64 of typed arrays, the seeded random numbers |
| `src/node.js` | Node only: `mujoco()`, `PIN_FILES`, `simPin()` |
| `src/index.js` | the exports of the engine |
| `bin/verify.mjs` | one verify job (JSON) on stdin → the verdict (JSON) on stdout |
| `bin/serve.mjs` | one JSON request per stdin line (`pin`, `draw`, `setup`, `xml`, `verify`) → one JSON answer per stdout line |
| `test/` | tests (`npm test` in `js/`) |

## 2. Determinism

- Everything that decides a world state (scene XML, the tick, success rules) uses + − × ÷ and square roots only, or
  runs inside MuJoCo. Equal rows give bit-equal states in every JavaScript engine with the same `mujoco.wasm`.
- The finger fit and the filter use sin, cos and exp, whose last bits may differ between JavaScript engines. So a log
  carries its rows, and a replay checks each row against the row its frames give within a tolerance (section 6).
- `simPin()` returns `{ sim, code, mujoco, wasm }`: the package version, sha256 over `name\0content\0` of each file of
  `PIN_FILES` (`hand.js, hash.js, mapping.js, play.js, tasks.js, verify.js, world.js`, in that order), the MuJoCo
  version and the sha256 of its wasm. A runtime whose `code` or `wasm` differs is another engine.

## 3. Hand

- Palm frame (right hand): origin at the wrist landmark, +x toward the middle knuckle, +y toward the index side,
  +z = x × y (back of the hand). Landmarks: 0 wrist; thumb 1–4; index 5–8; middle 9–12; ring 13–16; pinky 17–20.
- 21 joints: thumb `cmc_abd cmc_flex cmc_twist mcp ip`, each finger `abd mcp pip dip`; ranges in `RANGES`.
- A shape is `{ <finger>: { base: [3], rest: [3], seg: [3] } }` in metres, rounded to 0.01 mm. Its length (wrist to the
  middle tip along the bones) is 0.15–0.22 m. `shapeProblem(shape)` refuses a shape with a finger outside 0.7–1.35 ×
  the canonical finger of its length (`FINGER_RATIO`), a bone outside 15–55 % of its finger (`BONE_PART`), a knuckle
  more than 3 cm × length/0.185 from the canonical one, or rest directions that differ from the rules (fingers in the
  palm plane, the thumb's fixed).
- The simulated hand: a free palm body `h_palm` (gravity compensated), capsule bones, position servos per joint with
  force limits (`KP`, `FMAX` in `hand.js`), contact type 2 (no self-collision).

## 4. Scenes

`drawScene(task, seed)` → `{ format: 'dexterous-scene/1', task, seed, params, start: { pos, quat } }`; parameters
rounded to 0.1 mm. `sceneProblem` refuses any scene that is not exactly the draw of its seed.

| task | parameters | success |
|---|---|---|
| `relocate` | can position, radius 2.9–3.6 cm, half height 5.0–6.8 cm, mass 0.2–0.4 kg; target 0–12 cm ahead, 12–22 cm up | the can's centre stays within 5 cm of the target for 25 ticks in a row |
| `flip_mug` | mug lying on its side (handle toward the operator), mass 0.12–0.2 kg | upright within 25°, slower than 5 cm/s, on the table |
| `open_door` | door position, handle spring 0.5–0.8 N·m/rad; latched until the handle turns past 0.35 rad | door open past 0.6 rad |

Timestep 2 ms, implicitfast, elliptic cones, impratio 10, contacts solref 0.005.

## 5. Tick and play

- A tick is 20 ms (10 steps). A row is 28 numbers: palm position, palm quaternion [w, x, y, z], 21 finger targets.
  `cleanRow` refuses non-finite rows, normalises the quaternion (unless it is within 1e-9 of unit) and clamps the
  fingers to their ranges; cleaning a clean row changes nothing. Between rows targets move linearly.
- The palm follows its target by a spring-damper wrench (400 N/m capped at 25 N; 6 N·m/rad capped at 1.5 N·m,
  critically damped). No grasp assist.
- Tracking frames (`FRAME` = 107 float32): time in whole ms since the play started, hand flag, 21 image landmarks
  (0–1 of the picture), 21 metric hand-centred landmarks (camera axes). A left hand is mirrored into a right hand.
- `Mapper`: depth from the hand length (scale the 3D landmarks, solve the translation by least squares), One-Euro
  filter (min cutoff 1 Hz, β 0.3), finger fit (per finger, warm started, bounded), clutch-relative wrist position
  (camera → world `[-x, -z, -y]`, clamped to the workspace box), absolute orientation.
- Per tick: the clutch events of the tick, then every new frame, then the row (the mapper's, or the last row before
  the first engage), then the world step. A clutch-in anchors at the palm's position before the tick.
- A play ends 25 ticks after its success, or at its limit (default 2000 ticks, 40 s).
- `calibrate(frames, cam, handLength)`: the hand shape (medians over frames with a hand, at least 10) and the
  chirality that fits better.

## 6. Log and verify

Log `dexterous-play/1`: `{ format, frames (base64 float32), nf (base64 int32: frames taken after each tick), rows
(base64 float64), events: [{ tick, on }], summary: { ticks, success, success_tick, max_pen_mm, unstable, tracked,
hash } }`.

`verify(mj, job)` with `job = { scene, shape, hand_length, chirality, cam: { w, h, f }, log, limit_ticks?, rules?,
tol?, perturbs?, qpos_every? }`:

1. Setup: the scene is its seed's draw, the shape passes, `hand_length` is the shape's length (±0.2 mm), the camera
   is 160–4096 px with a 30–120° field of view.
2. Log: readable arrays of matching sizes; frame times whole, in order, and in step with the ticks that took them (not
   more than 120 ms ahead of the tick's end, not more than 1500 ms behind); every frame taken; clutch events
   alternate, one per tick at most.
3. Replay: every logged row is clean and within the tolerance of the mapper's row (palm 1 mm, quaternion 0.005, finger
   0.02 rad); the world steps with the logged row; the play ends exactly where the log ends; `ticks`, `success_tick`
   and the state `hash` equal the log's.
4. Stress replays: the same rows, open loop, with friction and object mass × 0.9 / 1.1 (4 worlds): `robust.passed`.
5. Accepted when: the task is done, the world stayed stable, the deepest penetration is at most 1.5 mm, and the hand
   was tracked (a frame with a hand within the last 8 ticks) in at least 80% of the ticks from the first clutch-in.
   `rules.robust_min` (default 0) can also require stress replays to succeed.

`ok` means the log is genuine; `accepted` means it also passed the rules; `reasons` lists the failed rules.
`qpos_every: k` adds the qpos of every k-th tick (base64 float32) for drawing.
