# vector-sim: clutter-push engine spec

The clutter-push cell engine: the UR10e arm with its 2-finger gripper and an open table with 4, 8 or 12 parts
lying flat on it, simulated by `@mujoco/mujoco` (single-thread wasm). One part is the target: it is pushed and turned
to a goal pose, never grasped. Browsers, vector-env and the replay verifier run this code. Skill id `clutter-push`.

The files were copied from the bin-picking engine and trimmed; the two engines share no file and the bin-picking
engine does not change.

## 1. Files

| path | content |
|---|---|
| `src/actions.js`, `src/cell.js`, `src/episode.js`, `src/hash.js`, `src/rules.js` | the pinned files (section 2) |
| `src/node.js` | Node only: `SKILL`, `mujoco()`, `bundleFiles(dir, scene)`, `inside(root, p)`, `PIN_FILES`, `simPin()` |
| `src/bundle.js` | Node only: `MISSING`, `envDir()`, `pinnedVersion(dir)`, `findBundle()` (section 3) |
| `src/index.js` | the engine's exports (`@vector/sim/skills/clutter-push/src/index.js`) |
| `test/*.test.js`, `test/helpers.js`, `test/fixtures/` | tests; `fixtures/scenes.json` (scenes made by vector-env from seeds 3, 4, 5 and 6: 4, 8, 12 and 4 parts), `fixtures/logs.json` (recorded logs, section 7) |
| `README.md` | the engine's API |

There is no `bin/`: vector-env runs the processes (its `js/skills/clutter-push/bin/`).

## 2. Pinned files and `simPin()`

- `PIN_FILES` is `['actions.js', 'cell.js', 'episode.js', 'hash.js', 'rules.js']`.
- `simPin()` returns `{ skill, sim, code, mujoco, wasm }`: `skill` is `clutter-push`; `sim` the `version` of
  `js/package.json`; `code` the sha256 over `name\0content\0` of each pinned file in `PIN_FILES` order; `mujoco` the
  version of `@mujoco/mujoco`; `wasm` the sha256 of the `mujoco.wasm` it loads.
- The bin-picking engine's `simPin()` is unchanged by this engine.

## 3. Finding the asset bundle

As the bin-picking engine (`VECTOR_ENV_BUNDLE` or `VECTOR_SIM_BUNDLE`, `<vector-env>/bundle`, then
`<cache>/<version>`), except that `pinnedVersion()` reads `assets.version` of
`<vector-env>/vector_env/skills/clutter_push/env.yaml` only. `bundleFiles` refuses a path outside the bundle folder
in the same way.

## 4. Scene

A scene is `{ scene_id, xml, meta, checkpoint, state_hash, target, goal }` (vector-env makes it, see its
`skills/clutter-push/spec.md`). The engine reads:

- `meta.parts[i]` (`body`, `qpos`, `dof`, `hull_geoms`), `meta.robot` (`q0`, `arm_*`, `gripper_*`, `driver_qpos`,
  `tcp_site`, `joint_range`, `gripper_bodies`, `robot_bodies`, `pad_left`, `pad_right`), `meta.table` (`x` and `y`:
  the table top's sides as `[min, max]` in m, `z`: its surface; the xml's geom `table` is the top),
  `meta.tick_s`, `meta.substeps`, `meta.nbody`; a scene without `meta.table` does not load;
- `meta.config`: `control` (`hz`, `gripper_ctrl_max`, `closed_driver`, optionally `max_joint_speed`), `rules`
  (section 5);
- `meta.fill`: `mode` `place`, `spawns` (`part`, `pos`, `quat`, each part once), `settle_max_ticks`, `rest_speed`,
  `rest_ticks`;
- `meta.push`: `target` (the part index, equal to the scene's `target`), `ref` (the target's footprint centre in its
  body frame), `axis` and `up` (body-frame unit vectors: the axis whose heading is the target's yaw, and the axis that
  points up when it lies as at the start), `sym` (1, 2, 4 or 6: the yaw is compared modulo 2 pi / sym), and `goal`
  (`x`, `y` of the footprint centre, `yaw`, `cos`, `sin` of the yaw).

The xml has a body `goal` with a geom `goal_marker` (the target's mesh at the goal pose, `contype` and `conaffinity`
0): it never collides and does not change the motion of anything. (It adds a body, so the state is 6 zeros longer
than without it: `xfrc_applied`.)

## 5. Rules

`PushMonitor` (`src/rules.js`) gives the verdict of a try, tick by tick, from `meta.config.rules`; a missing key takes
its default (`RULE_DEFAULTS`). The try's time limit is `rules.try_s` (vector-env may set it per call).

| key | default | meaning |
|---|---|---|
| `try_s` | 60 | time limit of a try (s) |
| `pos_tol` | 0.05 | largest distance (m) of the target's footprint centre from the goal's, in xy |
| `yaw_tol` | 0.1 | largest yaw error (rad), modulo 2 pi / `sym` |
| `flat_tol` | 0.2 | largest tilt (rad) of the target's up axis at the goal |
| `hold_s` | 0.5 | how long (s) the target must stay on the goal, at rest |
| `rest_speed`, `rest_spin` | 0.02, 0.3 | at rest: linear speed below m/s, angular speed below rad/s |
| `lift_dz` | 0.015 | `lifted` once the target's centre of mass is higher than at the start of the try by more (m) |
| `pinch_cos` | -0.5 | `pinched` when the cosine between the two pads' contact normals is at most this |
| `disturb_m` | 0.03 | `disturbed` once another part's centre of mass is farther (m, 3D) from its start |
| `table_hit_force` | 75 | `table_hits`: ticks with a robot-vs-table contact force above this (N) |

Each tick, in this order (the first that holds ends the try):

1. `physics_error`: MuJoCo reset a diverged state during the tick.
2. `pinched`: a left pad body and a right pad body (`meta.robot.pad_left`, `pad_right`) touch the target in the same
   tick, from opposite sides: the cosine between the sums of their contact normals (pointing into the target) is at
   most `pinch_cos`. Both pads on the same face (a push with the closed fingers) is no pinch.
3. `lifted`: the target's centre of mass is more than `lift_dz` above where it was at the start of the try.
4. `dropped`: a part (the target too) is off the table: its centre of mass is outside the table top's `x` or `y`
   sides or below its surface `z` (`part` names the first such part).
5. `disturbed`: another part's centre of mass moved more than `disturb_m` from where it was at the start of the try
   (`part` names the first such part).
6. `success`: the target's footprint centre is within `pos_tol` of the goal, its yaw error (modulo 2 pi / `sym`)
   within `yaw_tol`, its up axis within `flat_tol` of vertical and it is at rest, for `hold_s` in a row (the tick it
   first holds counts as 0).
7. `timed_out`: `try_s` passed, or the player gave up (`detail` `gave up`).

`OUTCOMES` is `success, lifted, pinched, dropped, disturbed, timed_out`; `FAILURES` the last five; `PHYSICS_ERROR`
`physics_error`.

The yaw and tilt tests use only `+ - * /` and `Math.sqrt` (the cosine of the tolerances by `cosSeries`, a Taylor
series), so every JavaScript engine gives the same verdicts. The metrics may use other functions.

A verdict is `{ outcome, t, part, detail }` and the metrics: `tcp_path_m`, `joint_path_rad`, `table_hits`,
`max_move_m` (the largest move of another part), `max_lift_m` (the target's largest rise), `goal_dist_m` and
`goal_yaw_rad` (distance and yaw error, modulo the symmetry, at the verdict).

## 6. Engine

- One control tick is `meta.substeps` (10) physics steps of 5 ms. A row is 6 arm joint targets (rad) and the grip,
  0 (open) to 1 (closed). With `control.max_joint_speed` each arm target moves at most that speed x `tick_s` from the
  target in force (`limitTargets`), as in the bin-picking engine.
- `Episode`: `beginFill()` / `fillStep()` put every part at its spawn pose at once and step with the arm held at
  `q0`, grip open, until the parts are slower than `rest_speed` for `rest_ticks` ticks or `settle_max_ticks` ticks
  passed; `fill.outside` lists the parts that ended off the table (vector-env refuses such scenes).
  `sealSetup()` snapshots the state: `checkpoint()` (`{ state, active, ticks, tries }`) and `cell.hash()` are the
  scene's `checkpoint` and `state_hash`. `restoreCheckpoint(cp)` (or `Episode.restoreCheckpoint(cell, cp)`) puts a
  cell back there. `beginTry(target)` (the scene's target only), then `stepTry(row, giveUp = false)` per tick returns
  `null` or the verdict; a try starts only from a restored checkpoint.
- `cell.hash()`: fnv64 of the MuJoCo integration state and the parts' active flags (16 hex characters).
- `replayRows(cell, { checkpoint, target }, rows, { limit, every, hold })`: restores the checkpoint and runs a try with
  the rows; `marks` holds `[tick, cell.hash()]` every `every` ticks and at the verdict; with `hold` the last row (or
  the arm where it is, grip open) is held until the verdict, else `extra` counts rows after the verdict and `outcome`
  is `null` without one. Returns `{ outcome, part, detail, tick, t, rows, extra, held, hash, marks }` and the
  metrics.
- `probe(cell, checkpoint, { ticks, every })`: the fixed 40-tick motion of the bin-picking engine from the checkpoint,
  a hash every 5 ticks, then the checkpoint again.

## 7. Formats

Unchanged from the bin-picking engine: `vector-actions/1` (`ACTIONS_FORMAT`: rows of 7 float64, `rowsHash` FNV-1a 64,
`EMPTY_ROWS_HASH` `cbf29ce484222325`, `encodeRows`/`decodeRows` base64), `vector-console/1` (`CHAIN_FORMAT`:
`chainSeed`, `chainNext`). The bin-picking `vector-episode/2` log of units is not part of this engine: a clutter-push
play is one try, checked with `replayRows`.

## 8. Tests

`npm test` in `js/` runs `test/*.test.js` here; without a bundle they skip and say why.

- `scene.test.js`: the fill reproduces each fixture scene's checkpoint and state hash; the goal marker does not
  collide; a recorded log replays to the same per-tick hashes in two cells; the probe; the row hash and chain
  vectors; `simPin()`; a scene without `meta.table` does not load.
- `rules.test.js`: each rule fires on its recorded log (`success`, `lifted`, `pinched`, `dropped`, `disturbed`,
  `timed_out`), with the recorded per-10-tick hashes, verdict tick and final hash; the success log on the scene's own
  goal does not succeed; a rule setting changes the verdict; `physics_error`; the monitor on synthetic ticks (hold
  time, yaw modulo the symmetry, pinch sides, lift, a fall off the table, disturb, table hits, time limit).
- The recorded logs are fixed rows of straight tool moves: a push with the closed fingers whose end pose is the
  crafted goal of the success log (`goal` in the log), an open-finger descent onto the target then a close and a rise
  that tips it up (`lifted`), an open-finger descent around the target then a close (`pinched`), a long push off the
  table's edge (`dropped`), a push of another part (`disturbed`), the arm held still with `try_s` 3 (`timed_out`).

## 9. The task against DAPL

The task follows the tabletop setting of DAPL (non-prehensile rearrangement of a target in clutter, arXiv
2603.09882). The same: an open table; 4, 8 or 12 objects; the target starts in a central region of 0.3 m x 0.6 m
(x ± 0.15 m, y ± 0.3 m about its centre); the goal is at least 0.15 m from the start, at any yaw; success is the
target within 0.05 m and 0.1 rad of its goal; a try ends when an object falls off the table. The differences:

- The objects are parts of the asset bundle's library (machined, moulded, turned and sheet parts, about 80–280 mm),
  lying flat on a face; the target is one that passed a push test: pushed straight from four sides and off-centre
  from two, it stays on its face, moves the way it is pushed and stops soon after.
- The central region is centred 0.75 m in front of the arm's base; the goal is on the table, within the arm's reach
  and clear of the other parts' footprints.
- The target's yaw is compared modulo its symmetry; at the goal it must lie flat as at the start and be at rest for
  0.5 s.
- A try also ends as a failure when the target is grasped (`pinched`) or lifted (`lifted`), or another part moves
  more than 30 mm (`disturbed`).
- A try lasts at most 60 s now; one try per play, from the scene's checkpoint.
- The arm is driven one row of joint targets per tick (20 Hz).
