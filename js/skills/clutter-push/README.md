# clutter-push engine

The clutter-push cell engine of vector-sim: the UR10e arm with its 2-finger gripper over an open table with parts lying
on it, simulated by MuJoCo compiled to WebAssembly (`@mujoco/mujoco` 4.0.1). One part is the target: push and turn it
to its goal pose among the others, without grasping it. The console in the browser and the replay verifier run the
same JavaScript on the same `.wasm`, so equal rows give bit-equal states.

Scenes come from vector-env (`vector-env --skill clutter-push scene --seed N`); this engine only runs them. Paths
below are relative to this folder (`js/skills/clutter-push/`); the spec is [spec.md](spec.md), the repository is
described in [../../../README.md](../../../README.md).

| path | content |
|---|---|
| `src/` | the engine; `src/index.js` holds its exports |
| `test/` | the tests, `test/helpers.js` and the fixture scenes and logs in `test/fixtures/` |

```js
import { Cell, Episode, replayRows } from '@vector/sim/skills/clutter-push/src/index.js';
import { mujoco, bundleFiles, simPin } from '@vector/sim/skills/clutter-push/src/node.js';
```

## The task

- The table holds 4, 8 or 12 parts lying flat, settled by the physics. One of them is the target; its goal pose (x, y
  and yaw on the table) is shown by a green copy of it, `goal_marker`, that collides with nothing.
- A play is one try from the scene's checkpoint. Each tick (1/20 s) takes a row: 6 arm joint targets (rad) and the
  grip, 0 (open) to 1 (closed).
- The try ends at the first of:

| outcome | when |
|---|---|
| `pinched` | both finger pads press the target from opposite sides in the same tick (a grasp) |
| `lifted` | the target's centre of mass rises more than 15 mm above where it started |
| `dropped` | a part (the target too) falls off the table: its centre of mass leaves the table top's sides or goes below its surface |
| `disturbed` | another part moves more than 30 mm from where it started |
| `success` | the target's footprint centre is within 50 mm of the goal, its yaw within 0.1 rad (modulo its symmetry), it lies flat and at rest, for 0.5 s |
| `timed_out` | the time limit passed (now 60 s), or the player gave up |
| `physics_error` | the simulation diverged and MuJoCo reset it |

These numbers are the scene's settings now (`meta.config.rules`); each scene carries its own.

## API

| export | use |
|---|---|
| `await mujoco()` (`node.js`) | the MuJoCo wasm module, loaded once |
| `bundleFiles(dir, scene)` (`node.js`) | the meshes a scene names, read from the bundle folder `dir` |
| `Cell.create(mj, files, scene)`, `cell.dispose()` | a cell for `scene` (`{ xml, meta }`); free it when done |
| `Episode.restoreCheckpoint(cell, scene.checkpoint)` | the cell at the scene's start; an `Episode` ready for a try |
| `ep.beginTry(scene.target)`, `ep.stepTry(row, giveUp)` | start the try, then one tick: `null` while it runs, then the verdict `{ outcome, t, part, detail, ...metrics }` |
| `cell.hash()` | 16 hex characters: the state hash compared on replay |
| `cell.ctrl()`, `cell.proprio()`, `cell.tcp()` | the row in force; the arm joints and grip; the tool point |
| `replayRows(cell, { checkpoint, target }, rows, { every, hold })` | a whole try from the checkpoint with `rows` (`number[][]`, flat, `Float64Array` or base64): verdict, tick, `marks` (`[tick, hash]` every `every` ticks), final hash, metrics |
| `probe(cell, checkpoint)` | a fixed 40-tick motion and its hashes: the startup self-test |
| `rowsHash`, `encodeRows`, `decodeRows`, `chainSeed`, `chainNext` | the row log formats `vector-actions/1` and `vector-console/1` (the same as bin-picking) |
| `PushMonitor`, `RULE_DEFAULTS`, `OUTCOMES`, `FAILURES`, `PHYSICS_ERROR` | the rules (`src/rules.js`) |
| `simPin()` (`node.js`) | `{ skill, sim, code, mujoco, wasm }`: two runtimes with the same pin step the same rows to the same states |

The metrics of a verdict: `tcp_path_m`, `joint_path_rad`, `table_hits`, `max_move_m` (the largest move of another
part), `max_lift_m`, `goal_dist_m`, `goal_yaw_rad`.

```mermaid
flowchart LR
  SC["scene: xml, meta, checkpoint"] --> CELL["Cell"]
  CELL --> EP["Episode.restoreCheckpoint"]
  EP --> T["beginTry(target)"]
  T --> S["stepTry(row) per tick"]
  S --> R["PushMonitor: the verdict"]
  ROWS["the rows"] --> RP["replayRows: marks, verdict, final hash"]
```

## Tests

```bash
cd js && npm test
```

The tests need the asset bundle and find it as the bin-picking engine does (`VECTOR_ENV_BUNDLE`, the `bundle/` of the
vector-env checkout beside this one, or `~/.cache/vector-env/assets/<version>`, the version read from
`vector-env/vector_env/skills/clutter_push/env.yaml`); without one they skip and say why.

## License

Apache-2.0 ([LICENSE](../../../LICENSE)).
