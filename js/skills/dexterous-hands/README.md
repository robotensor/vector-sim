# dexterous-hands engine

A hand tracked by an ordinary camera drives an operator-sized simulated hand on virtual objects. The page runs a
play; anyone replays its log and gets the same world, bit for bit. The full rules are in [spec.md](spec.md).

```js
import { mujoco } from '@vector/sim/skills/dexterous-hands/src/node.js';
import { drawScene, calibrate, Play, verify, focal } from '@vector/sim/skills/dexterous-hands/src/index.js';

const mj = await mujoco();
const scene = drawScene('relocate', 'seed-1');
const cam = { w: 640, h: 480, f: focal(640, 60) };
const { shape, chirality } = calibrate(calibrationFrames, cam, 0.185); // a flat FRAME array
const play = new Play(mj, { scene, shape, handLength: 0.185, chirality, cam });
play.clutch(true);
// every camera frame: play.addFrame(msSinceStart, imageLandmarks, worldLandmarks)  (null, null when no hand)
// every 20 ms:        play.step()  -> progress, or null when the play ended
```

- `drawScene(task, seed)`: tasks `relocate`, `flip_mug`, `open_door`.
- `HandWorld`: the physics of one scene; `step(row)` runs one 20 ms tick.
- `Mapper`: tracking frames to rows (palm position, palm rotation, 21 finger targets).
- `verify(mj, job)`: replays a log and checks it (spec section 6). `bin/verify.mjs` reads one job from stdin;
  `bin/serve.mjs` answers one JSON request per line (pin, draw, setup, xml, verify).

Tests: `npm test` in `js/`.
