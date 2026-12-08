# The LoH code on the robot

This folder is a copy of the `loh` package, for the E2 test on the Franka arm. Read [LOH.md](../LOH.md) first for the method.

## Sources

| Part | Source | Commit | Change |
|---|---|---|---|
| `loh/*.py` | `ssrhaso/library-of-hands` (private), folder `loh/` | `b3ac15fedb7036bcfbfd6ca2ec5e6da18617f067` | None. The tests, examples and scripts of that repository are not copied |
| `robot/vjepa_adapter.py` | the private project code, file `memwm/vjepa/model.py` | `043ca15758b486dd319c1cd65b06a564f726ff1c` | One change: the paths import is replaced by `VJEPA_REPO` and `VJEPA_CKPT` (the defaults of `robot/vjepa_planner.py`) |

Do not edit the files in `loh/`. If the method needs a change for the robot, write the change and the reason in LOG.md before the counted runs (LOH.md, "Rules").

## Install

- `loh`: numpy 1.24 or later and torch 2.1 or later. Nothing else. `import loh` does not import `loh/lewm.py`. That file is for the LeWM tasks of the paper and needs extra packages; the robot does not use it.
- `robot/vjepa_adapter.py`: torch with CUDA, numpy, the official `vjepa2` clone at commit `204698b` (it imports `src.hub.backbones`) and the checkpoint `vjepa2-ac-vitg.pt`. These are the same files that `robot/vjepa_planner.py` uses.

## Public API

```python
import pickle
from loh import LoH

agent = LoH(model, mean, std, threshold, clip=False, device="cuda", gain=g)

agent.start_episode()                    # at the start of each episode: the library gives the first map
for each move:
    agent.before_plan(z, goal, {})       # reads the queued moves and chooses the map
    M, b, d = agent.M, agent.b, agent.d  # the chosen map: 2 x 2 matrix, offset, delay (torch)
    ...                                  # plan through the map, send the command itself to the arm
    agent.observe(z, c, z_next, success) # after the move; success=True only when the goal is reached
agent.end_episode(success)               # the library learns from the episode

agent.choice                             # the last decision: map, source, posterior, cut
agent.library.snapshot()                 # one row for each stored hand (for LOG.md)

# keep the library between sessions (never pickle the model)
pickle.dump(dict(library=agent.library, episodes=agent.episodes), open("library.pkl", "wb"))
state = pickle.load(open("library.pkl", "rb"))
agent = LoH(model, mean, std, threshold, clip=False, device="cuda", gain=g)
agent.library, agent.episodes = state["library"], state["episodes"]
```

- One agent object plays all the episodes of a run, because the library persists.
- `observe` queues a move for the sensor only when `success` is False.
- `agent.applied(raw, {})` gives the candidate blocks through the chosen map: delay over the previous block, then M, then b / 5 at each step.
- The save and load were checked on the toy world of the package (CPU): after 10 episodes and a reload, the library snapshot and the first map of the next episode were the same.

The model interface of `loh` is that of LeWM, on flat latent vectors:

- `model.action_encoder(a [S, T, A]) -> [S, T, E]`
- `model.predict(z [S, T, D], e [S, T, E]) -> [S, T, D]`

`a` is one normalised block of 5 control steps (A = 5 r). `robot/vjepa_adapter.py` does not have this interface. Its calls are `encode(frames)`, `predict(z, actions, states)`, `step_error(...)` and `invert(...)`, on 256 tokens of 1408 values. E2 needs a small glue layer (see "Open points").

## The paper constants in the code

| Constant | Value | File |
|---|---|---|
| Surprise threshold θ | The 95th percentile of the one-block error of the frozen model with no hand. A robot value (E0-A) | input to `LoH` |
| Sensor gain g | Least squares on the moves with known actions. A robot value (E0-A) | input to `LoH` |
| Inversion starts | 9: the command turned by 0, +45, −45, +90, −90 and 180 degrees, mirrored in x, mirrored and turned by 180 degrees, and zero | `sensor.py` |
| Inversion | Adam on the action input only, 100 steps, learning rate 0.1. Keep a block if err < θ, or err < 3θ and err < 0.25 × the error of the command | `sensor.py` |
| Reading uncertainty | Laplace approximation, latent noise θ / D, central differences with step 0.01 | `sensor.py` |
| Map models | 5 classes (identity, turn and gain, mirror, linear, affine) × 6 delays (0–5 steps) = 30 | `maps.py` |
| Model prior | (identity, delay 0): 0.5. The rest by class weight (identity 1, turn and gain 1, mirror 0.3, linear 0.5, affine 0.25) × 0.1 for each delay above 0 | `maps.py` |
| Map prior | Conjugate normal-inverse-gamma: noise 0.01 of s2, a0 = 2, map std 1, offset std 0.1. s2 comes from the action mean and std (`Prior.for_actions`) | `maps.py` |
| Sticky prior between episodes | Last hand 1 − h, new hand h q, other hands h (1 − q) by use count. h and q: Beta(1, 1) means over the last 20 events | `library.py` |
| Prior inside an episode | Chinese restaurant process, α = 1, sticky factor κ = 3. Window test on the last 4 readings, switch at posterior 0.6 | `library.py` |
| Learning | New hand at responsibility above 0.5 with 4 readings or more. Merge at log Bayes factor above 3. Use counts decay by 0.98 per episode. At most 64 readings for each hand and 16 hands | `library.py` |
| Floor | A map with smallest singular value below 0.2 is not used and not stored | `library.py` |
| Clip model | Only with `clip=True`: the actuator clips each applied raw value to [−1, 1] | `maps.py` |

## Values from robot calibration (E0-A)

| Value | Use | Source |
|---|---|---|
| θ | `threshold` of `LoH`; the replan rule | E0-A analysis, normal moves |
| g | `gain` of `LoH` | E0-A analysis, sensor gain |
| R² | Gate only (0.5 or more). It is not an input of `LoH` | E0-A analysis |

The E0-A analysis runs on the project GPU cluster from the E0 recording. It reports θ, g, R², the frame angle of the model and the angle change with the turned controller.

## Open points for E2 (decide and write in LOG.md before the counted runs)

1. **Glue.** The RoboCasa test of the paper used its own glue between `loh` and V-JEPA 2-AC (private `ssrhaso/loh-robocasa`, commit `9ab1abe`, `loh_rcasa/method.py` and `loh_rcasa/sensor.py`). Each model step was one block of 5 equal commands, and the library read the block sums.
2. **Block.** One robot move is one V-JEPA 2-AC step. The RoboCasa precedent: `cmd` = the command repeated 5 times, `eff` = 5 × the reading / g.
3. **Scale.** V-JEPA 2-AC has no action normaliser (commands in metres). `mean` and `std` must give normalised actions near 1 and a correct s2 for the map prior.
4. **Same sensor as E0.** θ from E0 is the L1 error of `vjepa_adapter.py`. The E2 sensor must use the same error and the same inversion as E0, or θ has no meaning.
5. **Clip.** A 90-degree turn keeps a command in the [−0.05, 0.05] m box. Proposal: `clip=False`.
6. **Gain or frame.** The paper uses one scalar gain g. A full 2 × 2 frame from E0 is a proposal that is not decided.
7. **Memory and images.** Load the V-JEPA 2-AC weights once and share them between the planner and the sensor. The adapter resizes with bilinear and the planner with PIL bicubic. Use one method for both.
