# The LoH code on the robot

This folder is a copy of the `loh` package, for the E2 test on the Franka arm. Read [LOH.md](../LOH.md) first for the method. The RoboCasa glue of the paper is in [loh_ref/](../loh_ref/), for reference.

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

`a` is one normalised block of 5 control steps (A = 5 r). `robot/vjepa_adapter.py` does not have this interface. Its calls are `encode(frames)`, `predict(z, actions, states)`, `step_error(...)` and `invert(...)`, on 256 tokens of 1408 values. E2 needs a small glue layer, and for V-JEPA 2-AC it uses `loh.Library` directly, not `LoH` (see "Proposed answers", 1).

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

## E0-A analysis: who, when and how

| Item | Value |
|---|---|
| Who | The project agent on the user's own laptop. The analysis code is private (`memwm/vjepa/robot_e0.py`) and runs as one GPU job on the project cluster, with the official checkpoint |
| When | When the E0-A folder (`moves.jsonl`, `meta.json`, `img/`) reaches the user's laptop (USB). The job limit is 1.5 h. E2 cannot start before the result |
| Output | `calib/e0a.json` in this repository for E2, and an entry in LOG.md: θ, θ_sq, g, R², s2, the tool point, the frame angle of the model and the angle change with the turned controller |

How the analysis reads a move. E2 must use the same sensor.

| Part | Setting |
|---|---|
| Tokens | The planner's preprocessing (`robot/vjepa_planner.py`: centre crop, PIL bicubic resize, encoder in bf16). Today the analysis uses the bilinear resize of the adapter. The project agent changes it to the planner's before the run, so that θ has the units of E2 |
| Inversion | `VJepaAC.invert` of `robot/vjepa_adapter.py`: x, y and z free; rotation and gripper fixed at the applied action of the move (from `O_T_EE` before and after); history 1; Adam, 40 steps, learning rate 0.004; each xyz value clamped to ±0.075 m; the best of 9 starts. These are the settings of the paper's V-JEPA 2-AC sensor check on DROID data |
| Starts | The command (x, y) turned by 0, +45, −45, +90, −90 and 180 degrees, mirrored in x, mirrored and turned by 180 degrees, and zero. The z start is 0 |
| Error | L1: the mean of \|prediction − image tokens after the move\| over the 256 tokens and 1408 values (`VJepaAC.step_error`). This is the distance of the official planner |
| State | [x, y, z, Euler xyz, gripper] of the pose before the move, at the tool point that E0-A chooses (the Desk tool point or the fingertip, 6 cm lower) |

The values for E2. The definitions follow the `Calib` arm of `loh_ref/method.py`.

| Value | Definition | Use in E2 |
|---|---|---|
| θ | The 95th percentile of the L1 error of the command (its x, y and z; rotation and gripper as in the inversion), normal moves | Write gate and replan rule |
| θ_sq | The same percentile with the squared error | s_z = θ_sq / D in the Laplace covariance |
| g | The full 2 × 2 least-squares map from the command (x, y) to the reading (x, y), normal moves; the gain of its turn-and-gain part | eff = 5 × reading / g |
| R² | As fixed for E0-A: reading against the applied action, normal moves | Gate only (0.5 or more) |
| s2 | The mean squared norm of 5 × the command (x, y), normal moves | `loh.Prior(s2)` |

Today the analysis gives θ with the applied action, and it does not give θ_sq or s2. The project agent adds these before the run and reports both θ values.

## Proposed answers to the open points (for the user's approval before E2)

1. **Glue.** Write one small E2 class on the model of class `LoH` in `loh_ref/method.py`. Use `loh.Library(loh.Prior(s2), clip=False)` for the library. Do not use `loh.LoH` of `agents.py`, because it needs the LeWM interface.
   - After each move, keep: the tokens before the move, the command, the previous command, the state, and the applied rotation and gripper.
   - Before the next plan: read the move (its tokens after the move are the tokens of this plan), apply the write gate, add the reading, and call `lib.decide(data, start=seg0)`. If `change` is True, start the segment at `cut`.
   - Plan through `M`, `b` and `d` of the result. Extend the planner hook `xy_map` (M only today) to the map of `map_actions` in `loh_ref/method.py`: the x and y of each candidate become ((5 − d) clip(M c + b / 5) + d clip(M c_prev + b / 5)) / 5. z, rotation and gripper do not change. Send the command itself to the arm.
   - At the end of an episode, call `lib.end_episode(data, episode, cuts)`. Save `lib` with pickle after each episode.
   - The planner must give the tokens that it computes at each plan.
2. **Block.** One move is one block, as one model action was one block in RoboCasa. `cmd` = the command (x, y) repeated 5 times. `prev` = the previous command repeated 5 times (zeros at the start of an episode). `eff` = 5 × the reading (x, y) / g. `cov` = B C Bᵀ / g², with C the Laplace covariance in box units and B = diag(5 × 0.05). The 30 models do not change; a delay is then in fifths of a move. No constant changes.
3. **Scale.** The model action has no normaliser: it is in metres (mean 0, std 1). The Laplace covariance works in box units (the action divided by 0.05 m), as `cov_v` in `loh_ref/sensor.py`. The map prior takes s2 from E0-A, as the precedent takes s2 from `calib.json`. Do not use `Prior.for_actions`.
4. **Same sensor as E0.** Call `VJepaAC.invert` and `VJepaAC.step_error` with the E0-A settings above. Write gate as in the paper: keep a move if err_a < θ, or if err_a < 3θ and err_a < 0.25 × err_c (err_c: the L1 error of the command). Covariance: as `cov_v` in `loh_ref/sensor.py`, on the squared-error residual over the free x, y and z, with s_z = θ_sq / D and D = 256 × 1408; keep the (x, y) block. Run the predictor of the covariance in fp32: under bf16 the 0.5 mm differences are lost (8 Dec check, LOG.md).
5. **Clip.** No clip in the fits: `clip=False`, as in the precedent. In planning, clip each mapped x and y value at 0.05 m, as `map_actions` clips at the controller limit. The arm side also limits each value to 5 cm.
6. **Gain or frame.** One scalar gain g, as in the precedent and the paper. The frame angle of the model stays in the readings, so the library learns it as part of the hand. Do not use the full 2 × 2 frame.
7. **Memory and images.** Load the weights once: the planner's. The sensor uses the planner's predictor and the tokens that the planner already computed. To call `VJepaAC.invert` with no second load, make the object with `VJepaAC.__new__` and set `torch`, `device`, `amp` (bf16) and `predictor` from the planner. E0-A and E2 use one preprocessing: the planner's.
