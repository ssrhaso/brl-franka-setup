# Reference: the RoboCasa glue between `loh` and V-JEPA 2-AC

These two files are a copy, for reference only. They do not run here: they need the jepa-wms planner and the project code. Do not import them. Use them as the model for the E2 glue (see [loh/README_ROBOT.md](../loh/README_ROBOT.md), "Proposed answers").

| Item | Value |
|---|---|
| Source | `ssrhaso/loh-robocasa` (private), folder `loh_rcasa/` |
| Commit | `9ab1abe99d0ad06b0219767268b0b21d4597900f` |
| Change | None |

## What each file does

| File | What it does |
|---|---|
| `sensor.py` | The LoH sensor on a jepa-wms model. It inverts the frozen predictor on one executed block: Adam on the action, 100 steps, learning rate 0.1, from 9 starts, in "box units" (the action divided by the planner box). The distance is the planner's own (mean squared error of the visual latent). It also gives the Laplace covariance of the reading (central differences, step 0.01, s_z = θ / D) |
| `method.py` | The arms of the RoboCasa test. `Controller` puts the chosen map into the planner rollout (`map_actions`: delay, then M, then b / 5, clipped at the controller limit). `Calib` writes `calib.json` (θ, gain g, angle, R², s2) on hand N. `LoH` reads each block, applies the write gate, builds the readings (`cmd`, `prev`, `eff`, `cov`), asks the library for the map before each plan, and lets the library learn at the end of each episode. `OneMem` and `NoMem` are the ablations |

## What is different on the robot

- **Library.** `method.py` uses `AdmEgoLibrary` of the project code. The `loh` package (`loh.Library`) gives the same decisions; it was checked against the project code. On the robot, use `loh.Library`.
- **Block.** In RoboCasa one model action was repeated for 5 environment steps. On the robot one V-JEPA 2-AC step is one move of the arm.
- **Model.** RoboCasa used the jepa-wms release of V-JEPA 2-AC and its planner (squared error). The robot uses the official release and its planner (L1 error).
