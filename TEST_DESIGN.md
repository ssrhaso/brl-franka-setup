# Proposed real-robot test

This design is a proposal. It is not agreed with the BRL. Update the ethics record of the project before the first test with the model.

## Question

A frozen world model plans with the camera views that it saw in training. Does the planner fail when the camera moves to a new position? Does a small correction method that runs at test time (the "Library of Hands" method of the project) recover the success?

## Test

| Item | Proposal |
|---|---|
| Model | The released V-JEPA 2-AC, with no training |
| Main task | Reach to a goal image. V-JEPA 2 reports 100% on reach |
| Stretch task | Simple pick-and-place, as in V-JEPA 2 Figure 10 (three goal images). V-JEPA 2 reports 80% and 50% for box pick-and-place, and 80% for cup pick-and-place |
| Cameras | The two ZED cameras as fixed camera positions A and B, switched in software. An order such as A, B, A lets the camera come back |
| Arms | (1) V-JEPA 2-AC with no correction; (2) with the Library of Hands; (3) a calibration with labels at each position (upper bound) |
| Metrics | Reach success, the direction error of the first action, the number of actions to the goal |
| Planner | 300 samples, 15 iterations, horizon 3 (the project setting for RoboCasa) |

## Time

One plan takes 2–4.5 min on other GPUs at the planner setting above. An earlier estimate of 120 episodes in 7–8 hours does not agree with this time. Measure the plan time on the laptop (SETUP.md, stage 6) and then set the number of episodes.

## Outputs

- A video for the Presentation in Practice (21 Jan 2027).
- Possibly a live demonstration in the BRL at the viva.
