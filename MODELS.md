# Models

These facts were checked against the official code (vjepa2 at commit 204698b) and the project's RoboCasa runner on 30 Nov 2026. If the code and this file do not agree, the code is right: correct this file.

## Main model: V-JEPA 2-AC (official release)

| Item | Value |
|---|---|
| Code | `github.com/facebookresearch/vjepa2`, commit `204698b` |
| Weights | `https://dl.fbaipublicfiles.com/vjepa2/vjepa2-ac-vitg.pt` (11.8 GB; keys `encoder` and `predictor`) |
| Load | The hub entry `vjepa2_ac_vit_giant` returns (encoder, predictor). At commit 204698b, `src/hub/backbones.py` sets `VJEPA_BASE_URL` to a localhost test address, so `pretrained=True` fails. Download the file, build with `pretrained=False`, then load each state dict through `_clean_backbone_key` (encoder `strict=False`, predictor `strict=True`) |
| Encoder | ViT-g/16, about 1B parameters, frozen. Input 256 x 256. Each frame is repeated to a 2-frame tubelet. Output: 256 tokens of width 1408, then a layer norm |
| Predictor | `vit_ac_predictor`: 24 layers, width 1024, about 300M parameters. Inputs: frame tokens, actions [B, T, 7] and states [B, T, 7] |
| State | [x, y, z, Euler xyz, gripper] of the end effector in the robot base frame (metres and radians; gripper 0 open to 1 closed), as DROID `cartesian_position` and `gripper_position` |
| Action | The difference of two consecutive states (`poses_to_diff`): xyz difference, relative rotation as Euler xyz, gripper difference |
| Time step | Training frames are 15 DROID control steps apart (15 Hz). One model step is about 1.0 s of arm motion (the paper says 4 fps) |
| Image in training | The left image of a DROID exterior camera (ZED 2, 1280 x 720). Centre crop at full height and a width of 1.35 x height, resize to 256 x 256, ImageNet mean and std. No camera calibration is used |
| Planner | `notebooks/utils/mpc_utils.py` (function `cem`) and `notebooks/utils/world_model_wrapper.py` (class `WorldModel`: `encode`, `infer_next_action`). CEM samples xyz and the gripper; rotation is zero. Cost: mean absolute difference (L1) between the predicted tokens and the goal tokens |
| Planner setting on real arms (paper, Section 4.1) | 800 samples, 10 iterations, top 10, horizon 1 (`rollout=1`), each xyz value clipped to ±0.05 m (`maxnorm=0.05`). The paper reports about 16 s for each action |
| Example | `notebooks/energy_landscape_example.ipynb`, with a real Franka trajectory in `notebooks/franka_example_traj.npz` (images and states) |
| Real-arm results (paper, zero-shot, two labs) | Reach 100%. Pick-and-place: cup 80%, box 80% and 50%. Box grasp 30% and 20% |
| Known limit (paper, Section 4.3 and Appendix B.4) | The model infers the action axes from the camera image. The authors tried camera positions by hand. The axis error is almost linear in the camera position. This is the natural "hand" that LoH corrects |

### Differences on this arm (risks for the frozen planner)

| Difference | Why it matters |
|---|---|
| Gripper: Franka Hand with a RealSense mount. DROID arms have a Robotiq 2F-85 | The model saw a different gripper in training |
| Metal table with strong glare | The image is outside the usual DROID scenes |
| State convention | Give the model the same convention as DROID: end-effector position and Euler xyz in the base frame. Compare your values with `franka_example_traj.npz` |
| Camera position | Position A must be a normal DROID view (from the front left or the front right, not from behind the robot) |

E1 in TEST_DESIGN.md tests these risks first: the frozen planner must reach at position A.

### Two releases of V-JEPA 2-AC (do not mix them)

- **Official release** (this file): used on the robot. Encoder and predictor in one file, L1 planner, horizon 1.
- **jepa-wms release** (`vjepa2_ac_droid.pth.tar` on Hugging Face `facebook/jepa-wms`, predictor only, with the V-JEPA 2 ViT-g encoder): used for the RoboCasa results in LOH.md, with the jepa-wms planner (CEM, L2 cost, horizon 3, 300 samples, 15 iterations, each action repeated for 5 control steps). One plan took about 2 min on an H200 GPU. Do not use this setting on the robot.

## Backup model: DINO-WM (jepa-wms release)

Use it only if one V-JEPA 2-AC plan is too slow on the laptop. Ask the user first.

| Item | Value |
|---|---|
| Code | `github.com/facebookresearch/jepa-wms`, commit `13cf1d9` |
| Weights | Hugging Face `facebook/jepa-wms`, file `dino_wm_droid.pth.tar` (predictor only). Licence: CC BY-NC 4.0 |
| Encoder | DINOv2 ViT-S/14, frozen. Input 224 x 224 |
| Training data | DROID |
| Planner in the project (jepa-wms RoboCasa configuration) | CEM, L2 cost, horizon 3, xyz clip ±0.05, each model action repeated for 5 control steps, context of 2 frames |
| Speed | About 12 times faster than V-JEPA 2-AC in the project runs (2 min against 23.5 min for each RoboCasa episode on an H200) |
| LoH in RoboCasa (success after returns) | Frozen 7.8%, LoH 26.6%, true hand 35.9% |
| Real-arm evidence | None known |
| Cost | It needs a robot environment for the jepa-wms planner in place of RoboCasa |
