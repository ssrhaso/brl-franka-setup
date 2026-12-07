#!/usr/bin/env python3
"""Plan check: the frozen V-JEPA 2-AC planner on the real arm, with NO MOTION.

For each saved goal (goals_capture.py), the planner gets the current ZED image, the current state and the goal
image, and plans the first action (CEM, horizon 1, as in the paper). The script prints the planned xy direction and
the true direction from the current pose to the goal pose, and the angle between them. Nothing moves.

This is a check before E1 (TEST_DESIGN.md): if the frozen planner points the wrong way here, E1 will fail, and
the set-up must be fixed first (MODELS.md, "Differences on this arm").

  ~/venvs/vjepa/bin/python plan_check.py --goals ~/goals/A               # all goals, 400 samples
  ~/venvs/vjepa/bin/python plan_check.py --goals ~/goals/A --k 3 --samples 800
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

import brl

REPO = Path.home() / "vjepa/vjepa2"
CKPT = Path.home() / "vjepa/weights/vjepa2-ac-vitg.pt"
CHUNK = 100                                    # predictor batch (limits GPU memory)
MEAN = np.array([0.485, 0.456, 0.406])
STD = np.array([0.229, 0.224, 0.225])


def preprocess(rgb: np.ndarray):
    """ZED left image (720 x 1280 RGB) -> [3, 256, 256] float: centre crop at full height and a width of
    1.35 x height, resize to 256 x 256, ImageNet mean and std (MODELS.md, "Image in training")."""
    import torch
    from PIL import Image
    h, w, _ = rgb.shape
    cw = min(w, int(round(1.35 * h)))
    x0 = (w - cw) // 2
    img = Image.fromarray(rgb[:, x0:x0 + cw]).resize((256, 256), Image.BICUBIC)
    a = (np.asarray(img, np.float32) / 255.0 - MEAN) / STD
    return torch.from_numpy(a.transpose(2, 0, 1).astype(np.float32))


def state_of(pose16, gripper=0.0) -> np.ndarray:
    """[x, y, z, Euler xyz, gripper] from O_T_EE (column-major), as DROID cartesian_position (MODELS.md)."""
    from scipy.spatial.transform import Rotation
    t = np.asarray(pose16, np.float64).reshape(4, 4).T
    eul = Rotation.from_matrix(t[:3, :3]).as_euler("xyz", degrees=False)
    return np.r_[t[:3, 3], eul, gripper]


def load_model(dev):
    import torch
    sys.path.insert(0, str(REPO))
    from src.hub import backbones
    encoder, predictor = backbones._make_vjepa2_ac_model(pretrained=False)
    sd = torch.load(CKPT, map_location="cpu", weights_only=True)
    encoder.load_state_dict(backbones._clean_backbone_key(sd["encoder"]), strict=False)
    predictor.load_state_dict(backbones._clean_backbone_key(sd["predictor"]), strict=True)
    del sd
    return encoder.to(dev, dtype=torch.bfloat16).eval(), predictor.to(dev).eval()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--goals", required=True, help="folder of goals_capture.py (goals.json, img/)")
    ap.add_argument("--k", type=int, nargs="*", help="goal numbers (default: all)")
    ap.add_argument("--samples", type=int, default=400)
    ap.add_argument("--steps", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=None, help="JSON file for the results (default: <goals>/plan_check_<time>.json)")
    a = ap.parse_args(argv)

    import torch
    import torch.nn.functional as F
    from PIL import Image
    sys.path.insert(0, str(REPO))
    sys.path.insert(0, str(REPO / "notebooks"))
    from utils.mpc_utils import cem, compute_new_pose

    gdir = Path(a.goals).expanduser()
    goals = json.loads((gdir / "goals.json").read_text())["goals"]
    ks = a.k if a.k else [g["k"] for g in goals]
    dev = "cuda:0"
    torch.manual_seed(a.seed)

    t0 = time.time()
    encoder, predictor = load_model(dev)
    tpf = (256 // encoder.patch_size) ** 2
    print(f"model loaded in {time.time() - t0:.0f} s")

    def encode(img3):                                    # [3, 256, 256] -> [1, 1, 256, 1408]
        c = img3[None, :, None].repeat(1, 1, 2, 1, 1).to(dev, dtype=torch.bfloat16)
        h = encoder(c)
        return F.layer_norm(h.float(), (h.size(-1),)).to(torch.bfloat16).view(1, 1, tpf, -1)

    def step_predictor(reps, actions, poses):
        B, T, N, D = reps.size()
        reps = reps.flatten(1, 2)
        outs = []
        for i in range(0, B, CHUNK):
            o = predictor(reps[i:i + CHUNK], actions[i:i + CHUNK].float(), poses[i:i + CHUNK].float())[:, -tpf:]
            outs.append(F.layer_norm(o.float(), (o.size(-1),)).to(torch.bfloat16))
        return torch.cat(outs).view(B, 1, N, D), compute_new_pose(poses[:, -1:], actions[:, -1:])

    def l1(x, y):
        return torch.cat([torch.mean(torch.abs(x[i:i + 50].float() - y[i:i + 50].float()), dim=-1)
                          for i in range(0, x.size(0), 50)])

    arm = brl.RealArm()
    pose = arm.pose()                                    # read only
    cam = brl.ZedCamera()
    try:
        rgb = cam.grab()
    finally:
        cam.close()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    brl.save_png(rgb, gdir / f"plan_check_{stamp}_start.png")
    s = state_of(pose)
    p_now = s[:3]
    print(f"current hand at {np.round(p_now, 3).tolist()} m; planner: CEM, {a.samples} samples, {a.steps} steps, "
          f"horizon 1, xyz clip 0.05 m. NO MOTION.")

    results = []
    with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
        z_now = encode(preprocess(rgb))
        s_now = torch.tensor(s, dtype=torch.float32, device=dev)[None, None]
        for k in ks:
            g = goals[k]
            g_rgb = np.asarray(Image.open(gdir / "img" / f"goal_{k}.png").convert("RGB"))
            z_goal = encode(preprocess(g_rgb))
            t1 = time.time()
            act = cem(context_frame=z_now, context_pose=s_now, goal_frame=z_goal, world_model=step_predictor,
                      rollout=1, samples=a.samples, cem_steps=a.steps, topk=10, momentum_mean=0.15,
                      momentum_std=0.15, maxnorm=0.05, objective=l1)[0][0].float().cpu().numpy()
            dt = time.time() - t1
            true = np.asarray(g["position"]) - p_now
            ang_plan = math.degrees(math.atan2(act[1], act[0]))
            ang_true = math.degrees(math.atan2(true[1], true[0]))
            err = (ang_plan - ang_true + 180) % 360 - 180
            cos = float(np.dot(act[:2], true[:2]) / (np.linalg.norm(act[:2]) * np.linalg.norm(true[:2]) + 1e-9))
            results.append(dict(k=k, action=act.tolist(), true_delta=true.tolist(), xy_angle_error_deg=err,
                                cos_xy=cos, plan_s=dt))
            print(f"goal {k}: planned xyz ({100 * act[0]:+5.1f}, {100 * act[1]:+5.1f}, {100 * act[2]:+5.1f}) cm | "
                  f"true to goal ({100 * true[0]:+5.1f}, {100 * true[1]:+5.1f}) cm | xy angle error {err:+6.1f} deg"
                  f" | {dt:.0f} s")
    errs = np.abs([r["xy_angle_error_deg"] for r in results])
    good = int(np.sum(errs < 45))
    print(f"\n{good} of {len(results)} goals: planned xy direction within 45 degrees of the true direction "
          f"(median error {np.median(errs):.0f} deg). Nothing moved.")
    out = Path(a.out).expanduser() if a.out else gdir / f"plan_check_{stamp}.json"
    out.write_text(json.dumps(dict(created=stamp, samples=a.samples, steps=a.steps, seed=a.seed,
                                   state=s.tolist(), results=results), indent=1))
    print(f"results: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
