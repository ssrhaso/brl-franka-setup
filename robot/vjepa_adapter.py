# Robot copy of the V-JEPA 2-AC adapter of the project code (memwm/vjepa/model.py, commit 043ca15, 6 Oct 2026).
# One change only: the import of the project paths module is replaced by VJEPA_REPO and VJEPA_CKPT, with the same
# defaults as robot/vjepa_planner.py. See loh/README_ROBOT.md.
"""Frozen V-JEPA 2-AC: load, encode, predict, invert. GPU only (ISCA jobs through isca/vjepa_run.sbatch).

The model (configs/train/vitg16/droid-256px-8f.yaml and src/hub/backbones.py of the vjepa2 repository):
    encoder    ViT-g/16 (1B parameters, 40 layers, width 1408), frozen in post-training. Each frame is encoded on
               its own: the frame is repeated to a 2-frame tubelet, 256 px -> 16 x 16 = 256 tokens of 1408 values,
               then layer-normalised (normalize_reps).
    predictor  ViT (24 layers, width 1024, 16 heads, about 300M parameters), block-causal over time steps. Each time
               step has an action token, a state token and the 256 frame tokens. action = 7-D end-effector change
               (xyz, relative euler xyz, gripper), state = 7-D end-effector pose, both in the robot base frame.
               No camera extrinsics (use_extrinsics false). Trained on 8-frame clips,
               teacher forced plus a 2-step rollout, L1 loss. One step = 15 raw DROID frames = 1.0 s (see droid.STRIDE;
               the paper says 4 fps, but the loader divides the 60 fps tag of the MP4 files by 4).
    planning   CEM on the L1 distance between the predicted and the goal frame tokens; the paper uses 800 samples,
               10 iterations, horizon 1, xyz and gripper only (rotation zero), xyz in [-0.05, 0.05] m.
Preprocessing as in post-training: the training crop asks for 1.777 x the frame area, so the random crop always
falls back to the centre crop at the largest allowed aspect ratio (1.35): full height, width 1.35 x height. Then a
bilinear resize to 256 x 256 and the ImageNet mean and std.
"""
from __future__ import annotations

import sys
import time

import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

# robot copy: the official vjepa2 clone and the checkpoint (was: from . import paths)
paths = SimpleNamespace(REPO=Path(os.environ.get("VJEPA_REPO", Path.home() / "vjepa/vjepa2")),
                        CKPT=Path(os.environ.get("VJEPA_CKPT", Path.home() / "vjepa/weights/vjepa2-ac-vitg.pt")))

TOKENS = 256
DIM = 1408
CROP = 256
MAX_RATIO = 1.35
MEAN = np.array([0.485, 0.456, 0.406]) * 255.0
STD = np.array([0.229, 0.224, 0.225]) * 255.0


def log(*parts):
    print(time.strftime("%H:%M:%S"), *parts, flush=True)


class VJepaAC:
    """The frozen encoder and predictor on one GPU. All inputs and outputs are torch tensors on the device."""

    def __init__(self, device="cuda", ckpt=None, dtype="bf16"):
        import torch
        if str(paths.REPO) not in sys.path:
            sys.path.insert(0, str(paths.REPO))
        from src.hub.backbones import _clean_backbone_key, _make_vjepa2_ac_model
        self.torch = torch
        self.device = torch.device(device)
        self.amp = torch.bfloat16 if dtype == "bf16" else None
        t0 = time.time()
        enc, pred = _make_vjepa2_ac_model(model_name="vit_ac_giant", img_size=CROP, pretrained=False)
        state = torch.load(ckpt or paths.CKPT, map_location="cpu", mmap=True, weights_only=False)
        missing = enc.load_state_dict(_clean_backbone_key(dict(state["encoder"])), strict=False)
        pred.load_state_dict(_clean_backbone_key(dict(state["predictor"])), strict=True)
        self.load_report = dict(checkpoint_keys=list(state.keys()), encoder_missing=list(missing.missing_keys),
                                encoder_unexpected=list(missing.unexpected_keys))
        del state
        self.encoder = enc.to(self.device).eval().requires_grad_(False)
        self.predictor = pred.to(self.device).eval().requires_grad_(False)
        self.params = dict(encoder=sum(p.numel() for p in enc.parameters()),
                           predictor=sum(p.numel() for p in pred.parameters()))
        log(f"V-JEPA 2-AC loaded in {time.time() - t0:.0f} s: encoder {self.params['encoder'] / 1e6:.0f}M, "
            f"predictor {self.params['predictor'] / 1e6:.0f}M parameters; {self.load_report}")

    def _autocast(self):
        torch = self.torch
        if self.amp is None:
            return torch.autocast("cuda", enabled=False)
        return torch.autocast("cuda", dtype=self.amp)

    # ------------------------------------------------------------------------------------------------ frames
    def preprocess(self, frames):
        """uint8 RGB frames [N, H, W, 3] (numpy) -> normalised [N, 3, 256, 256] float32 on the device."""
        torch = self.torch
        x = torch.as_tensor(np.ascontiguousarray(frames), device=self.device).permute(0, 3, 1, 2).float()
        h, w = x.shape[-2:]
        if w / h > MAX_RATIO:
            cw = int(round(h * MAX_RATIO))
            x = x[..., :, (w - cw) // 2:(w - cw) // 2 + cw]
        elif w / h < 1.0 / MAX_RATIO:  # (not used for DROID)
            ch = int(round(w * MAX_RATIO))
            x = x[..., (h - ch) // 2:(h - ch) // 2 + ch, :]
        x = torch.nn.functional.interpolate(x, size=(CROP, CROP), mode="bilinear", align_corners=False)
        mean = torch.as_tensor(MEAN, device=self.device, dtype=torch.float32)[None, :, None, None]
        std = torch.as_tensor(STD, device=self.device, dtype=torch.float32)[None, :, None, None]
        return (x - mean) / std

    def encode(self, frames, batch=32):
        """uint8 frames [N, H, W, 3] -> layer-normalised tokens [N, 256, 1408] (float32)."""
        torch = self.torch
        out = []
        with torch.no_grad(), self._autocast():
            for i in range(0, len(frames), batch):
                x = self.preprocess(frames[i:i + batch])
                clip = x.unsqueeze(2).repeat(1, 1, 2, 1, 1)          # [n, 3, 2, 256, 256]: one frame as a tubelet
                h = self.encoder(clip)
                out.append(torch.nn.functional.layer_norm(h.float(), (h.size(-1),)))
        return torch.cat(out)

    # ------------------------------------------------------------------------------------------- prediction
    def predict(self, z, actions, states):
        """Teacher-forced prediction. z [B, T, 256, D] context frames, actions and states [B, T, 7].
        Returns [B, T, 256, D]: entry t predicts frame t+1 from frames, actions and states up to t."""
        torch = self.torch
        b, t = z.shape[:2]
        with self._autocast():
            out = self.predictor(z.flatten(1, 2), actions, states)
        out = torch.nn.functional.layer_norm(out.float(), (out.size(-1),))
        return out.view(b, t, TOKENS, -1)

    def step_error(self, z, actions, states, z_next, chunk=64):
        """History-1 one-step L1 error (the planner's step and the paper's energy): z, z_next [P, 256, D],
        actions, states [P, 7] -> [P] mean |prediction - z_next| over tokens and dimensions."""
        torch = self.torch
        out = []
        with torch.no_grad():
            for i in range(0, len(z), chunk):
                p = self.predict(z[i:i + chunk, None], actions[i:i + chunk, None], states[i:i + chunk, None])[:, 0]
                out.append((p - z_next[i:i + chunk]).abs().mean((1, 2)))
        return torch.cat(out) if out else torch.zeros(0, device=self.device)

    def clip_error(self, z, actions, states):
        """Teacher-forced error of a clip: z [B, T+1, 256, D], actions and states [B, T, 7] -> [B, T] (L1)."""
        torch = self.torch
        with torch.no_grad():
            p = self.predict(z[:, :-1], actions, states)
            return (p - z[:, 1:]).abs().mean((2, 3))

    # -------------------------------------------------------------------------------------------- inversion
    def invert(self, z, states, z_next, base_actions, starts, iters=40, lr=0.004, bound=0.075, chunk=128):
        """The xyz action that best explains each transition under the frozen model (history 1, B.4 of the paper):
        Adam on the xyz input only, the weights stay frozen; dims 3..6 stay at base_actions. Several starts
        (list of [P, 3] arrays); the best start is kept for each transition.
        z, z_next [P, 256, D]; states, base_actions [P, 7]. Returns (a* [P, 7] numpy, L1 error [P] numpy)."""
        torch = self.torch
        best_a, best_e = None, None
        for s in starts:
            a_all, e_all = [], []
            for i in range(0, len(z), chunk):
                sl = slice(i, i + chunk)
                xyz = torch.as_tensor(np.asarray(s[sl], np.float32), device=self.device).clone().requires_grad_(True)
                rest = torch.as_tensor(np.asarray(base_actions[sl, 3:], np.float32), device=self.device)
                opt = torch.optim.Adam([xyz], lr=lr)
                zc, sc, zn = z[sl, None], states[sl, None], z_next[sl]
                with torch.enable_grad():
                    for _ in range(iters):
                        opt.zero_grad()
                        a = torch.cat([xyz, rest], -1)[:, None]
                        loss = (self.predict(zc, a, sc)[:, 0] - zn).abs().mean((1, 2))
                        loss.sum().backward()
                        opt.step()
                        with torch.no_grad():
                            xyz.clamp_(-bound, bound)
                with torch.no_grad():
                    a = torch.cat([xyz, rest], -1)
                    err = (self.predict(zc, a[:, None], sc)[:, 0] - zn).abs().mean((1, 2))
                a_all.append(a.detach().cpu().numpy())
                e_all.append(err.cpu().numpy())
            a_s, e_s = np.concatenate(a_all), np.concatenate(e_all)
            if best_a is None:
                best_a, best_e = a_s, e_s
            else:
                better = e_s < best_e
                best_a[better], best_e[better] = a_s[better], e_s[better]
        return best_a, best_e

    def tensor(self, x):
        return self.torch.as_tensor(np.asarray(x, np.float32), device=self.device)
