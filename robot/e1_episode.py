#!/usr/bin/env python3
"""E1 episodes (TEST_DESIGN.md, step E1-ctrl): the frozen V-JEPA 2-AC planner reaches to a goal image.

One episode: start at home. At each step, take the ZED left image and the pose, plan the first action with the
frozen planner (CEM, horizon 1, the goal image of Goals A), and send its x, y and z to the arm through
guarded_move. With the turned controller (change 1) our code turns the x and y of the command by +90 degrees
about the base z axis before the arm gets it; the record keeps the command BEFORE the turn. Stop when the hand is
within 5 cm of the goal position, or after 12 moves. Then move back to home.

Safety limits (not part of the planner): each xyz value at most 5 cm (the planner clip), the hand stays inside a box
around home (x and y +-BOX; z from home - Z_DOWN, never below Z_FLOOR, to home + Z_UP). A move that would leave
the box is cut at the box edge, and the record marks it. A move with z going down uses the force guard of
guarded_move; a contact ends the episode as a failure.

Order of use (each real run asks first; the user at the arm: workspace clear, a hand on the user stop):
  $PY e1_episode.py --goals ~/goals/A --out ~/e1/test --e1 --dry-run              # the plan only; no robot
  $PY e1_episode.py --goals ~/goals/A --out ~/e1/test --e1 --mock --yes           # stand-ins; no robot, no GPU
  $PY e1_episode.py --goals ~/goals/A --out ~/e1/pilot --k 0 --controller normal --step   # the pilot (not counted)
  $PY e1_episode.py --goals ~/goals/A --out ~/e1/A --e1                             # E1-ctrl: 10 normal, 10 turned
  $PY e1_episode.py --goals ~/goals/A --out ~/e1/A --e1                             # again after a stop: resumes
--step asks for Enter before each move (q stops). After a stop or Ctrl+C the arm stays where it is; the next run moves it
to home first (it asks). An aborted episode (stop, cable, error) is run again; every attempt stays in the record.

Output (--out): meta.json, episodes.jsonl (one line for each episode attempt), steps.jsonl (one line for each
step), img/eNNN_tTT.png (the image that the planner got at step TT) and img/eNNN_final.png.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from PIL import Image

import brl
import vjepa_planner as vp

N_GOALS = 5


def e1_schedule():
    """TEST_DESIGN.md, E1-ctrl: 10 normal (goals 0-4, two times), then 10 turned."""
    return [("normal", k) for _ in range(2) for k in range(N_GOALS)] + \
           [("turned", k) for _ in range(2) for k in range(N_GOALS)]


def angle_deg(a_xy, b_xy) -> float:
    """Signed angle from b to a, in degrees, in (-180, 180]."""
    d = math.degrees(math.atan2(a_xy[1], a_xy[0]) - math.atan2(b_xy[1], b_xy[0]))
    return (d + 180.0) % 360.0 - 180.0


def into_box(pos, move, lo, hi):
    """Cut a move so that the hand stays inside the box [lo, hi]. -> (move, cut?)"""
    target = np.clip(pos + move, lo, hi)
    cut = bool(np.any(np.abs(target - (pos + move)) > 1e-6))
    return target - pos, cut


def turn_from_home_deg(pose16, home16) -> float:
    """Angle (degrees) between the hand orientation now and at home (both O_T_EE, column-major)."""
    a = np.asarray(pose16, np.float64).reshape(4, 4).T[:3, :3]
    b = np.asarray(home16, np.float64).reshape(4, 4).T[:3, :3]
    c = (np.trace(b.T @ a) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def go_home(arm, home, max_xy=0.08, tol=0.005):
    """z first (up without a guard, down with it), then x and y in steps of max_xy or less."""
    for _ in range(12):
        d = home - brl.position(arm.pose())
        if np.linalg.norm(d) < tol:
            break
        if abs(d[2]) >= tol:
            arm.move_xyz(0.0, 0.0, float(d[2]), guard=d[2] < 0)
            continue
        n = float(np.linalg.norm(d[:2]))
        s = d[:2] if n <= max_xy else d[:2] / n * max_xy
        arm.move_xyz(float(s[0]), float(s[1]), 0.0)
        time.sleep(0.3)
    return float(np.linalg.norm(home - brl.position(arm.pose())))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--goals", required=True, help="folder of goals_capture.py (goals.json, img/goal_K.png)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--e1", action="store_true", help="the E1-ctrl schedule (resumes)")
    ap.add_argument("--k", type=int, help="one episode to goal k (a pilot)")
    ap.add_argument("--controller", choices=("normal", "turned"), default="normal")
    ap.add_argument("--samples", type=int, default=800, help="CEM samples (design 128: keep 800)")
    ap.add_argument("--cem-steps", type=int, default=10)
    ap.add_argument("--max-steps", type=int, default=12)
    ap.add_argument("--success", type=float, default=0.05, help="success radius around the goal position (m)")
    ap.add_argument("--turn", type=float, default=90.0, help="turn of change 1 in degrees")
    ap.add_argument("--box", type=float, default=0.22, help="x and y half width of the box around home (m)")
    ap.add_argument("--z-down", type=float, default=0.08)
    ap.add_argument("--z-up", type=float, default=0.10)
    ap.add_argument("--z-floor", type=float, default=0.15, help="lowest Desk tool point height (m)")
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--settle", type=float, default=0.7)
    ap.add_argument("--tip-offset", type=float, default=0.0, help="state point along the tool z axis (m); 0 = Desk")
    ap.add_argument("--max-turn", type=float, default=5.0, help="stop if the hand is turned more than this from home (deg)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--step", action="store_true", help="ask for Enter before each move")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--mock", action="store_true", help="stand-ins for the arm, the camera and the model")
    ap.add_argument("--yes", action="store_true", help="skip the prompt (only with --mock)")
    a = ap.parse_args(argv)
    if a.yes and not a.mock:
        raise SystemExit("--yes is for --mock only: a real run always asks first")
    if a.e1 == (a.k is not None):
        raise SystemExit("give --e1 (the E1-ctrl schedule) or --k (one episode)")

    gdir = Path(a.goals).expanduser()
    gj = json.loads((gdir / "goals.json").read_text())
    home = np.asarray(gj["home"], np.float64)
    goals = {g["k"]: np.asarray(g.get("position", home + np.r_[g["offset"], 0.0]), np.float64) for g in gj["goals"]}
    label = "e1" if a.e1 else "pilot"
    schedule = e1_schedule() if a.e1 else [(a.controller, a.k)]
    out = Path(a.out).expanduser()
    eps = brl.read_jsonl(out / "episodes.jsonl")
    done = [e for e in eps if e["label"] == label and e["outcome"] != "aborted"]
    if a.e1 and len(done) >= len(schedule):
        raise SystemExit(f"{out}: all {len(schedule)} E1 episodes are done")
    first = len(done) if a.e1 else 0
    lo = np.r_[home[:2] - a.box, max(a.z_floor, home[2] - a.z_down)]
    hi = np.r_[home[:2] + a.box, home[2] + a.z_up]
    plan_s = 72.5 if a.samples >= 800 else 72.5 * a.samples / 800

    print(f"{label}: episodes {first} to {len(schedule) - 1} of {len(schedule)}; planner CEM {a.samples} samples, "
          f"{a.cem_steps} steps, horizon 1; at most {a.max_steps} moves; success within {100 * a.success:.0f} cm.")
    print(f"home {np.round(home, 3).tolist()} m; box x {lo[0]:.3f}-{hi[0]:.3f}, y {lo[1]:.3f}-{hi[1]:.3f}, "
          f"z {lo[2]:.3f}-{hi[2]:.3f} m; turn of the turned controller {a.turn:+.0f} deg.")
    for i in range(first, len(schedule)):
        c, k = schedule[i]
        g = goals[k]
        print(f"  episode {i:2d}: {c:6s} goal {k} at {np.round(g, 3).tolist()} "
              f"({100 * np.linalg.norm(g[:2] - home[:2]):.0f} cm from home)")
    n_left = len(schedule) - first
    print(f"Time: about {n_left * 6 * (plan_s + 6) / 3600:.1f}-{n_left * a.max_steps * (plan_s + 6) / 3600:.1f} h "
          f"({plan_s:.0f} s for each plan).")
    if a.dry_run:
        print("Dry run: no robot, no model, no files.")
        return 0

    (out / "img").mkdir(parents=True, exist_ok=True)
    meta_path = out / "meta.json"
    run_id = time.strftime("%Y%m%d_%H%M%S")
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else dict(created=run_id, runs=[])
    meta.update(goals=str(gdir), goals_created=gj.get("created"), home=home.tolist(), box_lo=lo.tolist(),
                box_hi=hi.tolist(), samples=a.samples, cem_steps=a.cem_steps, max_steps=a.max_steps,
                success_m=a.success, turn_deg=a.turn, tip_offset=a.tip_offset, mock=a.mock,
                note="command = planner side, before the turn; applied = what the arm was sent")
    meta["runs"].append(dict(run_id=run_id, args=vars(a)))

    arm, mock_cam = brl.make(a.mock, a.speed, seed=a.seed)
    if a.mock:
        arm.p = home.copy()
        if "O_T_EE_home" in gj:                         # the stand-in hand has the real home orientation
            arm.R = np.asarray(gj["O_T_EE_home"], np.float64).reshape(4, 4).T[:3, :3].copy()
        planner = vp.MockPlanner(samples=a.samples, steps=a.cem_steps, seed=a.seed, tip_offset=a.tip_offset)
    else:
        print("Loading V-JEPA 2-AC (about 15 s) ...")
        planner = vp.Planner(samples=a.samples, steps=a.cem_steps, seed=a.seed + 1000 * len(meta["runs"]),
                             tip_offset=a.tip_offset)
    goal_z = {}
    for k in sorted({k for _, k in schedule[first:]}):
        rgb = np.asarray(Image.open(gdir / "img" / f"goal_{k}.png").convert("RGB"))
        goal_z[k] = planner.goal(rgb, position=goals[k])
    meta_path.write_text(json.dumps(meta, indent=1))

    pose_now = arm.pose()
    if "O_T_EE_home" in gj:
        turn = turn_from_home_deg(pose_now, gj["O_T_EE_home"])
        print(f"hand orientation: {turn:.1f} deg from the home orientation of the goal images")
        if turn > a.max_turn:
            raise SystemExit(f"The hand is turned {turn:.1f} deg from home (limit {a.max_turn:g}). Put the arm back at "
                             f"the home joints first with move_to_q and the home Q of LOG.md (robot/README.md, step E1). "
                             f"Nothing moved.")
    pos = brl.position(pose_now)
    far = float(np.linalg.norm(pos - home))
    brl.confirm(
        f"E1 into {out}: {n_left} episode(s). Each: from home, up to {a.max_steps} moves planned by V-JEPA 2-AC "
        f"(at most 5 cm in each of x, y and z, inside the box above), then back to home."
        + (f" FIRST the hand moves {100 * far:.1f} cm back to home." if far > 0.005 else "")
        + " The scene must match the goal images of Goals A." + (" MOCK: nothing moves." if a.mock else ""),
        assume_yes=a.yes)
    cam = brl.open_camera(mock_cam)
    R = brl.rot(a.turn)
    attempt = len(eps)                                   # every attempt in this folder gets its own number
    try:
        for i in range(first, len(schedule)):
            ctrl, k = schedule[i]
            g = goals[k]
            ep = dict(label=label, i=i, attempt=attempt, controller=ctrl, k=k, run_id=run_id, started=time.time())
            left = go_home(arm, home)
            if left > 0.01:
                raise SystemExit(f"episode {i}: the hand is {100 * left:.1f} cm from home. Stopped.")
            brl.log(f"episode {i}: {ctrl} controller, goal {k}")
            n_moves, outcome, reason, first_move = 0, None, "", None
            try:
                for t in range(a.max_steps + 1):
                    time.sleep(a.settle)
                    pose = arm.pose()
                    p = brl.position(pose)
                    img = cam.grab()
                    dist = float(np.linalg.norm(p - g))
                    if dist <= a.success or t == a.max_steps:
                        brl.save_png(img, out / "img" / f"e{attempt:03d}_final.png")
                        outcome = "success" if dist <= a.success else "fail"
                        break
                    name = f"e{attempt:03d}_t{t:02d}.png"
                    brl.save_png(img, out / "img" / name)
                    act, secs = planner.plan(img, pose, goal_z[k])
                    cmd = act[:3].copy()
                    sent = cmd.copy()
                    if ctrl == "turned":
                        sent[:2] = R @ cmd[:2]
                    sent, cut = into_box(p, sent, lo, hi)
                    true = g - p
                    row = dict(label=label, i=i, attempt=attempt, t=t, run_id=run_id, controller=ctrl, k=k, img=name,
                               O_T_EE=list(map(float, pose)), dist_m=dist, action=act.tolist(),
                               command=cmd.tolist(), sent=sent.tolist(), cut=cut, plan_s=secs,
                               cmd_angle_err_deg=angle_deg(cmd[:2], true[:2]),
                               sent_angle_err_deg=angle_deg(sent[:2], true[:2]))
                    if first_move is None:
                        first_move = row
                    brl.log(f"  step {t:2d}: {100 * dist:4.1f} cm to goal | command ({100 * cmd[0]:+4.1f}, "
                            f"{100 * cmd[1]:+4.1f}, {100 * cmd[2]:+4.1f}) cm | sent ({100 * sent[0]:+4.1f}, "
                            f"{100 * sent[1]:+4.1f}, {100 * sent[2]:+4.1f}) cm{' CUT' if cut else ''} | "
                            f"angle error {row['sent_angle_err_deg']:+5.0f} deg | plan {secs:.0f} s")
                    if a.step:
                        ans = input("    Enter = move, q = stop (the arm stays): ").strip().lower()
                        if ans == "q":
                            brl.append_jsonl(out / "steps.jsonl", row)
                            reason = "stopped by the user"
                            raise KeyboardInterrupt
                    res = arm.move_xyz(float(sent[0]), float(sent[1]), float(sent[2]), guard=sent[2] < -0.002)
                    row.update(moved_cm=res["moved_cm"], contact=res["contact"], skipped=res.get("skipped", False))
                    brl.append_jsonl(out / "steps.jsonl", row)
                    n_moves += 1
                    if res["contact"]:
                        outcome, reason = "fail", "contact (force guard)"
                        time.sleep(a.settle)
                        p = brl.position(arm.pose())
                        dist = float(np.linalg.norm(p - g))
                        break
            except (RuntimeError, KeyboardInterrupt) as e:
                ep.update(outcome="aborted", reason=reason or f"{type(e).__name__}: {e}", moves=n_moves,
                          ended=time.time())
                brl.append_jsonl(out / "episodes.jsonl", ep)
                raise
            p_end = brl.position(arm.pose())
            ep.update(outcome=outcome, reason=reason, success=outcome == "success", moves=n_moves,
                      final_dist_m=float(np.linalg.norm(p_end - g)), final_dist_xy_m=float(np.linalg.norm((p_end - g)[:2])),
                      first_cmd_angle_err_deg=None if first_move is None else first_move["cmd_angle_err_deg"],
                      first_sent_angle_err_deg=None if first_move is None else first_move["sent_angle_err_deg"],
                      ended=time.time())
            brl.append_jsonl(out / "episodes.jsonl", ep)
            brl.log(f"episode {i}: {outcome.upper()} after {n_moves} moves, {100 * ep['final_dist_m']:.1f} cm from "
                    f"the goal{(' (' + reason + ')') if reason else ''}")
            attempt += 1
    except KeyboardInterrupt:
        print("\nStopped. The arm stays where it is. Run the same command again to go on (it moves home first).")
        return 1
    except RuntimeError as e:
        print(f"\nStopped: {e}\nThe arm stays where it is. Check the arm and Desk, then run the same command again.")
        return 1
    finally:
        cam.close()
    left = go_home(arm, home)
    brl.log(f"back at home within {100 * left:.1f} cm")
    eps = [e for e in brl.read_jsonl(out / "episodes.jsonl") if e["label"] == label and e["outcome"] != "aborted"]
    for c in ("normal", "turned"):
        sel = [e for e in eps if e["controller"] == c]
        if sel:
            print(f"{label} {c}: {sum(e['success'] for e in sel)} of {len(sel)} reached")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
