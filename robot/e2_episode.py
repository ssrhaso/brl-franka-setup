#!/usr/bin/env python3
"""E2-ctrl episodes (TEST_DESIGN.md): the frozen V-JEPA 2-AC planner against LoH, with the normal and the turned
controller.

Schedule (TEST_DESIGN.md, E2-ctrl): 9 blocks of 5 goals: turned, normal, turned, turned, normal, turned, turned,
normal, turned. Inside a block the arms alternate: frozen goal 0, LoH goal 0, frozen goal 1, LoH goal 1, ... (90
episodes). The goals are those of the Goals folder, in the same order in every block.

One episode is as in e1_episode.py (same planner, safety box, success radius, 12 moves, the turn of the turned
controller applied in our code, the record keeps the command BEFORE the turn). The LoH arm differs only in the
planner's rollout: before each plan, robot/loh_robot.py reads the last move with the frozen predictor, asks the
library for the hand, and the planner plans through it. The arm always gets the command itself (turned by the
controller if the block is turned), never the mapped action.

The LoH library lives through all episodes: it is saved to <out>/library.pkl after each LoH episode and loaded at
the start of each run. An aborted episode (stop, cable, error) does not reach the library and is run again.
Exception (11 Dec 2026, LOG.md): a joint-limit reflex caused by the planner's own moves is recorded as a fail of
that arm (both arms) and is not run again.

Calibration (theta, theta_sq, gain, s2) from the E0-A analysis: --calib calib/e0a.json. A real run refuses to start
without it.

  $PY e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --dry-run
  $PY e2_episode.py --goals ~/goals/A2 --out /tmp/e2_mock --mock --yes          # stand-ins; no robot, no GPU
  $PY e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json   # the counted run (resumes)

Output (--out): meta.json, episodes.jsonl, steps.jsonl, loh.jsonl (the LoH decisions and readings),
library.pkl, img/eNNN_tTT.png and img/eNNN_final.png.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from PIL import Image

import brl
import loh_robot as LR
import vjepa_planner as vp
from e1_episode import angle_deg, go_home, into_box, turn_from_home_deg

N_GOALS = 5
BLOCKS = ("turned", "normal", "turned", "turned", "normal", "turned", "turned", "normal", "turned")
ARMS = ("frozen", "loh")


def e2_schedule():
    """[(block, controller, arm, goal)] in run order (90 episodes)."""
    return [(bi, c, arm, k) for bi, c in enumerate(BLOCKS) for k in range(N_GOALS) for arm in ARMS]


def applied_action(cmd_xyz, pose0, pose1) -> np.ndarray:
    """The 7-D action for the sensor: the command x, y, z with the applied rotation (from the poses before and after,
    as poses_to_diff) and gripper 0."""
    from scipy.spatial.transform import Rotation
    a = np.asarray(pose0, np.float64).reshape(4, 4).T[:3, :3]
    b = np.asarray(pose1, np.float64).reshape(4, 4).T[:3, :3]
    rot = Rotation.from_matrix(b @ a.T).as_euler("xyz", degrees=False)
    return np.r_[np.asarray(cmd_xyz, np.float64)[:3], rot, 0.0]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--goals", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--calib", default=None, help="calib/e0a.json of the E0-A analysis (theta, theta_sq, gain, s2)")
    ap.add_argument("--samples", type=int, default=800)
    ap.add_argument("--cem-steps", type=int, default=10)
    ap.add_argument("--max-steps", type=int, default=12)
    ap.add_argument("--success", type=float, default=0.05)
    ap.add_argument("--turn", type=float, default=90.0)
    ap.add_argument("--box", type=float, default=0.22)
    ap.add_argument("--z-down", type=float, default=0.08)
    ap.add_argument("--z-up", type=float, default=0.10)
    ap.add_argument("--z-floor", type=float, default=0.15)
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--settle", type=float, default=0.7)
    ap.add_argument("--tip-offset", type=float, default=0.0)
    ap.add_argument("--max-turn", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--episodes", type=int, default=0, help="stop after this many finished episodes in this run (0: all)")
    ap.add_argument("--step", action="store_true", help="ask for Enter before each move")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--yes", action="store_true", help="skip the prompt (only with --mock)")
    a = ap.parse_args(argv)
    if a.yes and not a.mock:
        raise SystemExit("--yes is for --mock only: a real run always asks first")

    gdir = Path(a.goals).expanduser()
    gj = json.loads((gdir / "goals.json").read_text())
    home = np.asarray(gj["home"], np.float64)
    goals = {g["k"]: np.asarray(g.get("position", home + np.r_[g["offset"], 0.0]), np.float64) for g in gj["goals"]}
    schedule = e2_schedule()
    out = Path(a.out).expanduser()
    eps = brl.read_jsonl(out / "episodes.jsonl")
    done = [e for e in eps if e["outcome"] != "aborted"]
    first = len(done)
    if first >= len(schedule):
        raise SystemExit(f"{out}: all {len(schedule)} E2 episodes are done")
    last = len(schedule) if not a.episodes else min(len(schedule), first + a.episodes)
    lo = np.r_[home[:2] - a.box, max(a.z_floor, home[2] - a.z_down)]
    hi = np.r_[home[:2] + a.box, home[2] + a.z_up]

    if a.calib:
        cal = json.loads(Path(a.calib).expanduser().read_text())
    elif a.mock:
        cal = dict(theta=1.0, theta_sq=1.0, gain=1.0, s2=0.03, note="mock values")
    else:
        cal = None
    print(f"E2: episodes {first} to {last - 1} of {len(schedule)}; CEM {a.samples} samples, {a.cem_steps} steps, "
          f"horizon 1; at most {a.max_steps} moves; success within {100 * a.success:.0f} cm; turn {a.turn:+.0f} deg.")
    print(f"calibration: {cal}")
    for i in range(first, last):
        bi, c, arm, k = schedule[i]
        print(f"  episode {i:2d}: block {bi} {c:6s} {arm:6s} goal {k}")
    print(f"Time: about {(last - first) * 6 * 78 / 3600:.1f}-{(last - first) * a.max_steps * 78 / 3600:.1f} h.")
    if a.dry_run:
        print("Dry run: no robot, no model, no files.")
        return 0
    if cal is None:
        raise SystemExit("No calibration: give --calib calib/e0a.json (the E0-A analysis). Nothing moved.")
    for key in ("theta", "theta_sq", "gain", "s2"):
        if key not in cal:
            raise SystemExit(f"--calib has no {key}. Nothing moved.")
    tips = {"desk": 0.0, "fingertip": 0.06}         # the state point of the E0-A analysis must be the state point here
    if not a.mock and cal.get("tool_point") in tips and abs(tips[cal["tool_point"]] - a.tip_offset) > 1e-6:
        raise SystemExit(f"--calib was made at the {cal['tool_point']} tool point ({tips[cal['tool_point']]} m), "
                         f"but --tip-offset is {a.tip_offset} m. Nothing moved.")

    (out / "img").mkdir(parents=True, exist_ok=True)
    meta_path = out / "meta.json"
    run_id = time.strftime("%Y%m%d_%H%M%S")
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else dict(created=run_id, runs=[])
    meta.update(goals=str(gdir), goals_created=gj.get("created"), home=home.tolist(), box_lo=lo.tolist(),
                box_hi=hi.tolist(), samples=a.samples, cem_steps=a.cem_steps, max_steps=a.max_steps,
                success_m=a.success, turn_deg=a.turn, calib=cal, mock=a.mock, blocks=list(BLOCKS),
                note="command = planner side, before the turn; sent = what the arm got; the LoH arm plans through "
                     "the chosen hand, the arm gets the command")
    meta["runs"].append(dict(run_id=run_id, args=vars(a)))

    arm_hw, mock_cam = brl.make(a.mock, a.speed, seed=a.seed)
    if a.mock:
        arm_hw.p = home.copy()
        if "O_T_EE_home" in gj:
            arm_hw.R = np.asarray(gj["O_T_EE_home"], np.float64).reshape(4, 4).T[:3, :3].copy()
        planner = vp.MockPlanner(samples=a.samples, steps=a.cem_steps, seed=a.seed, tip_offset=a.tip_offset)
        sensor = LR.MockSensor(theta=cal["theta"], seed=a.seed)
    else:
        print("Loading V-JEPA 2-AC (about 15 s) ...")
        planner = vp.Planner(samples=a.samples, steps=a.cem_steps, seed=a.seed + 1000 * len(meta["runs"]),
                             tip_offset=a.tip_offset)
        sensor = LR.VJepaSensor(planner, cal["theta"], cal["theta_sq"])
    agent = LR.RobotLoH(sensor, cal)
    lib_path = out / "library.pkl"
    if lib_path.exists():
        agent.load(lib_path)
        print(f"LoH library loaded: {len(agent.lib.entries)} hands, {agent.episodes} LoH episodes so far")
    goal_z = {}
    for k in sorted({k for *_, k in schedule[first:last]}):
        rgb = np.asarray(Image.open(gdir / "img" / f"goal_{k}.png").convert("RGB"))
        goal_z[k] = planner.goal(rgb, position=goals[k])
    meta_path.write_text(json.dumps(meta, indent=1))

    pose_now = arm_hw.pose()
    if "O_T_EE_home" in gj:
        turn = turn_from_home_deg(pose_now, gj["O_T_EE_home"])
        print(f"hand orientation: {turn:.1f} deg from the home orientation of the goal images")
        if turn > a.max_turn:
            raise SystemExit(f"The hand is turned {turn:.1f} deg from home (limit {a.max_turn:g}). Use move_to_q with "
                             f"the home Q first. Nothing moved.")
    far = float(np.linalg.norm(brl.position(pose_now) - home))
    brl.confirm(f"E2 into {out}: {last - first} episode(s), frozen and LoH in turn. Each: from home, up to "
                f"{a.max_steps} moves planned by V-JEPA 2-AC (at most 5 cm in each of x, y and z, inside the box), "
                f"then back to home." + (f" FIRST the hand moves {100 * far:.1f} cm back to home." if far > 0.005 else "")
                + " The scene must match the goal images." + (" MOCK: nothing moves." if a.mock else ""),
                assume_yes=a.yes)
    cam = brl.open_camera(mock_cam)
    R = brl.rot(a.turn)
    attempt = len(eps)
    try:
        for i in range(first, last):
            bi, ctrl, arm, k = schedule[i]
            g = goals[k]
            ep = dict(label="e2", i=i, attempt=attempt, block=bi, controller=ctrl, arm=arm, k=k, run_id=run_id,
                      started=time.time())
            left = go_home(arm_hw, home)
            if left > 0.01:
                raise SystemExit(f"episode {i}: the hand is {100 * left:.1f} cm from home. Stopped.")
            brl.log(f"episode {i}: block {bi}, {ctrl} controller, {arm}, goal {k}")
            planner.hand, planner.prev_xy = None, np.zeros(2)
            if arm == "loh":
                M, b, d = agent.start_episode()
                planner.hand = None if (d == 0 and np.allclose(M, np.eye(2)) and not np.any(b)) else (M, b, d)
                brl.append_jsonl(out / "loh.jsonl", dict(attempt=attempt, i=i, t=-1, choice=agent.choice))
            n_moves, outcome, reason, first_move = 0, None, "", None
            try:
                for t in range(a.max_steps + 1):
                    time.sleep(a.settle)
                    pose = arm_hw.pose()
                    p = brl.position(pose)
                    img = cam.grab()
                    dist = float(np.linalg.norm(p - g))
                    z_now = p.copy() if a.mock else planner.encode(img)
                    if arm == "loh" and t > 0:
                        M, b, d = agent.before_plan(z_now)
                        planner.hand = None if (d == 0 and np.allclose(M, np.eye(2)) and not np.any(b)) else (M, b, d)
                        planner.prev_xy = agent.prev_xy.copy()
                        brl.append_jsonl(out / "loh.jsonl", dict(attempt=attempt, i=i, t=t, choice=agent.choice,
                                                                 reading=agent.log[-1] if agent.log else None))
                    if dist <= a.success or t == a.max_steps:
                        brl.save_png(img, out / "img" / f"e{attempt:03d}_final.png")
                        outcome = "success" if dist <= a.success else "fail"
                        break
                    name = f"e{attempt:03d}_t{t:02d}.png"
                    brl.save_png(img, out / "img" / name)
                    act, secs = planner.plan(img, pose, goal_z[k], z_now=None if a.mock else z_now)
                    cmd = act[:3].copy()
                    sent = cmd.copy()
                    if ctrl == "turned":
                        sent[:2] = R @ cmd[:2]
                    sent, cut = into_box(p, sent, lo, hi)
                    true = g - p
                    row = dict(label="e2", i=i, attempt=attempt, t=t, run_id=run_id, block=bi, controller=ctrl, arm=arm,
                               k=k, img=name, O_T_EE=list(map(float, pose)), dist_m=dist, action=act.tolist(),
                               command=cmd.tolist(), sent=sent.tolist(), cut=cut, plan_s=secs,
                               hand=None if planner.hand is None else dict(M=np.round(planner.hand[0], 4).tolist(),
                                                                          b=np.round(planner.hand[1], 5).tolist(),
                                                                          d=int(planner.hand[2])),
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
                    res = arm_hw.move_xyz(float(sent[0]), float(sent[1]), float(sent[2]), guard=sent[2] < -0.002)
                    pose_after = arm_hw.pose()
                    if arm == "loh":
                        z0 = p.copy() if a.mock else z_now
                        agent.after_move(z0, vp.state_of(pose, 0.0, a.tip_offset), cmd,
                                         applied_action(cmd, pose, pose_after))
                    row.update(moved_cm=res["moved_cm"], contact=res["contact"], skipped=res.get("skipped", False))
                    brl.append_jsonl(out / "steps.jsonl", row)
                    n_moves += 1
                    if res["contact"]:
                        outcome, reason = "fail", "contact (force guard)"
                        time.sleep(a.settle)
                        p = brl.position(arm_hw.pose())
                        dist = float(np.linalg.norm(p - g))
                        break
            except (RuntimeError, KeyboardInterrupt) as e:
                if isinstance(e, RuntimeError) and "joint_position_limits_violation" in str(e):
                    # Rule of 11 Dec 2026 (LOG.md): the planner drove the arm into a joint limit and the robot
                    # stopped it (reflex). This is a task fail of that arm, not an equipment fault: record it as
                    # a fail, for both arms, and do not run it again. The run still stops: the reflex must be
                    # cleared in Desk.
                    try:
                        p_end = brl.position(arm_hw.pose())
                        dist_end = float(np.linalg.norm(p_end - g))
                    except Exception:
                        dist_end = dist
                    if arm == "loh":
                        ep["loh_end"] = agent.end_episode()
                        agent.save(lib_path)
                    ep.update(outcome="fail", reason=f"joint-limit reflex (counted as fail): {e}", success=False,
                              moves=n_moves, final_dist_m=dist_end,
                              first_cmd_angle_err_deg=None if first_move is None else first_move["cmd_angle_err_deg"],
                              first_sent_angle_err_deg=None if first_move is None else first_move["sent_angle_err_deg"],
                              ended=time.time())
                    brl.append_jsonl(out / "episodes.jsonl", ep)
                    brl.log(f"episode {i}: {arm} {ctrl}: FAIL (joint-limit reflex) after {n_moves} moves, "
                            f"{100 * dist_end:.1f} cm from the goal")
                    raise
                ep.update(outcome="aborted", reason=reason or f"{type(e).__name__}: {e}", moves=n_moves,
                          ended=time.time())
                brl.append_jsonl(out / "episodes.jsonl", ep)
                raise
            if arm == "loh":
                ep["loh_end"] = agent.end_episode()
                agent.save(lib_path)
            p_end = brl.position(arm_hw.pose())
            ep.update(outcome=outcome, reason=reason, success=outcome == "success", moves=n_moves,
                      final_dist_m=float(np.linalg.norm(p_end - g)),
                      first_cmd_angle_err_deg=None if first_move is None else first_move["cmd_angle_err_deg"],
                      first_sent_angle_err_deg=None if first_move is None else first_move["sent_angle_err_deg"],
                      ended=time.time())
            brl.append_jsonl(out / "episodes.jsonl", ep)
            brl.log(f"episode {i}: {arm} {ctrl}: {outcome.upper()} after {n_moves} moves, "
                    f"{100 * ep['final_dist_m']:.1f} cm from the goal{(' (' + reason + ')') if reason else ''}")
            attempt += 1
    except KeyboardInterrupt:
        print("\nStopped. The arm stays where it is. Run the same command again to go on (it moves home first).")
        return 1
    except RuntimeError as e:
        print(f"\nStopped: {e}\nThe arm stays where it is. Check the arm and Desk, then run the same command again.")
        return 1
    finally:
        cam.close()
    left = go_home(arm_hw, home)
    brl.log(f"back at home within {100 * left:.1f} cm")
    eps = [e for e in brl.read_jsonl(out / "episodes.jsonl") if e["outcome"] != "aborted"]
    for c in ("normal", "turned"):
        for arm in ARMS:
            sel = [e for e in eps if e["controller"] == c and e["arm"] == arm]
            if sel:
                print(f"E2 {c:6s} {arm:6s}: {sum(e['success'] for e in sel)} of {len(sel)} reached")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
