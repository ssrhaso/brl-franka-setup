# Session plan, next session (after 11 Dec 2026)

This plan follows [TEST_DESIGN.md](TEST_DESIGN.md) and changes no decision in it. The safety rules of [CLAUDE.md](CLAUDE.md) apply to each motion command.

**State.** E0-A pass, E1 pass. E2: 50 of 90 episodes (blocks 0-4). Turned: frozen 0/15, LoH 15/15. Normal: frozen 10/10, LoH 10/10 (if episodes 48 and 49 pass; see LOG.md of 11 Dec). The library `~/e2/A2/library.pkl` has entry 0 (turned) and entry 1 (normal).

**Aim.** E2 blocks 5, 6, 7 and 8 (turned, turned, normal, turned): 40 episodes, about 6.5 h. This completes E2.

## Steps

1. **Records (no arm).** `git pull`. Count the finished episodes in `~/e2/A2/episodes.jsonl` (expected 50).
2. **Start-up.** Start the robot from the control box (emergency stop up, rocker switch). Wait for blue lights. Move home with `move_to_q`.
3. **Scene.** `~/venvs/vjepa/bin/python robot/scene_check.py`. Camera shift under 5 px, blue block within 5 px. If the camera moved, use `robot/scene_live.py` (live overlay window) to align it. Brightness is not a check (auto exposure).
4. **Wrist video (no arm).** Start `robot/wrist_record.py` in the background (demo only).
5. **E2.** From `robot/`: `~/venvs/vjepa/bin/python e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --episodes 20` (blocks 5 and 6, about 3.5 h, one `yes`), then the same with `--episodes 20` for blocks 7 and 8 (about 3 h).
6. **After E2 (90 episodes):** read P1-real and P2-real (TEST_DESIGN.md). LOG.md, RESULTS.md, STATUS.md; run `analysis/fig_*.py`; commit.
7. **End:** tar `~/e2/A2` and `~/wrist` for Google Drive. The user pushes.

## Then

- E3 (pick and place). The user decides the open items of [E3_DESIGN.md](E3_DESIGN.md) (section 10). Only after E2 is complete: the green and yellow blocks must not be in the scene during E2.

## Stop rules

| Event | Action |
|---|---|
| Joint-limit reflex | Recorded as a fail by the runner (rule of 11 Dec). Clear the reflex in Desk, then run the same command again |
| Two other aborted episodes in a row | Stop. Check the home pose and the joint limits |
| Corrupted ZED frames | Stop. Seat the cable directly in the laptop, then repeat the scene check |
| The scene or the camera moved | Stop. Restore it with `scene_check.py` / `scene_live.py` |
| `nvidia-smi`: driver/library mismatch | Restart the laptop (automatic NVIDIA update) |

## Do not change

- The planner (800 samples, 10 iterations, 12 moves, success within 5 cm) and the LoH constants.
- `~/e2/A2/library.pkl`: it lives through all blocks.
- Report all episodes. Read rules P1-real and P2-real only when all 90 episodes are complete.
