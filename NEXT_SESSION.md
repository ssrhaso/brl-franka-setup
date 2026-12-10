# Session plan, 11 Dec 2026

This plan follows [TEST_DESIGN.md](TEST_DESIGN.md) and changes no decision in it. The safety rules of [CLAUDE.md](CLAUDE.md) apply to each motion command.

**State.** E0-A pass, E1 pass. E2: 30 of 90 episodes (blocks 0-2: turned frozen 0/10, LoH 10/10; normal 5/5 both). The library `~/e2/A2/library.pkl` has entry 0 (turned) and entry 1 (normal).

**Aim.** E2 blocks 3, 4 and 5 (turned, normal, turned): 30 episodes, about 2 h each block (block 4 about 1.5 h).

## Steps

1. **Records (no arm).** `git pull`. Count the finished episodes in `~/e2/A2/episodes.jsonl` (expected 30).
2. **Start-up.** Start the robot (blue lights). Move home with `move_to_q`. Check the ZED image against `~/goals/A2/img/home.png`: camera shift under 5 px (ORB affine fit, as on 10 Dec), blue block within 5 px. Brightness is not a check (auto exposure).
3. **Wrist video (no arm).** Start `robot/wrist_record.py` in the background (demo only).
4. **Blocks 3, 4, 5.** From `robot/`: `~/venvs/vjepa/bin/python e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --episodes 10`, once for each block.
5. **After each block:** LOG.md, RESULTS.md, STATUS.md; run `analysis/fig_*.py`; one commit.
6. **End:** copy `~/e2/A2` and `~/wrist` to Google Drive (tar). Push.

## Also

- The user to decide the open items of [E3_DESIGN.md](E3_DESIGN.md) (section 10).
- Block 3 is the first turned block after a turned block: record whether LoH keeps entry 0 from the first move.

## Stop rules

| Event | Action |
|---|---|
| Two aborted episodes in a row | Stop. Check the home pose and the joint limits |
| Corrupted ZED frames | Stop. Seat the cable directly in the laptop, then repeat the image check |
| The scene or the camera moved | Stop. Restore it with `home.png` |
| `nvidia-smi`: driver/library mismatch | Restart the laptop (automatic NVIDIA update) |

## Do not change

- The planner (800 samples, 10 iterations, 12 moves, success within 5 cm) and the LoH constants.
- `~/e2/A2/library.pkl`: it lives through all blocks.
- Report all episodes. Read rules P1-real and P2-real only when all 90 episodes are complete.
