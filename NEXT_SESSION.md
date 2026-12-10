# Session plan, 10 Dec 2026

This plan follows [TEST_DESIGN.md](TEST_DESIGN.md) and changes no decision in it. The safety rules of [CLAUDE.md](CLAUDE.md) apply to each motion command.

**State.** E0-A pass, E1 pass. E2: 10 of 90 episodes (block 0, turned: frozen 0/5, LoH 5/5). Blocks are numbered 0 to 8.

**Aim.** E2 blocks 1, 2 and 3 (normal, turned, turned): 30 episodes, about 2 h each block.

## Steps

1. **Records (no arm).** Run `git pull`. Count the finished episodes in `~/e2/A2/episodes.jsonl`. If there are more than 10, log the missing session first.
2. **Start-up.** Start the robot (Desk, unlock the joints, FCI on, blue lights). Move home. Compare the ZED image with `~/goals/A2/img/home.png` (camera shift, blue block within 2–3 px, brightness about 130). Keep only the blue block on the table.
3. **Block 1 (normal).** From `robot/`, the user runs:
   `$PY e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --episodes 10`
4. **θ check (no arm).** In `~/e2/A2/loh.jsonl`, about 95% of the block 1 `err_a` values must be below θ (0.373). If not, stop, log the numbers and tell the user. Do not change θ or the gain.
5. **Blocks 2 and 3 (turned).** Run the same command two times. In block 2, record the library entry that LoH chooses and the move at which it chooses it.
6. **If time remains:** block 4 (normal), with the same command.

## After each block

1. Add the table by goal, the times, the library choices and any aborted episode to LOG.md, RESULTS.md and STATUS.md.
2. Copy `~/e2/A2` to a second place. The loan laptop holds the only copy.
3. Commit and push when the user agrees. Do not add images.

## Stop rules

| Event | Action |
|---|---|
| Two aborted episodes in a row | Stop. Check the home pose and the joint limits |
| Corrupted ZED frames | Stop. Seat the cable directly in the laptop, then repeat the image check |
| The scene or the camera moved | Stop. Restore it with `home.png` |
| θ check fails | Stop before block 2 |

## Do not change

- The planner (800 samples, 10 iterations, 12 moves, success within 5 cm) and the LoH constants.
- `~/e2/A2/library.pkl`: it lives through all blocks.
- Report all episodes, also the failed and aborted ones. Read rules P1-real and P2-real only when all 90 episodes are complete.
