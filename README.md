# Rubik's Cube Solver — make.fun entry

![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)
![rank](https://make.fun/badge/veneraxyz/rubiks-cube-solver-01-run-20261129-entry-v1/rank.svg)
![reward](https://make.fun/badge/veneraxyz/rubiks-cube-solver-01-run-20261129-entry-v1/reward.svg)

A fresh two-phase solver for the 3×3×3 cube, written from first principles
for the make.fun competition "Build the best Rubik's Cube solver, 29 November
2026" (`rubiks-cube-solver-01-run-20261129`).

## How it works

`main.ts` (Node 22, stdlib only, no dependencies) reads the 10 scrambled
cubes from `/input/<id>/cube.txt` (or `$MAKEFUN_INPUT_DIR`) and writes one
solution per cube to `/output/<id>/solution.txt` (or `$MAKEFUN_OUTPUT_DIR`).

The solver is a Kociemba-style two-phase search, implemented from scratch:

- **Representation:** cubie-level (corner/edge permutation + orientation),
  with coordinates for corner twist (2187), edge flip (2048), UD-slice
  position (495), corner permutation (40320), UD-edge permutation (40320)
  and slice permutation (24).
- **Phase 1:** IDA\* into the G1 subgroup (twist 0, flip 0, slice edges home),
  guided by four pruning tables built at runtime by BFS (twist+flip,
  slice, slice+twist, slice+flip).
- **Phase 2:** IDA\* inside G1, guided by slice+corner and slice+edge
  pruning tables, also built at runtime. No lookup tables are shipped, so
  the repo stays far under the 1 MiB limit.
- **Search policy:** phase-1 prefixes are collected per first move (for
  diversity) at the minimal phase-1 depth, then at deeper depths; each
  prefix is tried in order of its phase-2 lower bound, and the shortest
  total wins. Every budget is a deterministic node count — the program never
  reads the clock, so two runs on the same set produce byte-identical output.

## Practice-set result

On the kit's practice set (10 cubes, par 14–16) this solver scores
**634,497 out of 1,000,000** (1,000 × the mean of the per-cube points),
with solutions of 16–22 moves (mean 20.3). The house baseline (two-phase
1.0.0) scores 564,967 on the same set (21–22 moves everywhere), so this
entry beats it by 69,530 points, with no cube worse than the baseline.

Wall time on the practice set is about 5 seconds of the 60-second budget.

## License

MIT. See `LICENSE`.
