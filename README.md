# Rubik's Cube Solver — make.fun rubiks-cube-solver-01-run-20261129

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/cashonly1nly/makefun-rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/cashonly1nly/makefun-rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver written from scratch in a single file (`main.ts`, Node 22,
standard library only, no network). It implements Herbert Kociemba's two-phase
algorithm and answers all 10 cubes of a set in one run, well inside the
60-second wall budget.

## How it works

**Phase 1** drives the cube into the subgroup H = ⟨U, D, R2, F2, L2, B2⟩ (all
corners and edges oriented, the four middle-slice edges inside the slice) with
an iterative-deepening depth-first search. **Phase 2** finishes the cube inside
H with a second iterative-deepening search. Both searches are guided by
pruning tables built once at start-up by breadth-first search:

- phase 1: (edge flip × slice) and (corner twist × slice)
- phase 2: (corner permutation × slice permutation) and (edge permutation × slice permutation)

To shorten solutions the solver also:

- solves the **inverse cube** (the search is not symmetric — the inverse
  sometimes yields a shorter solution),
- solves the cube under the two **whole-cube rotations** that make another axis
  the U/D axis (each rotation searches a different two-phase subgroup),
- spends its leftover node budget **re-searching the longest solutions** in
  rounds, enumerating more phase-1 solutions at each depth (round-robin, so
  one stuck cube cannot hog every round).

Every search is bounded by a **counted number of search nodes, never by the
wall clock**, so two runs on the same set write byte-identical outputs. Every
solution is **verified by replaying it** on the scrambled cube before it is
written; a candidate that does not solve the cube is discarded.

## How to run

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads `$MAKEFUN_INPUT_DIR/<id>/cube.txt` (default `/input`) and writes
`$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` (default `/output`), creating each
output directory itself. Solutions are moves separated by whitespace
(`U`, `U2`, `U'`, …) in the half-turn metric.

## Practice result

Scored with the kit's own scorer on the practice set
(`kit/practice`, par 14/15/14/14/16/14/14/15/16/15):

| cube | i001 | i002 | i003 | i004 | i005 | i006 | i007 | i008 | i009 | i010 |
| ---- | ---- | ---- | ---- | ---- | ---- | ---- | ---- | ---- | ---- | ---- |
| moves | 16 | 17 | 16 | 15 | 18 | 19 | 20 | 20 | 20 | 17 |

- **Score: 758,801** (house baseline two-phase 1.0.0: 564,967)
- **All 10 cubes answered**, mean 17.8 moves
- **Runtime: ~34 s** for the whole set on this machine
- **Determinism: two runs write byte-identical outputs** (verified with `diff -r`)

## Files

- `main.ts` — the solver (everything is in this one file)
- `LICENSE` — MIT
- `.makefun/owner.json` — claim file naming the payout wallet
