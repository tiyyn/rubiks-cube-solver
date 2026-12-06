# Rubik's Cube Solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/tiyyn/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/tiyyn/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver written from scratch for make.fun's
"Build the best Rubik's Cube solver" bounty. Referral code: `pt730fvh`.

## What it does

`main.ts` reads a set of scrambled cubes and writes a short solving move
sequence for each one. Each instance is a 54-letter facelet string
(`cube.txt`, faces in the order U, R, F, D, L, B); each answer is a
`solution.txt` holding moves separated by single spaces
(`U R2 F' ...`), in the half-turn metric, where `U`, `U2` and `U'` each count
as one move.

## How to run

Requires Node 22 (which runs TypeScript directly) and nothing else — the
program uses only the Node standard library and no network.

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads every instance directory under `MAKEFUN_INPUT_DIR` (default
`/input`), solves each cube, and writes `<id>/solution.txt` under
`MAKEFUN_OUTPUT_DIR` (default `/output`). Set `RUBIKS_DEBUG=1` to get
per-cube progress on stderr.

## The algorithm

This is Kociemba's two-phase algorithm, implemented here from scratch.

A cube is kept as cubies: 8 corners (which cubie is where, and how twisted)
and 12 edges (which edge is where, and whether flipped). The solver works in
two phases:

1. **Phase 1** drives the cube into the subgroup G1, where every corner is
   untwisted, every edge is unflipped, and the four slice edges (FR, FL, BL,
   BR) sit inside the UD slice. It is guided by three coordinates — corner
   twist, edge flip, and the positions of the slice edges — and by two
   pruning tables (slice×flip and slice×twist) built by breadth-first search.
2. **Phase 2** solves the cube using only the ten moves that stay inside G1
   (quarter turns of U and D, half turns of R, L, F and B), guided by two
   more pruning tables over corner permutation, edge permutation and slice
   permutation.

Both phases are searched with iterative-deepening A* (IDA*). The outer loop
tries increasing total lengths, so the first solution found for a cube is the
shortest one this search can reach within its node budget. The search is
budgeted by counting search nodes, never by reading the clock, so two runs
produce byte-identical output. All tables are built once at startup from the
move definitions; nothing is read from the network or from outside the
repository.

## Layout

- `main.ts` — the whole solver (entry point, run as `node main.ts`).
- `README.md` — this file.
- `LICENSE` — MIT license.

## License

MIT — see `LICENSE`.
