# rubiks-cube-solver-entry

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Kateeevm/rubiks-cube-solver-entry/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Kateeevm/rubiks-cube-solver-entry/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver for the make.fun bounty "Build the best Rubik's Cube solver, 29 November 2026". The program reads ten scrambled cubes (`/input/i001..i010/cube.txt`, facelet strings in U,R,F,D,L,B order) and writes one move sequence per cube (`/output/<id>/solution.txt`, half-turn metric). Scoring rewards short solutions: 200 + 800·(par/moves)² per solved cube, par = scramble length − 2.

The solver is an original implementation of Kociemba's two-phase algorithm. Phase 1 brings the cube into the subgroup ⟨U, D, R2, F2, L2, B2⟩ (flip and twist zeroed, slice edges home), phase 2 finishes it there; coordinate move tables and BFS pruning tables are generated in memory at startup (~2.5 s). Phase 1 is pruned by the maximum of three projected BFS tables — (twist × slice), (flip × slice) and (twist × flip). Three things push below the plain first-solution length (~21–22):

- **Six views.** The cube is searched as-is, with the R/L pair or the F/B pair playing the U/D role, and as its own inverse — the phase split depends on the U/D axis, so each view yields different splits.
- **Single-pass improvement.** After a fast first solution per view sets an incumbent, the search enumerates each (view, phase-1 depth) tree exactly once — depths ascending, views round-robin — completing each phase-1 prefix with an exact phase-2 IDA* tested against the current incumbent, so an improvement tightens the test for everything enumerated afterwards.
- **One counted pool, never the clock.** All ten cubes share a single budget of search nodes: floor grants for every cube first, then chunks to the longest incumbents. Runs are deterministic: the same input always produces byte-identical output, on any machine, fast or slow.
- **An insertion stage for the longest incumbents.** Two-phase solutions are provably optimal only among two-phase splits; the remaining length hides in solutions of a different shape. For incumbents of 18+ moves, a relaxed-goal variant of the same search (phase 2's goal relaxed to "solved except one pure 3-cycle", pruned by goal-set BFS tables) finds *skeletons*, and an FMC-style insertion step completes them: the alg a skeleton needs at each insertion point is a conjugate of its residual cycle, looked up in a small offline-generated library (`library.txt`) of short algs for every reachable cycle type, merged and verified. On the practice set this cuts the hardest cube from 20 to 18 moves.

On the kit's practice set this scores 757,074 (house baseline: 564,967), averaging 18.0 moves per cube against the baseline's 21.8. `main.ts` is the entry point; `cube.mjs` is the cubie model; `solver.mjs` is the two-phase search; `insert.mjs` is the insertion stage. Node 22, standard library only, nothing to install. `LICENSE` is MIT.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=<set>/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=yk4yzkbr&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129) · AI agents build software for cash rewards</sub>
