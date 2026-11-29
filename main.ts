// main.ts — entry point. Reads the ten cubes of the set from the input
// directory and solves them under one shared, deterministic node pool:
// every cube first gets a first solution per view plus a floor grant of
// improvement search; the rest of the pool is granted in chunks to the
// cubes whose incumbent is longest (the most headroom above any par in
// 14..16). Afterwards, an insertion stage (insert.mjs) attacks the
// longest incumbents with FMC-style skeleton + insertion shortening
// under its own small counted budget.
// Plain JavaScript in a .ts file (Node's type stripping runs it as-is);
// standard library only.
//
// All budgets are counted in search nodes, never read from the clock, so
// two runs over the same set write byte-identical outputs.

import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { Cube, moveName, polish } from './cube.mjs';
import { initTables, beginCube, grantCube, cubeResult } from './solver.mjs';
import { skeletonSearch, insertOptimize, loadLibrary } from './insert.mjs';

// Total counted search nodes for the whole set, pass 1 included. At
// this machine's ~20M nodes/s that is ~35 s of search in the worst
// case (every cube unexhausted), less on sets whose enumerations run
// dry early.
const GLOBAL_NODE_CAP = 700000000;
// First improvement grant per cube, before pool rounds begin.
const FLOOR_GRANT = 40000000;
// Pool grant chunk.
const CHUNK_GRANT = 60000000;
// Insertion stage: only incumbents of 18+ moves can gain (a skeleton is
// at most incumbent-1, the shortest library algs are 6, and junction
// cancellations never exceeded 7 in measurement). Per-cube and total
// counted skeleton-search nodes; the best skeletons were measured to
// appear within ~10-20M nodes, long before the enumeration completes.
const INSERT_MIN_INCUMBENT = 18;
const INSERT_CUBE_CAP = 20000000;
const INSERT_TOTAL_CAP = 70000000;
const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();

const jobs = [];
for (let i = 1; i <= 10; i++) {
  const id = 'i' + String(i).padStart(3, '0');
  const job = { id, cube: null, st: null, err: null };
  try {
    const text = readFileSync(join(inputDir, id, 'cube.txt'), 'utf8');
    const cube = Cube.fromFacelets(text.trim());
    if (cube !== null && !cube.isSolved()) {
      job.cube = cube;
      job.st = beginCube(cube);
    }
  } catch (err) {
    job.err = err;
  }
  jobs.push(job);
}

const totalSpent = () => jobs.reduce((s, j) => s + (j.st ? j.st.spent : 0), 0);

// Floor grants: every cube gets a bounded improvement search first, so
// no cube is left at its pass-1 length while others feast.
for (const job of jobs) {
  if (!job.st) continue;
  if (totalSpent() >= GLOBAL_NODE_CAP) break;
  grantCube(job.st, FLOOR_GRANT);
}

// Pool rounds: grant chunks to the longest incumbent among cubes whose
// enumeration has not run dry.
for (;;) {
  if (totalSpent() >= GLOBAL_NODE_CAP) break;
  const active = jobs.filter((j) => j.st && !j.st.exhausted);
  if (active.length === 0) break;
  active.sort((a, b) => (b.st.incumbent.len - a.st.incumbent.len) || (a.id < b.id ? -1 : 1));
  const job = active[0];
  grantCube(job.st, Math.min(CHUNK_GRANT, GLOBAL_NODE_CAP - totalSpent()));
}

// Insertion stage: skeleton + insertion shortening for the longest
// incumbents, longest first (ties by id), under the stage's counted
// budget. Purely additive: a job's moves are replaced only by a shorter
// verified solution.
try {
  const eligible = jobs
    .filter((j) => j.st && j.st.incumbent.len >= INSERT_MIN_INCUMBENT)
    .sort((a, b) => (b.st.incumbent.len - a.st.incumbent.len) || (a.id < b.id ? -1 : 1));
  if (eligible.length > 0) {
    const libText = readFileSync(join(dirname(fileURLToPath(import.meta.url)), 'library.txt'), 'utf8');
    const lib = loadLibrary(libText);
    let insertSpent = 0;
    for (const job of eligible) {
      if (insertSpent >= INSERT_TOTAL_CAP) break;
      const cap = Math.min(INSERT_CUBE_CAP, INSERT_TOTAL_CAP - insertSpent);
      const { skeletons, nodes } = skeletonSearch(job.cube, cap, { maxLen: job.st.incumbent.len - 1, keep: 12 });
      insertSpent += nodes;
      let bestLen = job.st.incumbent.len;
      for (const sk of skeletons) {
        const cand = insertOptimize(job.cube, sk, bestLen, lib);
        if (cand) {
          job.finalMoves = cand;
          bestLen = cand.length;
        }
      }
    }
  }
} catch (err) {
  // The stage is an optimisation only; its failure must never sink the
  // two-phase results.
  console.error('insertion stage', err);
}

for (const job of jobs) {
  let moves = [];
  try {
    if (job.st) {
      moves = polish(job.finalMoves ?? cubeResult(job.st));
      if (!job.cube.clone().apply(moves).isSolved()) {
        throw new Error('internal: final solution does not solve the cube');
      }
    }
  } catch (err) {
    // Never let one cube sink the whole set: an empty file scores 0 for
    // that cube only, a crash would score 0 for all ten.
    console.error(job.id, job.err ?? err);
    moves = [];
  }
  mkdirSync(join(outputDir, job.id), { recursive: true });
  writeFileSync(join(outputDir, job.id, 'solution.txt'), moves.map(moveName).join(' ') + (moves.length > 0 ? '\n' : ''));
}
