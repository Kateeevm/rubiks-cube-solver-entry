// insert.mjs — the insertion stage: FMC-style skeleton + insertion
// shortening on top of the two-phase solver's incumbents.
//
// A skeleton is a move sequence that solves the cube except for one pure
// 3-cycle of corners or edges. Skeletons come from a relaxed-goal variant
// of the two-phase search: phase 2's goal is the SET of subgroup states
// whose residual is such a cycle, pruned by four BFS tables over the two
// phase-2 projections (distance of the corner projection to {cp is a
// 3-cycle} combined with distance of the edge projection to {ep = id},
// and the mirror pair). The BFS source sets are enumerated
// constructively, so the tables cost well under a second.
//
// Given a skeleton S with residual rho (orig . S = rho), the alg that
// must be inserted after the prefix S[..k] is exactly the conjugate
// E_k = Q rho^-1 Q^-1 with Q = S[k..]; it is looked up in a small offline
// library (library.txt: for every reachable "supported 3-cycle" element —
// a 3-cycle whose orientation support is exactly the cycled pieces, which
// is the family conjugation stays inside — several short algs found by an
// offline IDA* search). Candidates are merged with polish() and verified
// against the cube before they count. Everything is counted in nodes and
// enumerated in fixed order: the stage is deterministic and purely
// additive — it only ever replaces an incumbent by a shorter verified
// solution.

import { Cube, FACES, polish } from './cube.mjs';
import { tables as T, initTables } from './solver.mjs';

// ---------------------------------------------------------------------------
// coordinates (same conventions as solver.mjs)

const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) CNK[n].push(k === 0 ? 1 : n === 0 ? 0 : k > n ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k]);
}
const cnk = (n, k) => (k < 0 || k > n || n < 0 ? 0 : CNK[n][k]);
const FACT = [1, 1, 2, 6, 24, 120, 720];
function subsetGet(perm, tracked) {
  const k = tracked.length;
  const posOf = new Int8Array(16);
  for (let i = 0; i < perm.length; i++) posOf[perm[i]] = i;
  const ranks = tracked.map((c) => posOf[c]).sort((a, b) => a - b);
  let a = 0;
  for (let j = 0; j < k; j++) a += cnk(ranks[j], j + 1);
  let b = 0;
  const used = new Set();
  for (let i = 0; i < k; i++) {
    const cubie = perm[ranks[i]];
    let smaller = 0;
    for (const c of tracked) if (c < cubie && !used.has(c)) smaller++;
    b += smaller * FACT[k - 1 - i];
    used.add(cubie);
  }
  return a * FACT[k] + b;
}
function subsetSet(perm, tracked, value) {
  const k = tracked.length;
  let b = value % FACT[k];
  let a = (value / FACT[k]) | 0;
  const ranks = new Array(k);
  for (let j = k - 1; j >= 0; j--) {
    let r = j;
    const hi = j === k - 1 ? 12 : ranks[j + 1];
    for (let cand = j; cand < hi; cand++) if (cnk(cand, j + 1) <= a) r = cand;
    ranks[j] = r;
    a -= cnk(r, j + 1);
  }
  const avail = tracked.slice();
  perm.fill(-1);
  for (let i = 0; i < k; i++) {
    const cnt = (b / FACT[k - 1 - i]) | 0;
    b %= FACT[k - 1 - i];
    perm[ranks[i]] = avail.splice(cnt, 1)[0];
  }
}
const twistGet = (cube) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + cube.co[i]; return v; };
const flipGet = (cube) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + cube.eo[i]; return v; };
const SLICE_EDGES = [8, 9, 10, 11];
const UD_CORNERS = [0, 1, 2, 3, 4, 5];
const UD_EDGES = [0, 1, 2, 3, 4, 5];
const frToBrGet = (cube) => subsetGet(cube.ep, SLICE_EDGES);
const urfGet = (cube) => subsetGet(cube.cp, UD_CORNERS);
const urulGet = (cube) => subsetGet(cube.ep, [0, 1, 2]);
const ubdfGet = (cube) => subsetGet(cube.ep, [3, 4, 5]);
const parityOf = (perm) => {
  let s = 0;
  for (let i = perm.length - 1; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (perm[j] > perm[i]) s++;
  return s % 2;
};
const parityGet = (cube) => parityOf(cube.cp);

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495;
const SLICE_GOAL = 494;
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN2 = new Uint8Array(18);
for (const m of MOVES2) IN2[m] = 1;
const PARITY_FLIP = Array.from({ length: 18 }, (_, m) => (m % 3 === 1 ? 0 : 1));
const NEXT1 = [], NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const a = [], b = [];
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (last !== 6 && (f === last || f === last - 3)) continue;
    a.push(m);
    if (IN2[m]) b.push(m);
  }
  NEXT1.push(Int8Array.from(a));
  NEXT2.push(Int8Array.from(b));
}
const dist1 = (flip, twist, slice) =>
  Math.max(T.pruneFlip[flip * N_SLICE + slice], T.pruneTwist[twist * N_SLICE + slice],
    T.pruneTwistFlip[twist * N_FLIP + flip]);

// ---------------------------------------------------------------------------
// goal-set BFS tables over (coord, slicePerm, parity), MOVES2 steps

const GT = { ready: false };
function goalBFS(coordMove, sources) {
  const size = 20160 * 24 * 2;
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  for (const idx of sources) {
    if (table[idx] !== 255) continue;
    table[idx] = 0;
    queue[tail++] = idx;
  }
  while (head < tail) {
    const cur = queue[head++];
    const d = table[cur] + 1;
    const par = cur % 2;
    const perm = ((cur / 2) | 0) % 24;
    const coord = (cur / 48) | 0;
    for (const m of MOVES2) {
      const nxt = ((coordMove[coord * 18 + m] * 24 + T.slicePermMove[perm * 18 + m]) * 2) + (par ^ PARITY_FLIP[m]);
      if (table[nxt] === 255) { table[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return table;
}
function threeCycles(n, restrict) {
  const out = [];
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) for (let k = j + 1; k < n; k++) {
    if (restrict && !restrict([i, j, k])) continue;
    for (const cyc of [[i, j, k], [i, k, j]]) {
      const p = Array.from({ length: n }, (_, x) => x);
      p[cyc[0]] = cyc[1]; p[cyc[1]] = cyc[2]; p[cyc[2]] = cyc[0];
      out.push(p);
    }
  }
  return out;
}
const scratchCube = new Cube();
function decodeEp(urdf, perm, par) {
  const epA = new Array(12), epB = new Array(12);
  subsetSet(epA, UD_EDGES, urdf);
  subsetSet(epB, SLICE_EDGES, SLICE_GOAL * 24 + perm);
  const ep = new Array(12);
  const free = [];
  for (let i = 0; i < 12; i++) {
    ep[i] = epA[i] !== -1 ? epA[i] : epB[i];
    if (ep[i] === -1) free.push(i);
  }
  ep[free[0]] = 6; ep[free[1]] = 7;
  if (parityOf(ep) !== par) { ep[free[0]] = 7; ep[free[1]] = 6; }
  return ep;
}
export function initGoalTables() {
  if (GT.ready) return;
  initTables();
  const c3src = [], c0src = [], e3src = [];
  for (const cp of threeCycles(8, null)) {
    const urf = subsetGet(cp, UD_CORNERS);
    const par = parityOf(cp);
    for (let perm = 0; perm < 24; perm++) c3src.push((urf * 24 + perm) * 2 + par);
  }
  for (let perm = 0; perm < 24; perm++) c0src.push(perm * 2);
  const inSlice = (i) => i >= 8;
  for (const ep of threeCycles(12, ([i, j, k]) => inSlice(i) === inSlice(j) && inSlice(j) === inSlice(k))) {
    const urdf = T.merge[subsetGet(ep, [0, 1, 2]) * 336 + subsetGet(ep, [3, 4, 5])];
    const perm = subsetGet(ep, SLICE_EDGES) % 24;
    for (const par of [0, 1]) {
      const dec = decodeEp(urdf, perm, par);
      let moved = 0;
      for (let i = 0; i < 12; i++) if (dec[i] !== i) moved++;
      if (moved === 3) e3src.push((urdf * 24 + perm) * 2 + par);
    }
  }
  GT.c3 = goalBFS(T.urfMove, c3src);
  GT.c0 = goalBFS(T.urfMove, c0src);
  GT.e0 = goalBFS(T.urdfMove, [0]);
  GT.e3 = goalBFS(T.urdfMove, e3src);
  GT.ready = true;
}
const lbC = (urf, urdf, perm, par) => Math.max(
  GT.c3[(urf * 24 + perm) * 2 + par], GT.e0[(urdf * 24 + perm) * 2 + par]);
const lbE = (urf, urdf, perm, par) => Math.max(
  GT.c0[(urf * 24 + perm) * 2 + par], GT.e3[(urdf * 24 + perm) * 2 + par]);

// ---------------------------------------------------------------------------
// views (same geometry as solver.mjs)

const VIEW_PERM = {
  B: [11, 14, 17, 10, 13, 16, 9, 12, 15, 29, 32, 35, 28, 31, 34, 27, 30, 33, 20, 23, 26, 19, 22, 25, 18, 21, 24, 38, 41, 44, 37, 40, 43, 36, 39, 42, 2, 5, 8, 1, 4, 7, 0, 3, 6, 51, 48, 45, 52, 49, 46, 53, 50, 47],
  C: [18, 19, 20, 21, 22, 23, 24, 25, 26, 15, 12, 9, 16, 13, 10, 17, 14, 11, 27, 28, 29, 30, 31, 32, 33, 34, 35, 53, 52, 51, 50, 49, 48, 47, 46, 45, 38, 41, 44, 37, 40, 43, 36, 39, 42, 8, 7, 6, 5, 4, 3, 2, 1, 0],
};
const VIEW_MU = {
  B: [3, 4, 5, 9, 10, 11, 6, 7, 8, 12, 13, 14, 0, 1, 2, 15, 16, 17],
  C: [6, 7, 8, 3, 4, 5, 9, 10, 11, 15, 16, 17, 12, 13, 14, 0, 1, 2],
};
function viewCube(facelets, view) {
  if (view === null) return Cube.fromFacelets(facelets);
  const perm = VIEW_PERM[view];
  const turned = new Array(54);
  for (let t = 0; t < 54; t++) turned[t] = facelets[perm[t]];
  const rename = {};
  for (let g = 0; g < 6; g++) rename[turned[9 * g + 4]] = FACES[g];
  return Cube.fromFacelets(turned.map((ch) => rename[ch]).join(''));
}
const inverseMove = (m) => ((m / 3) | 0) * 3 + (2 - (m % 3));
function coordsOf(cube) {
  const frb = frToBrGet(cube);
  return {
    flip: flipGet(cube), twist: twistGet(cube), slice: (frb / 24) | 0,
    urf: urfGet(cube), frb, par: parityGet(cube),
    urul: urulGet(cube), ubdf: ubdfGet(cube),
  };
}

// ---------------------------------------------------------------------------
// the relaxed skeleton search

const R = {
  spent: 0, cap: 0, stop: false, path: new Int8Array(64),
  bestLen: Infinity, results: [], byKey: new Map(), orig: null, variant: null,
};
const keyOf = (c) => c.cp.join(',') + '|' + c.co.join(',') + '|' + c.ep.join(',') + '|' + c.eo.join(',');

function record(depth) {
  const moves = Array.from(R.path.subarray(0, depth));
  let out = moves.slice();
  const v = R.variant;
  if (v.inv) out = out.reverse().map(inverseMove);
  if (v.view) out = out.map((m) => VIEW_MU[v.view][m]);
  const residual = R.orig.clone().apply(out);
  const key = keyOf(residual);
  const prev = R.byKey.get(key);
  if (prev && prev.len <= depth) return;
  const entry = { moves: out, len: depth, key, residual };
  R.byKey.set(key, entry);
  R.results = R.results.filter((r) => r.key !== key);
  R.results.push(entry);
  if (depth < R.bestLen) R.bestLen = depth;
}

function phase2R(depth, togo, urdf, urf, perm, par, last) {
  if (++R.spent > R.cap) { R.stop = true; return; }
  const lc = lbC(urf, urdf, perm, par);
  const le = lbE(urf, urdf, perm, par);
  if (lc === 0 || le === 0) { record(depth); return; }
  if (togo === 0) return;
  if (Math.min(lc, le) > togo) return;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    R.path[depth] = m;
    phase2R(depth + 1, togo - 1, T.urdfMove[urdf * 18 + m], T.urfMove[urf * 18 + m],
      T.slicePermMove[perm * 18 + m], par ^ PARITY_FLIP[m], (m / 3) | 0);
    if (R.stop) return;
  }
}

function relaxedComplete(d1, limit, urdf, urf, frb, par) {
  const perm = frb % 24;
  const low = Math.min(lbC(urf, urdf, perm, par), lbE(urf, urdf, perm, par));
  if (d1 + low > limit || d1 + low >= R.bestLen) return;
  const last = d1 === 0 ? 6 : (R.path[d1 - 1] / 3) | 0;
  phase2R(d1, Math.min(limit, R.bestLen - 1) - d1, urdf, urf, perm, par, last);
}

function phase1R(depth, togo, flip, twist, slice, urf, frb, par, urul, ubdf, last, limit) {
  if (++R.spent > R.cap) { R.stop = true; return; }
  if (togo === 0) {
    if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN2[R.path[depth - 1]])) {
      const urdf = T.merge[urul * 336 + ubdf];
      if (urdf >= 0) relaxedComplete(depth, limit, urdf, urf, frb, par);
    }
    return;
  }
  if (dist1(flip, twist, slice) > togo) return;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    R.path[depth] = m;
    phase1R(depth + 1, togo - 1,
      T.flipMove[flip * 18 + m], T.twistMove[twist * 18 + m], T.sliceMove[slice * 18 + m],
      T.urfMove[urf * 18 + m], T.frMove[frb * 18 + m], par ^ PARITY_FLIP[m],
      T.urulMove[urul * 18 + m], T.ubdfMove[ubdf * 18 + m], (m / 3) | 0, limit);
    if (R.stop) return;
  }
}

/**
 * Search for skeletons of `orig` under a counted node cap.
 * opts: { maxLen, keep=12, d1Max=12 }. Returns { skeletons, nodes } with
 * skeletons sorted by length; each carries its residual Cube.
 */
export function skeletonSearch(orig, nodeCap, opts = {}) {
  initTables();
  initGoalTables();
  const facelets = orig.toFacelets();
  const variants = [];
  for (const view of [null, 'B', 'C']) {
    const base = viewCube(facelets, view);
    for (const inv of [false, true]) {
      variants.push({ coords: coordsOf(inv ? base.inverse() : base), view, inv });
    }
  }
  R.spent = 0;
  R.cap = nodeCap;
  R.stop = false;
  R.bestLen = (opts.maxLen ?? 21) + 1;
  R.results = [];
  R.byKey = new Map();
  R.orig = orig;
  const d1Max = opts.d1Max ?? 12;
  outer:
  for (let d1 = 0; d1 <= d1Max; d1++) {
    for (const variant of variants) {
      if (R.stop || R.spent > R.cap) break outer;
      if (d1 >= R.bestLen) continue;
      R.variant = variant;
      const c = variant.coords;
      phase1R(0, d1, c.flip, c.twist, c.slice, c.urf, c.frb, c.par, c.urul, c.ubdf, 6, R.bestLen - 1);
    }
  }
  const skeletons = R.results.slice().sort((a, b) => a.len - b.len).slice(0, opts.keep ?? 12);
  return { skeletons, nodes: R.spent };
}

// ---------------------------------------------------------------------------
// the offline library (library.txt) and the insertion optimizer

function elementKeys() {
  // The canonical enumeration the library was generated in: corner cycles
  // then edge cycles; per 3-subset both cyclic directions; orientation
  // patterns in lexicographic order with the parity sum constraint.
  const keys = [];
  const idC = [0, 1, 2, 3, 4, 5, 6, 7], idE = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) for (let k = j + 1; k < 8; k++) {
    for (const cyc of [[i, j, k], [i, k, j]]) {
      for (let x = 0; x < 3; x++) for (let y = 0; y < 3; y++) for (let z = 0; z < 3; z++) {
        if ((x + y + z) % 3 !== 0) continue;
        const cp = idC.slice();
        cp[cyc[0]] = cyc[1]; cp[cyc[1]] = cyc[2]; cp[cyc[2]] = cyc[0];
        const co = new Array(8).fill(0);
        co[cyc[0]] = x; co[cyc[1]] = y; co[cyc[2]] = z;
        keys.push(cp.join(',') + '|' + co.join(',') + '|' + idE.join(',') + '|' + new Array(12).fill(0).join(','));
      }
    }
  }
  for (let i = 0; i < 12; i++) for (let j = i + 1; j < 12; j++) for (let k = j + 1; k < 12; k++) {
    for (const cyc of [[i, j, k], [i, k, j]]) {
      for (let x = 0; x < 2; x++) for (let y = 0; y < 2; y++) for (let z = 0; z < 2; z++) {
        if ((x + y + z) % 2 !== 0) continue;
        const ep = idE.slice();
        ep[cyc[0]] = cyc[1]; ep[cyc[1]] = cyc[2]; ep[cyc[2]] = cyc[0];
        const eo = new Array(12).fill(0);
        eo[cyc[0]] = x; eo[cyc[1]] = y; eo[cyc[2]] = z;
        keys.push(idC.join(',') + '|' + new Array(8).fill(0).join(',') + '|' + ep.join(',') + '|' + eo.join(','));
      }
    }
  }
  return keys;
}

let LIB = null;
/** Decode library.txt (text) into a Map from element key to alg list. */
export function loadLibrary(text) {
  if (LIB) return LIB;
  const keys = elementKeys();
  const segments = text.split(';');
  LIB = new Map();
  for (let i = 0; i < keys.length; i++) {
    const seg = segments[i];
    if (!seg) continue;
    LIB.set(keys[i], seg.split(',').map((s) => Array.from(s, (ch) => ch.charCodeAt(0) - 97)));
  }
  return LIB;
}

/**
 * Try to beat `incumbentLen` by inserting a library alg for the skeleton's
 * residual cycle at every position. Returns the best verified move list,
 * or null when nothing beats the incumbent.
 */
export function insertOptimize(orig, skeleton, incumbentLen, lib) {
  const S = skeleton.moves;
  const rhoInv = skeleton.residual.inverse();
  let best = null;
  let bestLen = incumbentLen;
  for (let k = 0; k <= S.length; k++) {
    const Q = S.slice(k);
    const qCube = new Cube().apply(Q);
    const E = qCube.clone().multiply(rhoInv).multiply(qCube.inverse());
    const algs = lib.get(keyOf(E));
    if (!algs) continue;
    const P = S.slice(0, k);
    for (const A of algs) {
      const cand = polish([...P, ...A, ...Q]);
      if (cand.length < bestLen && orig.clone().apply(cand).isSolved()) {
        best = cand;
        bestLen = cand.length;
      }
    }
  }
  return best;
}
