// solver.mjs — a two-phase solver for the 3x3x3 cube (Kociemba's algorithm),
// written for this entry. Phase 1 brings the cube into the subgroup
// <U, D, R2, F2, L2, B2> (edge flip 0, corner twist 0, the four slice edges in
// the slice), phase 2 finishes it inside that subgroup. The search is driven
// by counted nodes, never by the clock, so a run is byte-for-byte repeatable.
//
// On top of the plain algorithm this solver:
//   - looks at every cube from six views (three choices of which face pair is
//     U/D, times the cube and its inverse), because the phase split depends on
//     the U/D axis;
//   - takes a quick first solution per view as an incumbent, then runs a
//     length-targeted search (total L = incumbent-1, -2, ...) that enumerates
//     phase-1 prefixes and completes each with an exact phase-2 search
//     whenever the phase-2 lower bound fits L;
//   - spends one deterministic node budget per cube across all views.

import { Cube, FACES, FACE_TURNS } from './cube.mjs';

// ---------------------------------------------------------------------------
// small combinatorics

const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    CNK[n].push(k === 0 ? 1 : n === 0 ? 0 : k > n ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k]);
  }
}
const cnk = (n, k) => (k < 0 || k > n || n < 0 ? 0 : CNK[n][k]);
const FACT = [1, 1, 2, 6, 24, 120, 720];

// A subset-permutation coordinate: the tracked cubies (sorted ids) inside a
// permutation array. The value is (combination of the positions they occupy)
// * k! + (Lehmer code of their order along those positions).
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

// ---------------------------------------------------------------------------
// coordinates

const twistGet = (cube) => {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + cube.co[i];
  return v;
};
const twistSet = (cube, v) => {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    cube.co[i] = v % 3;
    parity += cube.co[i];
    v = (v / 3) | 0;
  }
  cube.co[7] = (3 - (parity % 3)) % 3;
};
const flipGet = (cube) => {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + cube.eo[i];
  return v;
};
const flipSet = (cube, v) => {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    cube.eo[i] = v % 2;
    parity += cube.eo[i];
    v = (v / 2) | 0;
  }
  cube.eo[11] = (2 - (parity % 2)) % 2;
};

const SLICE_EDGES = [8, 9, 10, 11];
const UD_CORNERS = [0, 1, 2, 3, 4, 5];
const UD_EDGES = [0, 1, 2, 3, 4, 5];
const frToBrGet = (cube) => subsetGet(cube.ep, SLICE_EDGES);
const frToBrSet = (cube, v) => subsetSet(cube.ep, SLICE_EDGES, v);
const urfToDlfGet = (cube) => subsetGet(cube.cp, UD_CORNERS);
const urfToDlfSet = (cube, v) => subsetSet(cube.cp, UD_CORNERS, v);
const urToDfGet = (cube) => subsetGet(cube.ep, UD_EDGES);
const urToDfSet = (cube, v) => subsetSet(cube.ep, UD_EDGES, v);
const urToUlGet = (cube) => subsetGet(cube.ep, [0, 1, 2]);
const urToUlSet = (cube, v) => subsetSet(cube.ep, [0, 1, 2], v);
const ubToDfGet = (cube) => subsetGet(cube.ep, [3, 4, 5]);
const ubToDfSet = (cube, v) => subsetSet(cube.ep, [3, 4, 5], v);

const parityGet = (cube) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) s++;
  return s % 2;
};

// Sizes.
const N_TWIST = 2187, N_FLIP = 2048, N_FR = 11880, N_SLICE = 495;
const N_URF = 20160, N_URDF = 20160, N_URUL = 1320, N_UBDF = 1320;
/** The slice combination of a phase-1 goal state (slice edges at 8..11). */
const SLICE_GOAL = 494;
/** The full FRtoBR coordinate of a phase-1 goal state with slice order 0. */
const FR_GOAL_BASE = SLICE_GOAL * 24;

// Phase 2's ten moves and the parity flip of each of the 18 moves.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN2 = new Uint8Array(18);
for (const m of MOVES2) IN2[m] = 1;
const PARITY_FLIP = Array.from({ length: 18 }, (_, m) => (m % 3 === 1 ? 0 : 1));

// Successor moves after a move of face `last` (6 = start): never the same face
// twice, and opposite faces only in one order, so each sequence is counted once.
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const a = [];
  const b = [];
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (last !== 6 && (f === last || f === last - 3)) continue;
    a.push(m);
    if (IN2[m]) b.push(m);
  }
  NEXT1.push(Int8Array.from(a));
  NEXT2.push(Int8Array.from(b));
}

// ---------------------------------------------------------------------------
// tables

const T = { ready: false };

function moveTable(size, setFn, getFn, part) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  const apply = part === 'corner' ? 'multiplyCorners' : 'multiplyEdges';
  for (let v = 0; v < size; v++) {
    setFn(cube, v);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        cube[apply](FACE_TURNS[f]);
        table[v * 18 + f * 3 + p] = getFn(cube);
      }
      cube[apply](FACE_TURNS[f]);
    }
  }
  return table;
}

function pruningTable(size, start, step) {
  const table = new Uint8Array(size).fill(255);
  table[start] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const d = table[cur] + 1;
    step(cur, (nxt) => {
      if (table[nxt] === 255) {
        table[nxt] = d;
        queue[tail++] = nxt;
      }
    });
  }
  return table;
}

export function initTables() {
  if (T.ready) return;
  T.twistMove = moveTable(N_TWIST, twistSet, twistGet, 'corner');
  T.flipMove = moveTable(N_FLIP, flipSet, flipGet, 'edge');
  T.frMove = moveTable(N_FR, frToBrSet, frToBrGet, 'edge');
  T.urfMove = moveTable(N_URF, urfToDlfSet, urfToDlfGet, 'corner');
  T.urdfMove = moveTable(N_URDF, urToDfSet, urToDfGet, 'edge');
  T.urulMove = moveTable(N_URUL, urToUlSet, urToUlGet, 'edge');
  T.ubdfMove = moveTable(N_UBDF, ubToDfSet, ubToDfGet, 'edge');

  // The slice (positions of the slice edges) after a move depends only on the
  // slice before it; read it off a representative state with slice order 0.
  T.sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) T.sliceMove[s * 18 + m] = (T.frMove[(s * 24) * 18 + m] / 24) | 0;
  }
  // The slice order (permutation of the slice edges) inside phase 2, where the
  // slice combination stays at the goal value.
  T.slicePermMove = new Int32Array(24 * 18);
  for (let b = 0; b < 24; b++) {
    for (let m = 0; m < 18; m++) T.slicePermMove[b * 18 + m] = T.frMove[(FR_GOAL_BASE + b) * 18 + m] % 24;
  }

  // Merge the two half-coordinates of phase 2's edge coordinate.
  T.merge = new Int32Array(336 * 336).fill(-1);
  {
    const a = new Cube();
    const b = new Cube();
    for (let x = 0; x < 336; x++) {
      for (let y = 0; y < 336; y++) {
        urToUlSet(a, x);
        ubToDfSet(b, y);
        let ok = true;
        for (let i = 0; i < 8 && ok; i++) {
          if (a.ep[i] !== -1) {
            if (b.ep[i] !== -1 && b.ep[i] !== a.ep[i]) ok = false;
            else b.ep[i] = a.ep[i];
          }
        }
        if (ok) {
          const seen = new Set();
          for (let i = 0; i < 8; i++) {
            if (b.ep[i] === -1) continue;
            if (seen.has(b.ep[i])) { ok = false; break; }
            seen.add(b.ep[i]);
          }
        }
        T.merge[x * 336 + y] = ok ? urToDfGet(b) : -1;
      }
    }
  }

  T.pruneTwist = pruningTable(N_TWIST * N_SLICE, SLICE_GOAL, (cur, emit) => {
    const slice = cur % N_SLICE;
    const twist = (cur / N_SLICE) | 0;
    for (let m = 0; m < 18; m++) emit(T.twistMove[twist * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m]);
  });
  T.pruneFlip = pruningTable(N_FLIP * N_SLICE, SLICE_GOAL, (cur, emit) => {
    const slice = cur % N_SLICE;
    const flip = (cur / N_SLICE) | 0;
    for (let m = 0; m < 18; m++) emit(T.flipMove[flip * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m]);
  });
  const step2 = (coordMove) => (cur, emit) => {
    const par = cur % 2;
    const perm = ((cur / 2) | 0) % 24;
    const coord = (cur / 48) | 0;
    for (const m of MOVES2) {
      emit(((coordMove[coord * 18 + m] * 24 + T.slicePermMove[perm * 18 + m]) * 2) + (par ^ PARITY_FLIP[m]));
    }
  };
  // The (twist x flip) projection: 4.48M states, BFS from solved. Its distance
  // is independent information from the two slice tables (which each see only
  // one orientation coordinate), so the max of the three prunes phase 1 harder.
  {
    const size = N_TWIST * N_FLIP;
    const table = new Uint8Array(size).fill(255);
    table[0] = 0;
    const queue = new Int32Array(size);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const cur = queue[head++];
      const tw = (cur / N_FLIP) | 0;
      const fl = cur % N_FLIP;
      const d = table[cur] + 1;
      const twRow = tw * 18, flRow = fl * 18;
      for (let m = 0; m < 18; m++) {
        const nxt = T.twistMove[twRow + m] * N_FLIP + T.flipMove[flRow + m];
        if (table[nxt] === 255) { table[nxt] = d; queue[tail++] = nxt; }
      }
    }
    T.pruneTwistFlip = table;
  }
  T.pruneUrf = pruningTable(N_URF * 24 * 2, 0, step2(T.urfMove));
  T.pruneUrdf = pruningTable(N_URDF * 24 * 2, 0, step2(T.urdfMove));
  T.ready = true;
}

// ---------------------------------------------------------------------------
// views: the same cube with another face pair playing the U/D role.
//
// A view physically rotates the cube and renames the colours so the centres
// are home again; PERM[t] is the facelet that lands on facelet t, MU[m] is the
// original-frame move that a view-frame move m names. Derived from the cube's
// geometry (3D facelet coordinates) and verified against the checker: solving
// the rotated cube and mapping its moves back solves the original.
//   B: the R/L pair becomes U/D (a quarter turn about the F-B axis).
//   C: the F/B pair becomes U/D (a quarter turn about the R-L axis).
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

// ---------------------------------------------------------------------------
// the search

const S = {
  spent: 0,
  cap: 0,
  stop: false,
  first: false,
  best: null,
  bestLen: Infinity,
  path: new Int8Array(64),
};
/** Dev measurement hook: nodes spent by the most recent solveCube call. */
export const stats = S;

/** The generated table set, shared with the insertion stage (insert.mjs),
 *  which prunes its relaxed phase 2 with the same projections. */
export const tables = T;

const dist1 = (flip, twist, slice) =>
  Math.max(T.pruneFlip[flip * N_SLICE + slice], T.pruneTwist[twist * N_SLICE + slice],
    T.pruneTwistFlip[twist * N_FLIP + flip]);
const dist2 = (urdf, urf, perm, par) =>
  Math.max(T.pruneUrdf[(urdf * 24 + perm) * 2 + par], T.pruneUrf[(urf * 24 + perm) * 2 + par]);

function phase2(depth, togo, urdf, urf, perm, par, last) {
  if (++S.spent > S.cap) {
    S.stop = true;
    return false;
  }
  if (togo === 0) return dist2(urdf, urf, perm, par) === 0;
  if (dist2(urdf, urf, perm, par) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    S.path[depth] = m;
    if (phase2(depth + 1, togo - 1, T.urdfMove[urdf * 18 + m], T.urfMove[urf * 18 + m],
      T.slicePermMove[perm * 18 + m], par ^ PARITY_FLIP[m], (m / 3) | 0)) return true;
    if (S.stop) return false;
  }
  return false;
}

/** Try to complete the phase-1 prefix of length d1 within `limit` total moves. */
function complete(d1, limit, urdf, urf, frb, par) {
  const perm = frb % 24;
  const low = dist2(urdf, urf, perm, par);
  for (let d2 = low; d1 + d2 <= limit && d1 + d2 < S.bestLen; d2++) {
    const last = d1 === 0 ? 6 : (S.path[d1 - 1] / 3) | 0;
    if (phase2(d1, d2, urdf, urf, perm, par, last)) {
      S.best = Array.from(S.path.subarray(0, d1 + d2));
      S.bestLen = d1 + d2;
      if (S.first) S.stop = true;
      return;
    }
    if (S.stop) return;
  }
}

function phase1(depth, togo, flip, twist, slice, urf, frb, par, urul, ubdf, last, limit) {
  if (++S.spent > S.cap) {
    S.stop = true;
    return;
  }
  if (togo === 0) {
    if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN2[S.path[depth - 1]])) {
      const urdf = T.merge[urul * 336 + ubdf];
      if (urdf >= 0) complete(depth, limit, urdf, urf, frb, par);
    }
    return;
  }
  if (dist1(flip, twist, slice) > togo) return;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    S.path[depth] = m;
    phase1(depth + 1, togo - 1,
      T.flipMove[flip * 18 + m], T.twistMove[twist * 18 + m], T.sliceMove[slice * 18 + m],
      T.urfMove[urf * 18 + m], T.frMove[frb * 18 + m], par ^ PARITY_FLIP[m],
      T.urulMove[urul * 18 + m], T.ubdfMove[ubdf * 18 + m], (m / 3) | 0, limit);
    if (S.stop) return;
  }
}

/** One search over one view of the cube, along the given phase-1 depths. */
function searchView(coords, d1Order, limit) {
  for (const d1 of d1Order) {
    if (S.stop || d1 >= S.bestLen) continue;
    phase1(0, d1, coords.flip, coords.twist, coords.slice, coords.urf, coords.frb,
      coords.par, coords.urul, coords.ubdf, 6, limit);
    if (S.stop) return;
  }
}

/** Run searchView with a temporary node allowance (the global cap still binds). */
function searchWithAllowance(variant, d1Order, limit, allowance) {
  const realCap = S.cap;
  S.cap = Math.min(realCap, S.spent + allowance);
  S.stop = false;
  searchView(variant.coords, d1Order, limit);
  S.cap = realCap;
}

function coordsOf(cube) {
  const frb = frToBrGet(cube);
  return {
    flip: flipGet(cube),
    twist: twistGet(cube),
    slice: (frb / 24) | 0,
    urf: urfToDlfGet(cube),
    frb,
    par: parityGet(cube),
    urul: urToUlGet(cube),
    ubdf: ubToDfGet(cube),
  };
}

const inverseMove = (m) => ((m / 3) | 0) * 3 + (2 - (m % 3));

/**
 * A resumable search over one cube. beginCube() runs pass 1 (a first
 * solution per view) and prepares the improvement enumeration as a grid of
 * (d1 level x view) cells; grantCube() spends up to a node grant continuing
 * that enumeration in round-robin order, skipping cells already completed.
 * Skipping a completed cell is sound: it was enumerated while complete()
 * tested against an incumbent at least as long as the current one, so any
 * completion shorter than the current incumbent would already have been
 * found. All budgets are counted nodes; nothing reads the clock.
 */
export function beginCube(orig, opts = {}) {
  const pass1Allowance = opts.pass1Allowance ?? 400000;
  initTables();
  const facelets = orig.toFacelets();
  const variants = [];
  for (const view of [null, 'B', 'C']) {
    const base = viewCube(facelets, view);
    for (const inv of [false, true]) {
      variants.push({ coords: coordsOf(inv ? base.inverse() : base), view, inv });
    }
  }
  const st = {
    orig, variants, opts,
    incumbent: { moves: null, variant: null, len: Infinity },
    order: [],
    cells: new Uint8Array(15 * 6),
    maxLevel: opts.d1Max ?? 12,
    spent: 0,
    pass1Done: false,
    exhausted: false,
  };
  const mapBack = (moves, variant) => {
    let out = moves.slice();
    if (variant.inv) out = out.reverse().map(inverseMove);
    if (variant.view) out = out.map((m) => VIEW_MU[variant.view][m]);
    return out;
  };
  st.mapBack = mapBack;
  st.verified = (moves) => orig.clone().apply(moves).isSolved();

  // Pass 1: a first solution per view, each with a small node allowance.
  const ascending = Array.from({ length: 23 }, (_, i) => i);
  const perView = [];
  S.spent = 0;
  S.cap = pass1Allowance * 6 + 2000000;
  S.stop = false;
  S.first = true;
  for (const variant of variants) {
    if (S.spent >= S.cap) break;
    S.best = null;
    S.bestLen = Infinity;
    searchWithAllowance(variant, ascending, 22, pass1Allowance);
    if (S.best !== null && st.verified(mapBack(S.best, variant))) {
      perView.push({ variant, len: S.bestLen });
      if (S.bestLen < st.incumbent.len) {
        st.incumbent = { moves: S.best, variant, len: S.bestLen };
      }
    }
  }
  if (st.incumbent.moves === null) {
    S.first = true;
    S.stop = false;
    S.best = null;
    S.bestLen = Infinity;
    S.curView = 0;
    searchView(variants[0].coords, ascending, 22);
    if (S.best !== null && st.verified(mapBack(S.best, variants[0]))) {
      st.incumbent = { moves: S.best, variant: variants[0], len: S.bestLen };
    }
  }
  if (st.incumbent.moves === null) throw new Error('no solution found within the node budget');
  st.spent = S.spent;
  st.pass1Done = true;
  const order = perView.slice().sort((a, b) => a.len - b.len).map((p) => p.variant);
  for (const variant of variants) if (!order.includes(variant)) order.push(variant);
  st.order = order;
  return st;
}

/** Spend up to `grant` more counted nodes improving st's incumbent. */
export function grantCube(st, grant) {
  if (st.exhausted) return st;
  S.spent = 0;
  S.cap = grant;
  S.stop = false;
  S.first = false;
  S.best = st.incumbent.moves;
  S.bestLen = st.incumbent.len;
  const nV = st.order.length;
  let allDone = true;
  outer:
  for (let d1 = 0; d1 <= st.maxLevel; d1++) {
    for (let vi = 0; vi < nV; vi++) {
      const cell = d1 * nV + vi;
      if (st.cells[cell]) continue;
      if (d1 >= S.bestLen) { st.cells[cell] = 1; continue; }
      if (S.spent >= S.cap) { allDone = false; break outer; }
      const variant = st.order[vi];
      const beforeLen = S.bestLen;
      const savedMoves = S.best;
      S.stop = false;
      searchView(variant.coords, [d1], 22);
      if (S.stop && S.spent >= S.cap) { allDone = false; break outer; }
      st.cells[cell] = 1;
      if (S.bestLen < beforeLen) {
        if (st.verified(st.mapBack(S.best, variant))) {
          st.incumbent = { moves: S.best, variant, len: S.bestLen };
        } else {
          S.best = savedMoves;
          S.bestLen = beforeLen;
        }
      }
    }
  }
  if (allDone) {
    // Confirm no cell at an active level is left (the loop may have exited
    // via the d1/bestLen skip path only).
    for (let c = 0; c <= st.maxLevel * nV + (nV - 1); c++) if (!st.cells[c]) { allDone = false; break; }
  }
  st.exhausted = allDone;
  st.spent += S.spent;
  return st;
}

/** The incumbent solution, in the original frame, verified. */
export function cubeResult(st) {
  const out = st.mapBack(st.incumbent.moves, st.incumbent.variant);
  if (!st.verified(out)) throw new Error('internal: mapped solution does not solve the cube');
  return out;
}

/**
 * Solve one cube (a Cube in the original frame) within `nodeCap` counted
 * search nodes, shared across every view and pass. Returns the move list in
 * the original frame, verified against the cube itself.
 */
export function solveCube(orig, nodeCap, opts = {}) {
  const st = beginCube(orig, opts);
  grantCube(st, Math.max(0, nodeCap - st.spent));
  S.spent = st.spent;
  return cubeResult(st);
}
