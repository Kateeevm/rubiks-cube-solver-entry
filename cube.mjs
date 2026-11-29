// cube.mjs — a cubie model of the 3x3x3 cube, written for this entry.
//
// A cube state is four arrays: cp/co for the 8 corners, ep/eo for the 12 edges.
// Corner positions are numbered 0..7 for URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB;
// edge positions 0..11 for UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
// cp[i] is the cubie sitting at position i, co[i] its twist (0, 1 or 2, counted
// clockwise looking at the corner from outside, relative to its U/D facelet);
// ep/eo likewise for edges, eo a flip bit. The facelet string of cube.txt is
// the usual net order: faces U, R, F, D, L, B, nine facelets each, row by row
// as the face is seen from outside with U up (F at the bottom of U's picture,
// F at the top of D's). A move is a number 0..17: face = move / 3 in the order
// U, R, F, D, L, B, power = move % 3 (0 a clockwise quarter turn, 1 a half
// turn, 2 a counter-clockwise quarter turn) — the half-turn metric.

export const FACES = 'URFDLB';

const [URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB] = [0, 1, 2, 3, 4, 5, 6, 7];
const [UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

// The six face turns as "where each position's new cubie comes from" tables.
// A clockwise quarter turn of a face cycles its four corners and its four
// edges; the orientation deltas are the geometry of the cube (a corner that
// moves between the U/D layer and the side layer twists, an edge flips only
// on F and B quarter turns in this orientation convention).
export const FACE_TURNS = [
  // U: the U layer cycles URF->UFL->ULB->UBR (seen from above), no twists, no flips.
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R: URF->DFR->DRB->UBR cycle; the two corners arriving from the U/D faces twist.
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F: URF->UFL->DLF->DFR cycle, twists on all four, flips on its four edges.
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D: the D layer cycles DFR->DLF->DBL->DRB, no twists, no flips.
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L: UFL->ULB->DBL->DLF cycle.
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B: UBR->ULB->DBL->DRB cycle, flips on its four edges.
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

export class Cube {
  constructor(cp, co, ep, eo) {
    this.cp = cp ? cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = co ? co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = ep ? ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = eo ? eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }

  clone() {
    return new Cube(this.cp, this.co, this.ep, this.eo);
  }

  /** this := this followed by `m` (any cube state), corners only. */
  multiplyCorners(m) {
    const { cp, co } = this;
    const ncp = new Array(8);
    const nco = new Array(8);
    for (let i = 0; i < 8; i++) {
      const from = m.cp[i];
      ncp[i] = cp[from];
      nco[i] = (co[from] + m.co[i]) % 3;
    }
    this.cp = ncp;
    this.co = nco;
    return this;
  }

  /** this := this followed by `m`, edges only. */
  multiplyEdges(m) {
    const { ep, eo } = this;
    const nep = new Array(12);
    const neo = new Array(12);
    for (let i = 0; i < 12; i++) {
      const from = m.ep[i];
      nep[i] = ep[from];
      neo[i] = (eo[from] + m.eo[i]) % 2;
    }
    this.ep = nep;
    this.eo = neo;
    return this;
  }

  multiply(m) {
    return this.multiplyCorners(m).multiplyEdges(m);
  }

  /** Apply move number `mv` (face * 3 + power). */
  turn(mv) {
    const face = FACE_TURNS[(mv / 3) | 0];
    const times = (mv % 3) + 1;
    for (let k = 0; k < times; k++) this.multiply(face);
    return this;
  }

  apply(moves) {
    for (const mv of moves) this.turn(mv);
    return this;
  }

  /** The inverse state: applying it after this cube solves the cube. */
  inverse() {
    const inv = new Cube();
    for (let i = 0; i < 8; i++) {
      inv.cp[this.cp[i]] = i;
      inv.co[this.cp[i]] = (3 - this.co[i]) % 3;
    }
    for (let i = 0; i < 12; i++) {
      inv.ep[this.ep[i]] = i;
      inv.eo[this.ep[i]] = this.eo[i];
    }
    return inv;
  }

  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }

  toFacelets() {
    const out = new Array(54);
    for (let f = 0; f < 6; f++) out[9 * f + 4] = FACES[f];
    for (let i = 0; i < 8; i++) {
      const cubie = CORNER_COLOR[this.cp[i]];
      for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = cubie[n];
    }
    for (let i = 0; i < 12; i++) {
      const cubie = EDGE_COLOR[this.ep[i]];
      for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = cubie[n];
    }
    return out.join('');
  }

  /** Parse a facelet string, or return null when it names no reachable cube. */
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let f = 0; f < 6; f++) if (s[9 * f + 4] !== FACES[f]) return null;
    const cube = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      // The corner's orientation is where its U- or D-coloured facelet sits.
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const first = s[CORNER_FACELET[i][ori]];
      const second = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const third = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((name) => name[0] === first && name[1] === second && name[2] === third);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      cube.cp[i] = j;
      cube.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]];
      const b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((name) => name[0] === a && name[1] === b);
      let ori = 0;
      if (j < 0) {
        j = EDGE_COLOR.findIndex((name) => name[0] === b && name[1] === a);
        ori = 1;
      }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      cube.ep[i] = j;
      cube.eo[i] = ori;
    }
    return cube.toFacelets() === s ? cube : null;
  }
}

// Facelet indices of each corner position, in the order (U/D facelet, then the
// two side facelets in the order the corner's colour name lists them).
const at = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [at('U', 9), at('R', 1), at('F', 3)], [at('U', 7), at('F', 1), at('L', 3)],
  [at('U', 1), at('L', 1), at('B', 3)], [at('U', 3), at('B', 1), at('R', 3)],
  [at('D', 3), at('F', 9), at('R', 7)], [at('D', 1), at('L', 9), at('F', 7)],
  [at('D', 7), at('B', 9), at('L', 7)], [at('D', 9), at('R', 9), at('B', 7)],
];
const EDGE_FACELET = [
  [at('U', 6), at('R', 2)], [at('U', 8), at('F', 2)], [at('U', 4), at('L', 2)], [at('U', 2), at('B', 2)],
  [at('D', 6), at('R', 8)], [at('D', 2), at('F', 8)], [at('D', 4), at('L', 8)], [at('D', 8), at('B', 8)],
  [at('F', 6), at('R', 4)], [at('F', 4), at('L', 6)], [at('B', 6), at('L', 4)], [at('B', 4), at('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** The printed name of a move number: U, U2, U', R, ... */
export const moveName = (mv) => FACES[(mv / 3) | 0] + ['', '2', "'"][mv % 3];

/** Parse a whitespace-separated move string into move numbers, or null. */
export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

/** Merge adjacent same-face moves (and drop cancellations) until stable. */
export function polish(moves) {
  const turns = moves.map((mv) => [(mv / 3) | 0, (mv % 3) + 1]); // face, quarter turns 1..3
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i + 1 < turns.length; i++) {
      if (turns[i][0] !== turns[i + 1][0]) continue;
      const sum = (turns[i][1] + turns[i + 1][1]) % 4;
      if (sum === 0) turns.splice(i, 2);
      else turns.splice(i, 2, [turns[i][0], sum]);
      changed = true;
      break;
    }
  }
  return turns.map(([face, q]) => face * 3 + (q - 1));
}
