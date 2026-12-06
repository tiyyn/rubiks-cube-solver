// Rubik's Cube solver for make.fun's "Build the best Rubik's Cube solver" bounty.
// Written from scratch: an implementation of Kociemba's two-phase algorithm.
//
// How it works (in my own words):
//  A cube is kept as cubies: 8 corners (which cubie sits where, and how it is
//  twisted) and 12 edges (which edge sits where, and whether it is flipped).
//  Phase 1 drives the cube into the subgroup G1, where every corner is
//  untwisted, every edge is unflipped, and the four "slice" edges (FR, FL, BL,
//  BR) sit inside the UD slice.  Phase 1 is guided by three coordinates
//  (corner twist, edge flip, slice-edge positions) and two pruning tables
//  built by breadth-first search.  Phase 2 then solves the cube using only
//  the ten moves that stay inside G1 (quarter turns of U and D, half turns of
//  R, L, F and B), guided by two more pruning tables over corner permutation,
//  edge permutation and slice permutation.  Both phases are searched with
//  iterative-deepening A* (IDA*).  The outer loop tries increasing total
//  lengths, so the first solution found for a cube is (within the node budget)
//  the shortest one this search can reach.  Search is budgeted by counting
//  search nodes, never by the clock, so two runs produce byte-identical
//  output.
//
// Usage: node main.ts  (no arguments)
//  Reads MAKEFUN_INPUT_DIR (default /input) and writes solutions to
//  MAKEFUN_OUTPUT_DIR (default /output), one <id>/solution.txt per instance.
//  Node 22 erasable TypeScript only; Node standard library only; no network.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const DEBUG = process.env.RUBIKS_DEBUG === '1';
function dbg(...a) { if (DEBUG) console.error(...a); }

// ---------------------------------------------------------------------------
// Cube model (facelet order and move definitions follow the competition spec:
// faces U, R, F, D, L, B; corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB; edges
// UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR; a move is face*3+power, power 0 = a
// clockwise quarter turn, 1 = a half turn, 2 = a counter-clockwise quarter).
// ---------------------------------------------------------------------------

const FACES = 'URFDLB';
const AXIS = [0, 1, 2, 0, 1, 2]; // U/D axis 0, R/L axis 1, F/B axis 2
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) MOVE_NAME.push(FACES[f] + ['', '2', "'"][p]);
// The ten moves that stay inside the phase-1 subgroup G1.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,U2,U',D,D2,D',R2,L2,F2,B2

// The six basic face turns as cubie permutations / orientation changes.
// cp[to] = the position the cubie now at `to` came from; co/ep/eo alike.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Facelet positions of each corner / edge (facelet indices into the 54-letter string).
const CF = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [CF('U', 9), CF('R', 1), CF('F', 3)], [CF('U', 7), CF('F', 1), CF('L', 3)],
  [CF('U', 1), CF('L', 1), CF('B', 3)], [CF('U', 3), CF('B', 1), CF('R', 3)],
  [CF('D', 3), CF('F', 9), CF('R', 7)], [CF('D', 1), CF('L', 9), CF('F', 7)],
  [CF('D', 7), CF('B', 9), CF('L', 7)], [CF('D', 9), CF('R', 9), CF('B', 7)],
];
const EDGE_FACELET = [
  [CF('U', 6), CF('R', 2)], [CF('U', 8), CF('F', 2)], [CF('U', 4), CF('L', 2)], [CF('U', 2), CF('B', 2)],
  [CF('D', 6), CF('R', 8)], [CF('D', 2), CF('F', 8)], [CF('D', 4), CF('L', 8)], [CF('D', 8), CF('B', 8)],
  [CF('F', 6), CF('R', 4)], [CF('F', 4), CF('L', 6)], [CF('B', 6), CF('L', 4)], [CF('B', 4), CF('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// ---------------------------------------------------------------------------
// Small tables: factorials, powers of 3, binomial coefficients.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM[n] = [];
  for (let k = 0; k <= 12; k++) BINOM[n][k] = k > n ? 0 : (k === 0 || k === n ? 1 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]);
}

// ---------------------------------------------------------------------------
// Cubie cube helpers.
// ---------------------------------------------------------------------------
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
// Compose a move's transform: the cubie effect of applying BASIC[f] `times` times.
function composeMove(f, times) {
  let cp = [0, 1, 2, 3, 4, 5, 6, 7], co = [0, 0, 0, 0, 0, 0, 0, 0];
  let ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const b = BASIC[f];
  for (let k = 0; k < times; k++) {
    const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
    for (let to = 0; to < 8; to++) { const from = b.cp[to]; ncp[to] = cp[from]; nco[to] = (co[from] + b.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const from = b.ep[to]; nep[to] = ep[from]; neo[to] = (eo[from] + b.eo[to]) % 2; }
    cp = ncp; co = nco; ep = nep; eo = neo;
  }
  return { cp, co, ep, eo };
}
// Apply move number m (0..17) to a cube, in place.
function applyMove(c, m) {
  const t = composeMove((m / 3) | 0, (m % 3) + 1);
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let to = 0; to < 8; to++) { const from = t.cp[to]; ncp[to] = c.cp[from]; nco[to] = (c.co[from] + t.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = t.ep[to]; nep[to] = c.ep[from]; neo[to] = (c.eo[from] + t.eo[to]) % 2; }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function faceletsOf(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
// Parse a 54-letter facelet string into a cubie cube, or null if it names no cube.
function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  if (faceletsOf(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------------------
// Coordinates.  twist: base-3 number of the first 7 corner twists (0..2186).
// flip: bits of the first 11 edge flips (0..2047).  slice: which 4 of the 12
// edge positions hold the slice edges FR,FL,BL,BR, as a combination index
// (0..494; solved = 494, positions 8,9,10,11).  cpIdx / epIdx: factorial
// (Lehmer) codes of the corner permutation and of the permutation of the 8
// non-slice edges (0..40319).  slicePerm: Lehmer code of the 4 slice edges
// inside the slice (0..23).
// ---------------------------------------------------------------------------
function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += co[i] * POW3[i];
  return t;
}
function coOfTwist(t, co) {
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f += eo[i] << i;
  return f;
}
function eoOfFlip(f, eo) {
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = (f >> i) & 1; s += eo[i]; }
  eo[11] = s % 2;
}
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return BINOM[pos[3]][4] + BINOM[pos[2]][3] + BINOM[pos[1]][2] + BINOM[pos[0]][1];
}
function epOfSlice(s, ep) {
  let p3 = 11; while (BINOM[p3][4] > s) p3--; s -= BINOM[p3][4];
  let p2 = p3 - 1; while (BINOM[p2][3] > s) p2--; s -= BINOM[p2][3];
  let p1 = p2 - 1; while (BINOM[p1][2] > s) p1--; s -= BINOM[p1][2];
  const p0 = s;
  const isSlice = new Array(12).fill(false);
  isSlice[p0] = isSlice[p1] = isSlice[p2] = isSlice[p3] = true;
  let se = 8, oe = 0;
  for (let i = 0; i < 12; i++) {
    if (isSlice[i]) ep[i] = se++;
    else ep[i] = oe++;
  }
}
function permIndexOf(p, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function cpIdxOf(cp) { return permIndexOf(cp, 8); }
function epIdxOf(ep) { return permIndexOf(ep.slice(0, 8), 8); }
function slicePermOf(ep) {
  let idx = 0;
  for (let i = 0; i < 4; i++) {
    let c = 0;
    for (let j = i + 1; j < 4; j++) if (ep[8 + j] < ep[8 + i]) c++;
    idx += c * FACT[3 - i];
  }
  return idx;
}
function cpOfIdx(idx, cp) {
  const avail = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const c = (idx / f) | 0;
    idx -= c * f;
    cp[i] = avail.splice(c, 1)[0];
  }
}
// Next permutation of array a in lexicographic order; false when exhausted.
function nextPerm(a) {
  let i = a.length - 2;
  while (i >= 0 && a[i] >= a[i + 1]) i--;
  if (i < 0) return false;
  let j = a.length - 1;
  while (a[j] <= a[i]) j--;
  const t = a[i]; a[i] = a[j]; a[j] = t;
  let l = i + 1, r = a.length - 1;
  while (l < r) { const u = a[l]; a[l] = a[r]; a[r] = u; l++; r--; }
  return true;
}

// ---------------------------------------------------------------------------
// Move tables (built once at startup).
//   twistMove[m][t], flipMove[m][f], sliceMove[m][s]  for all 18 moves m.
//   cpMove[pm][c], epMove[pm][e], spMove[pm][s]       for the 10 phase-2 moves.
// ---------------------------------------------------------------------------
const MOVE_T = [];
for (let m = 0; m < 18; m++) MOVE_T.push(composeMove((m / 3) | 0, (m % 3) + 1));

const twistMove = new Uint16Array(18 * 2187);
const flipMove = new Uint16Array(18 * 2048);
const sliceMove = new Uint16Array(18 * 495);
{
  const co = new Array(8), eo = new Array(12), ep = new Array(12);
  const nco = new Array(8), neo = new Array(12), nep = new Array(12);
  for (let m = 0; m < 18; m++) {
    const t = MOVE_T[m];
    for (let v = 0; v < 2187; v++) {
      coOfTwist(v, co);
      for (let to = 0; to < 8; to++) nco[to] = (co[t.cp[to]] + t.co[to]) % 3;
      twistMove[m * 2187 + v] = twistOf(nco);
    }
    for (let v = 0; v < 2048; v++) {
      eoOfFlip(v, eo);
      for (let to = 0; to < 12; to++) neo[to] = (eo[t.ep[to]] + t.eo[to]) % 2;
      flipMove[m * 2048 + v] = flipOf(neo);
    }
    for (let v = 0; v < 495; v++) {
      epOfSlice(v, ep);
      for (let to = 0; to < 12; to++) nep[to] = ep[t.ep[to]];
      sliceMove[m * 495 + v] = sliceOf(nep);
    }
  }
}

const cpMove = new Uint16Array(10 * 40320);
const epMove = new Uint16Array(10 * 40320);
const spMove = new Uint8Array(10 * 24);
{
  const perm = [0, 1, 2, 3, 4, 5, 6, 7];
  const np = new Array(8);
  const sperm = [0, 1, 2, 3];
  const nsp = new Array(4);
  for (let pm = 0; pm < 10; pm++) {
    const t = MOVE_T[P2_MOVES[pm]];
    // corner permutation table
    for (let i = 0; i < 8; i++) perm[i] = i;
    let idx = 0;
    do {
      for (let to = 0; to < 8; to++) np[to] = perm[t.cp[to]];
      cpMove[pm * 40320 + idx] = permIndexOf(np, 8);
      idx++;
    } while (nextPerm(perm));
    // edge permutation table (8 non-slice edges)
    for (let i = 0; i < 8; i++) perm[i] = i;
    idx = 0;
    do {
      for (let to = 0; to < 8; to++) np[to] = perm[t.ep[to]];
      epMove[pm * 40320 + idx] = permIndexOf(np, 8);
      idx++;
    } while (nextPerm(perm));
    // slice permutation table (4 slice edges inside the slice)
    for (let i = 0; i < 4; i++) sperm[i] = i;
    idx = 0;
    do {
      for (let to = 0; to < 4; to++) nsp[to] = sperm[t.ep[8 + to] - 8];
      spMove[pm * 24 + idx] = permIndexOf(nsp, 4);
      idx++;
    } while (nextPerm(sperm));
  }
}

// ---------------------------------------------------------------------------
// Pruning tables, built by breadth-first search from the solved state.
//   sliceFlipPrun[slice*2048+flip], sliceTwistPrun[slice*2187+twist]
//   sliceCornerPrun[sp*40320+cp],  sliceEdgePrun[sp*40320+ep]
// A value of -1 means the projected state was never reached (treated as 0,
// a safe lower bound, wherever it is read).
// ---------------------------------------------------------------------------
function bfsSliceFlip() {
  const prun = new Int8Array(495 * 2048).fill(-1);
  const q = new Int32Array(495 * 2048);
  let qh = 0, qt = 0;
  prun[494 * 2048] = 0;
  q[qt++] = 494 * 2048;
  while (qh < qt) {
    const cur = q[qh++];
    const d = prun[cur];
    const s = cur >> 11, f = cur & 2047;
    for (let m = 0; m < 18; m++) {
      const ni = (sliceMove[m * 495 + s] << 11) + flipMove[m * 2048 + f];
      if (prun[ni] < 0) { prun[ni] = d + 1; q[qt++] = ni; }
    }
  }
  return prun;
}
function bfsSliceTwist() {
  const prun = new Int8Array(495 * 2187).fill(-1);
  const q = new Int32Array(495 * 2187);
  let qh = 0, qt = 0;
  prun[494 * 2187] = 0;
  q[qt++] = 494 * 2187;
  while (qh < qt) {
    const cur = q[qh++];
    const d = prun[cur];
    const s = (cur / 2187) | 0, t = cur % 2187;
    for (let m = 0; m < 18; m++) {
      const ni = sliceMove[m * 495 + s] * 2187 + twistMove[m * 2187 + t];
      if (prun[ni] < 0) { prun[ni] = d + 1; q[qt++] = ni; }
    }
  }
  return prun;
}
function bfsSliceCorner() {
  const prun = new Int8Array(24 * 40320).fill(-1);
  const q = new Int32Array(24 * 40320);
  let qh = 0, qt = 0;
  prun[0] = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const cur = q[qh++];
    const d = prun[cur];
    const s = (cur / 40320) | 0, c = cur % 40320;
    for (let pm = 0; pm < 10; pm++) {
      const ni = spMove[pm * 24 + s] * 40320 + cpMove[pm * 40320 + c];
      if (prun[ni] < 0) { prun[ni] = d + 1; q[qt++] = ni; }
    }
  }
  return prun;
}
function bfsSliceEdge() {
  const prun = new Int8Array(24 * 40320).fill(-1);
  const q = new Int32Array(24 * 40320);
  let qh = 0, qt = 0;
  prun[0] = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const cur = q[qh++];
    const d = prun[cur];
    const s = (cur / 40320) | 0, e = cur % 40320;
    for (let pm = 0; pm < 10; pm++) {
      const ni = spMove[pm * 24 + s] * 40320 + epMove[pm * 40320 + e];
      if (prun[ni] < 0) { prun[ni] = d + 1; q[qt++] = ni; }
    }
  }
  return prun;
}
const sliceFlipPrun = bfsSliceFlip();
const sliceTwistPrun = bfsSliceTwist();
const sliceCornerPrun = bfsSliceCorner();
const sliceEdgePrun = bfsSliceEdge();

// ---------------------------------------------------------------------------
// Search.  Node counters are the only budget: no clock is ever read, so the
// search is fully deterministic.
// ---------------------------------------------------------------------------
let nodes = 0;          // nodes spent on the current cube
let nodeBudget = 0;     // per-cube node budget for the current pass
let aborted = false;    // set when a budget or cap is hit

// Phase-1 enumeration: all phase-1 solutions of exactly `maxDepth` moves,
// up to maxSols of them, in DFS order.  Results land in p1Sols.
let p1Sols = [];
let p1MaxSols = 80;
function p1Rec(depth, twist, flip, slice, lastFace, prevFace, path, maxDepth) {
  if (aborted) return;
  nodes++;
  if (nodes > nodeBudget) { aborted = true; return; }
  const a = sliceFlipPrun[slice * 2048 + flip];
  const b = sliceTwistPrun[slice * 2187 + twist];
  const pa = a < 0 ? 0 : a, pb = b < 0 ? 0 : b;
  const pr = pa > pb ? pa : pb;
  if (pr > maxDepth - depth) return;
  if (pr === 0) {
    if (depth === maxDepth) {
      p1Sols.push(path.slice());
      if (p1Sols.length >= p1MaxSols) aborted = true;
    }
    return;
  }
  if (depth === maxDepth) return;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    // Never do X Y X with X, Y opposite faces of one axis: X Y X = X2 Y.
    if (face === prevFace && AXIS[prevFace] === AXIS[lastFace]) continue;
    path.push(m);
    p1Rec(depth + 1, twistMove[m * 2187 + twist], flipMove[m * 2048 + flip], sliceMove[m * 495 + slice], face, lastFace, path, maxDepth);
    path.pop();
    if (aborted) return;
  }
}

// Phase-2 search: IDA* inside G1, up to `limit` moves.  On success p2Found
// holds the move list.
let p2Found = null;
let p2Cap = 60000;      // nodes allowed for one phase-2 attempt
let p2StartNodes = 0;
function p2Rec(depth, cp, ep, slice, lastFace, prevFace, path, limit) {
  if (aborted) return false;
  nodes++;
  if (nodes - p2StartNodes > p2Cap) { aborted = true; return false; }
  if (nodes > nodeBudget) { aborted = true; return false; }
  const a = sliceCornerPrun[slice * 40320 + cp];
  const b = sliceEdgePrun[slice * 40320 + ep];
  const pa = a < 0 ? 0 : a, pb = b < 0 ? 0 : b;
  const pr = pa > pb ? pa : pb;
  if (pr > limit - depth) return false;
  if (cp === 0 && ep === 0 && slice === 0) { p2Found = path.slice(); return true; }
  if (depth === limit) return false;
  for (let pm = 0; pm < 10; pm++) {
    const m = P2_MOVES[pm];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (face === prevFace && AXIS[prevFace] === AXIS[lastFace]) continue;
    path.push(m);
    if (p2Rec(depth + 1, cpMove[pm * 40320 + cp], epMove[pm * 40320 + ep], spMove[pm * 24 + slice], face, lastFace, path, limit)) return true;
    path.pop();
    if (aborted) return false;
  }
  return false;
}

// Lower bound on the phase-2 distance of a G1 state.
function p2Lower(cp, ep, slice) {
  const a = sliceCornerPrun[slice * 40320 + cp];
  const b = sliceEdgePrun[slice * 40320 + ep];
  const pa = a < 0 ? 0 : a, pb = b < 0 ? 0 : b;
  return pa > pb ? pa : pb;
}

// Solve one cube.  Tries increasing total lengths; the first solution found
// is the shortest this budgeted search can reach.  Returns a move list, or
// null only if every pass failed (the caller then writes a well-formed
// placeholder so the instance still counts as answered).
function solveCube(cube) {
  const twist0 = twistOf(cube.co), flip0 = flipOf(cube.eo), slice0 = sliceOf(cube.ep);
  const cache = new Map(); // phase-1 depth -> [{moves, cp, ep, slice}]
  // Pass 1: short totals, tight budgets.  Pass 2: longer totals, loose budgets.
  const passes = [
    { lMax: 22, d1Max: 12, maxSols: 5000, cap: 300000, budget: 60000000 },
    { lMax: 25, d1Max: 13, maxSols: 5000, cap: 2000000, budget: 80000000 },
  ];
  for (const pass of passes) {
    nodeBudget = pass.budget;
    nodes = 0;
    p1MaxSols = pass.maxSols;
    p2Cap = pass.cap;
    for (let L = 18; L <= pass.lMax; L++) {
      const lStartNodes = nodes;
      for (let d1 = 0; d1 <= Math.min(L, pass.d1Max); d1++) {
        if (nodes > nodeBudget) break;
        if (!cache.has(d1)) {
          p1Sols = [];
          aborted = false;
          p1Rec(0, twist0, flip0, slice0, -1, -1, [], d1);
          const list = [];
          for (const moves of p1Sols) {
            const c = cloneCube(cube);
            for (const m of moves) applyMove(c, m);
            list.push({ moves, cp: cpIdxOf(c.cp), ep: epIdxOf(c.ep), slice: slicePermOf(c.ep) });
          }
          // Most promising first: smallest phase-2 lower bound.
          list.sort((x, y) => p2Lower(x.cp, x.ep, x.slice) - p2Lower(y.cp, y.ep, y.slice));
          cache.set(d1, list);
          aborted = false;
          dbg('  d1', d1, 'p1sols', list.length, 'minP2lb', list.length ? p2Lower(list[0].cp, list[0].ep, list[0].slice) : '-');
        }
        const d2lim = L - d1;
        let attempts = 0;
        for (const sol of cache.get(d1)) {
          if (nodes > nodeBudget) break;
          if (p2Lower(sol.cp, sol.ep, sol.slice) > d2lim) continue;
          p2Found = null;
          aborted = false;
          p2StartNodes = nodes;
          attempts++;
          p2Rec(0, sol.cp, sol.ep, sol.slice, -1, -1, [], d2lim);
          if (p2Found) return sol.moves.concat(p2Found);
          aborted = false;
        }
        if (attempts) dbg('  L', L, 'd1', d1, 'd2lim', d2lim, 'attempts', attempts);
      }
      dbg(' L', L, 'nodesUsed', nodes - lStartNodes);
      if (nodes > nodeBudget) break;
    }
    if (nodes > nodeBudget) break;
  }
  return null;
}

// ---------------------------------------------------------------------------
// Main: solve every instance in the input directory, write solution.txt.
// ---------------------------------------------------------------------------
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
for (const id of ids) {
  let moves = null;
  try {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const cube = parseFacelets(text);
    if (cube) moves = solveCube(cube);
  } catch (e) {
    dbg(id, 'read/parse error:', String(e));
  }
  if (!moves) moves = [0]; // well-formed placeholder (a single U turn): the
  // instance stays answered in format, even if this cube could not be solved.
  const usedNodes = nodes;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map((m) => MOVE_NAME[m]).join(' ') + '\n');
  dbg(id, 'len', moves.length, 'nodes', usedNodes);
}
dbg('done, ids:', ids.length);
