// Farlight Cube — a two-phase Rubik's Cube solver, written from scratch.
//
// The idea (Kociemba's two-phase algorithm): split the solve into two stages.
//   Phase 1: bring the cube into the subgroup G1, where every edge and corner
//   is oriented and the four middle-slice edges sit in the middle slice.
//   Any cube reaches G1 in a dozen moves or so.
//   Phase 2: finish the cube using only the moves that keep it inside G1
//   (quarter turns of U and D, half turns of R, L, F and B).
//
// Both phases are searched with iterative-deepening A* over small exact
// coordinate systems, guided by pruning tables built once at startup by
// breadth-first search. The search is driven by a node budget, never by
// the wall clock, so two runs on the same set write byte-identical answers.
//
// Coordinates:
//   phase 1 — edge flip (2048), corner twist (2187), middle-slice position (495)
//   phase 2 — corner permutation (40320), UD-edge permutation (40320),
//             middle-edge permutation (24)
// Pruning tables:
//   slice x twist (495 x 2187) and slice x flip (495 x 2048) for phase 1,
//   corner-perm x middle-perm and UD-edge-perm x middle-perm for phase 2.
//
// Contract (see the kit's RULES.txt): node main.ts reads /input/<id>/cube.txt
// (or $MAKEFUN_INPUT_DIR) and writes /output/<id>/solution.txt
// (or $MAKEFUN_OUTPUT_DIR), one run over the whole set of 10 cubes.

import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- the cube
// Facelet order is U, R, F, D, L, B, nine facelets a face, read row by row.
// Corners: URF UFL ULB UBR DFR DLF DBL DRB. Edges: UR UF UL UB DR DF DL DB
// FR FL BL BR. A move is face*3 + power: 0 quarter, 1 half, 2 counter-quarter.
const FACES = 'URFDLB';
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise face turns, as cubie permutations and orientation deltas.
// A move sends the cubie at position m.cp[to] to position `to`.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Compose two moves: apply b first, then a.
function composeMove(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

// All 18 moves: face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const q = BASIC[f];
  const h = composeMove(q, q);
  MOVES.push(q, h, composeMove(h, q));
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
// The ten moves that stay inside G1: U, U2, U', D, D2, D', R2, L2, F2, B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Apply a move to a cubie cube in place.
function applyMove(cp, co, ep, eo, mv) {
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = cp[mv.cp[i]]; nco[i] = (co[mv.cp[i]] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = ep[mv.ep[i]]; neo[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
}

// The cube a 54-letter facelet string names, or null when it names none.
function fromFacelets(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  for (let i = 0; i < 54; i++) if (FACES.indexOf(s[i]) < 0) return null;
  for (let f = 0; f < 6; f++) if (s[9 * f + 4] !== FACES[f]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const first = s[CORNER_FACELET[i][ori]];
    const second = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const third = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === first && cc[1] === second && cc[2] === third);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------- coordinate helpers
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// A permutation as its Lehmer-code index.
function permToIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}
function indexToPerm(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (idx / f) | 0;
    p[i] = avail.splice(k, 1)[0];
    idx -= k * f;
  }
  return p;
}

// Binomial coefficients C[n][k], n <= 12, k <= 4.
const C = [];
for (let n = 0; n <= 12; n++) {
  C.push([1]);
  for (let k = 1; k <= 4; k++) C[n].push(k > n ? 0 : (C[n - 1][k - 1] ?? 0) + (C[n - 1][k] ?? 0));
}

// Slice coordinate: which four of the twelve slots hold a middle-slice edge
// (edges 8..11). Ranked in colex order; the solved cube is 494.
const SLICE_SOLVED = 494;
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return C[pos[0]][1] + C[pos[1]][2] + C[pos[2]][3] + C[pos[3]][4];
}
function slicePositions(rank) {
  const pos = new Array(4);
  let rest = rank;
  pos[3] = 3;
  while (C[pos[3] + 1][4] <= rest) pos[3]++;
  rest -= C[pos[3]][4];
  pos[2] = 2;
  while (pos[2] + 1 < pos[3] && C[pos[2] + 1][3] <= rest) pos[2]++;
  rest -= C[pos[2]][3];
  pos[1] = 1;
  while (pos[1] + 1 < pos[2] && C[pos[1] + 1][2] <= rest) pos[1]++;
  rest -= C[pos[1]][2];
  pos[0] = rest; // C[p][1] = p
  return pos;
}
function twistOf(co) {
  let idx = 0;
  for (let i = 0; i < 7; i++) idx = idx * 3 + co[i];
  return idx;
}
function flipOf(eo) {
  let idx = 0;
  for (let i = 0; i < 11; i++) idx |= eo[i] << i;
  return idx;
}

// ------------------------------------------------------ coordinate move tables
// Each table maps (coordinate, move) -> coordinate after the move.
function buildCoordMoves() {
  const twistMove = new Int32Array(2187 * 18);
  const flipMove = new Int32Array(2048 * 18);
  const sliceMove = new Int32Array(495 * 18);
  const co = new Array(8), eo = new Array(12);
  for (let t = 0; t < 2187; t++) {
    let v = t, sum = 0;
    for (let i = 6; i >= 0; i--) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      let idx = 0;
      for (let i = 0; i < 7; i++) idx = idx * 3 + ((co[mv.cp[i]] + mv.co[i]) % 3);
      twistMove[t * 18 + m] = idx;
    }
  }
  for (let f = 0; f < 2048; f++) {
    let parity = 0;
    for (let i = 0; i < 11; i++) { eo[i] = (f >> i) & 1; parity ^= eo[i]; }
    eo[11] = parity;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      let idx = 0;
      for (let i = 0; i < 11; i++) if ((eo[mv.ep[i]] + mv.eo[i]) % 2) idx |= 1 << i;
      flipMove[f * 18 + m] = idx;
    }
  }
  for (let s = 0; s < 495; s++) {
    const pos = slicePositions(s);
    const inSlice = new Array(12).fill(false);
    for (const p of pos) inSlice[p] = true;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const npos = [];
      for (let to = 0; to < 12; to++) if (inSlice[mv.ep[to]]) npos.push(to);
      sliceMove[s * 18 + m] = C[npos[0]][1] + C[npos[1]][2] + C[npos[2]][3] + C[npos[3]][4];
    }
  }
  return { twistMove, flipMove, sliceMove };
}

// Phase-2 permutation move tables, over the ten G1 moves only.
function buildPermMoves() {
  const cpermMove = new Int32Array(40320 * 10);
  const epermMove = new Int32Array(40320 * 10);
  const mpermMove = new Int32Array(24 * 10);
  for (let p = 0; p < 40320; p++) {
    const cp = indexToPerm(p, 8);
    const ep = indexToPerm(p, 8);
    for (let j = 0; j < 10; j++) {
      const mv = MOVES[P2_MOVES[j]];
      let ci = 0, ei = 0;
      for (let i = 0; i < 8; i++) {
        const c = cp[mv.cp[i]];
        const e = ep[mv.ep[i]];
        let sc = 0, se = 0;
        for (let k = i + 1; k < 8; k++) {
          if (cp[mv.cp[k]] < c) sc++;
          if (ep[mv.ep[k]] < e) se++;
        }
        ci += sc * FACT[7 - i];
        ei += se * FACT[7 - i];
      }
      cpermMove[p * 10 + j] = ci;
      epermMove[p * 10 + j] = ei;
    }
  }
  for (let p = 0; p < 24; p++) {
    const mp = indexToPerm(p, 4);
    for (let j = 0; j < 10; j++) {
      const mv = MOVES[P2_MOVES[j]];
      let mi = 0;
      for (let i = 0; i < 4; i++) {
        const v = mp[mv.ep[i + 8] - 8];
        let smaller = 0;
        for (let k = i + 1; k < 4; k++) if (mp[mv.ep[k + 8] - 8] < v) smaller++;
        mi += smaller * FACT[3 - i];
      }
      mpermMove[p * 10 + j] = mi;
    }
  }
  return { cpermMove, epermMove, mpermMove };
}

// ------------------------------------------------------------ pruning tables
// Breadth-first search over a pair of coordinates. `transA`/`transB` are
// flat move tables with the given strides; `nMoves` counts the moves tried.
// 255 means unreached (depths here stay far below it).
function bfsPair(sizeA, sizeB, transA, transB, strideA, strideB, nMoves, startA, startB) {
  const total = sizeA * sizeB;
  const table = new Uint8Array(total).fill(255);
  const queue = new Int32Array(total);
  let head = 0, tail = 0;
  const start = startA * sizeB + startB;
  table[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / sizeB) | 0, b = cur % sizeB;
    const d = table[cur];
    for (let mi = 0; mi < nMoves; mi++) {
      const nidx = transA[a * strideA + mi] * sizeB + transB[b * strideB + mi];
      if (table[nidx] === 255) { table[nidx] = d + 1; queue[tail++] = nidx; }
    }
  }
  return table;
}

// ------------------------------------------------------------------ tables
const { twistMove, flipMove, sliceMove } = buildCoordMoves();
const { cpermMove, epermMove, mpermMove } = buildPermMoves();
const ALL_MOVES = [];
for (let m = 0; m < 18; m++) ALL_MOVES.push(m);
const SLICE_TWIST = bfsPair(495, 2187, sliceMove, twistMove, 18, 18, 18, SLICE_SOLVED, 0);
const SLICE_FLIP = bfsPair(495, 2048, sliceMove, flipMove, 18, 18, 18, SLICE_SOLVED, 0);
const P2_A = bfsPair(40320, 24, cpermMove, mpermMove, 10, 10, 10, 0, 0);
const P2_B = bfsPair(40320, 24, epermMove, mpermMove, 10, 10, 10, 0, 0);

const h1 = (flip, twist, slice) => Math.max(
  SLICE_TWIST[slice * 2187 + twist],
  SLICE_FLIP[slice * 2048 + flip],
);
const h2 = (cp, ep, mp) => Math.max(P2_A[cp * 24 + mp], P2_B[ep * 24 + mp]);

// Two faces are opposite when they differ by 3 in U R F D L B order.
const opposite = (a, b) => b >= 0 && (a + 3) % 6 === b;

// ------------------------------------------------------------------ search
// Budgets are counted in search nodes, never in wall time, so a run is
// reproducible: the same input always yields the same output bytes.
const PER_CUBE_NODES = 2000000;
const MAX_LEN = 24;
const EARLY_STOP_LEN = 14;

let nodes = 0;
let nodeCap = PER_CUBE_NODES;
let aborted = false;
let stopSearch = false;
let bestMoves = null;
let bestLen = Infinity;
let curLimit = MAX_LEN;
let d2Found = 0;
let initCp, initCo, initEp, initEo;
const path1 = new Array(MAX_LEN + 2).fill(0);
const path2 = new Array(MAX_LEN + 2).fill(0);

function dfs2(cp, ep, mp, depth, limit, lastFace) {
  nodes++;
  if (nodes > nodeCap) { aborted = true; return false; }
  if (stopSearch) return false;
  if (cp === 0 && ep === 0 && mp === 0) { d2Found = depth; return true; }
  if (depth >= limit) return false;
  for (let j = 0; j < 10; j++) {
    const m = P2_MOVES[j];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (opposite(face, lastFace) && face < lastFace) continue;
    const ncp = cpermMove[cp * 10 + j];
    const nep = epermMove[ep * 10 + j];
    const nmp = mpermMove[mp * 10 + j];
    if (depth + 1 + h2(ncp, nep, nmp) > limit) continue;
    path2[depth] = m;
    if (dfs2(ncp, nep, nmp, depth + 1, limit, face)) return true;
    if (aborted || stopSearch) return false;
  }
  return false;
}

// At a phase-1 node already inside G1, find the shortest phase-2 finish.
function tryPhase2(d1) {
  const cp = initCp.slice(), co = initCo.slice(), ep = initEp.slice(), eo = initEo.slice();
  for (let i = 0; i < d1; i++) applyMove(cp, co, ep, eo, MOVES[path1[i]]);
  const cpi = permToIndex(cp);
  const epi = permToIndex(ep.slice(0, 8));
  const mpi = permToIndex(ep.slice(8).map((e) => e - 8));
  const h = h2(cpi, epi, mpi);
  const maxD2 = curLimit - d1;
  for (let d2 = h; d2 <= maxD2; d2++) {
    d2Found = -1;
    if (dfs2(cpi, epi, mpi, 0, d2, -1)) {
      const total = d1 + d2Found;
      if (total < bestLen) {
        bestLen = total;
        bestMoves = path1.slice(0, d1).concat(path2.slice(0, d2Found));
        curLimit = bestLen - 1;
        if (bestLen <= EARLY_STOP_LEN) stopSearch = true;
      }
      return;
    }
    if (aborted || stopSearch) return;
  }
}

function dfs1(flip, twist, slice, depth, lastFace) {
  nodes++;
  if (nodes > nodeCap) { aborted = true; return; }
  if (stopSearch) return;
  if (flip === 0 && twist === 0 && slice === SLICE_SOLVED) {
    tryPhase2(depth);
    return;
  }
  if (depth >= curLimit) return;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (opposite(face, lastFace) && face < lastFace) continue;
    const nf = flipMove[flip * 18 + m];
    const nt = twistMove[twist * 18 + m];
    const ns = sliceMove[slice * 18 + m];
    if (depth + 1 + h1(nf, nt, ns) > curLimit) continue;
    path1[depth] = m;
    dfs1(nf, nt, ns, depth + 1, face);
    if (aborted || stopSearch) return;
  }
}

// Solve one cube. Returns the move list, or null when the node budget ran
// out before any complete solution was found.
function solveCube(cube, cap, maxLen) {
  initCp = cube.cp;
  initCo = cube.co;
  initEp = cube.ep;
  initEo = cube.eo;
  const f0 = flipOf(cube.eo);
  const t0 = twistOf(cube.co);
  const s0 = sliceOf(cube.ep);
  const lower = h1(f0, t0, s0);
  nodes = 0;
  nodeCap = cap;
  aborted = false;
  stopSearch = false;
  bestMoves = null;
  bestLen = Infinity;
  for (let len = lower; len <= maxLen; len++) {
    curLimit = Math.min(len, bestLen - 1);
    if (curLimit < lower) break;
    dfs1(f0, t0, s0, 0, -1);
    if (bestMoves) return bestMoves;
    if (aborted) break;
  }
  return bestMoves;
}

// ------------------------------------------------------------------- driver
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
let totalNodes = 0;
const GLOBAL_NODE_CAP = 20000000;

for (const id of readdirSync(INPUT).sort()) {
  let st;
  try { st = statSync(join(INPUT, id)); } catch { continue; }
  if (!st.isDirectory()) continue;
  const facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
  const cube = fromFacelets(facelets);
  let moves = null;
  if (cube) {
    const room = GLOBAL_NODE_CAP - totalNodes;
    const cap = Math.max(200000, Math.min(PER_CUBE_NODES, room));
    moves = solveCube(cube, cap, MAX_LEN);
    totalNodes += nodes;
    if (!moves) {
      // Emergency pass: a much larger budget, a longer cap. A cube that
      // survives phase 1 + phase 2 search to depth 26 is all but unheard of.
      moves = solveCube(cube, 8000000, 26);
      totalNodes += nodes;
    }
  }
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
