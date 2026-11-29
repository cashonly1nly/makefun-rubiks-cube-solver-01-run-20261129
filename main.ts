// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, written from
// scratch in this file.
//
// Usage:  node main.ts
// It reads $MAKEFUN_INPUT_DIR/<id>/cube.txt for every <id> in that directory
// (default /input) and writes $MAKEFUN_OUTPUT_DIR/<id>/solution.txt for each
// (default /output), creating the output directories itself. Node 22,
// standard library only, no network, nothing installed.
//
// Method
// ------
// Phase 1 drives the cube into the subgroup H = <U, D, R2, F2, L2, B2> (all
// corners and edges oriented, the four middle-slice edges inside the slice)
// with an iterative-deepening depth-first search. Phase 2 finishes the cube
// inside H with a second iterative-deepening search. Both searches are
// guided by pruning tables built once at start-up by breadth-first search:
//   phase 1: (edge flip x slice) and (corner twist x slice)
//   phase 2: (corner permutation x slice permutation) and
//            (edge permutation x slice permutation)
// Every search is bounded by a counted number of search nodes, never by the
// wall clock, so two runs on the same set write byte-identical outputs.
// To shorten solutions the solver also solves the inverse cube (the search
// is not symmetric: the inverse sometimes yields a shorter solution), solves
// the cube under the two whole-cube rotations that make another axis the
// U/D axis (each rotation searches a different two-phase subgroup), and
// spends its leftover node budget re-searching the longest solutions,
// enumerating more phase-1 solutions at each depth.
//
// Every solution is verified by replaying it on the scrambled cube before
// it is written; a candidate that does not solve the cube is discarded.

// ------------------------------------------------------------------ imports
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ cube model
// Faces U R F D L B, indices 0..5. A move is face*3 + power: power 0 is a
// clockwise quarter turn, 1 a half turn, 2 a counter-clockwise quarter turn.
// 18 moves in total. Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7), edges
// UR UF UL UB DR DF DL DB FR FL BL BR (0..11). A facelet index is
// face*9 + row*3 + col with faces in U, R, F, D, L, B order.
const FACE_NAMES = 'URFDLB';
const MOVE_SUFFIX = ['', '2', "'"];

const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise quarter turns. cp[i] is the corner that moves into
// position i and co[i] the twist added there; ep[i] / eo[i] the same for
// edges. These six tables are the whole definition of the cube's moves;
// every other move is built from them by composition below.
const QT = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Compose two moves: apply a, then b. (state * a) * b has
// cp[to] = a.cp[b.cp[to]] and co[to] = (a.co[b.cp[to]] + b.co[to]) % 3.
function composeMove(a, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = b.cp[i];
    cp[i] = a.cp[f];
    co[i] = (a.co[f] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const f = b.ep[i];
    ep[i] = a.ep[f];
    eo[i] = (a.eo[f] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves, built from the six quarter turns.
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const q = QT[f];
  const h = composeMove(q, q);
  MOVES.push(q, h, composeMove(h, q));
}

// Phase-2 moves: U, U2, U', D, D2, D', R2, F2, L2, B2 (indices into MOVES).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];

// Scratch arrays for applying a move to a cubie state in place.
const _cp = new Array(8);
const _co = new Array(8);
const _ep = new Array(12);
const _eo = new Array(12);
function applyMove(cp, co, ep, eo, mv) {
  for (let i = 0; i < 8; i++) {
    const f = mv.cp[i];
    _cp[i] = cp[f];
    _co[i] = (co[f] + mv.co[i]) % 3;
  }
  for (let i = 0; i < 8; i++) {
    cp[i] = _cp[i];
    co[i] = _co[i];
  }
  for (let i = 0; i < 12; i++) {
    const f = mv.ep[i];
    _ep[i] = ep[f];
    _eo[i] = (eo[f] + mv.eo[i]) % 2;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = _ep[i];
    eo[i] = _eo[i];
  }
}

function moveName(m) {
  return FACE_NAMES[(m / 3) | 0] + MOVE_SUFFIX[m % 3];
}

function invertMove(m) {
  const p = m % 3;
  return m - p + (p === 0 ? 2 : p === 2 ? 0 : 1);
}

// Reverse a move list and invert every move: the inverse sequence.
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) out[i] = invertMove(moves[moves.length - 1 - i]);
  return out;
}

// ------------------------------------------------------------------ whole-cube rotations
// Solving the same cube with a different face as "up" searches a different
// two-phase subgroup (the subgroup is fixed by the U/D axis), so it can
// find shorter solutions than the standard axis. A rotation is built from
// the 3D geometry of the facelets: every facelet has a position (x, y, z)
// and an outward normal, and the rotation maps both. The colours are
// renamed by the same rotation, which keeps the string's centres valid;
// a solution found for the renamed cube maps back by renaming each move's
// face inversely (a rotation preserves clockwise turns, so powers stay).
const FACELET_POS = [];
(function buildFaceletGeometry() {
  // For face f, facelet (row, col) -> [x, y, z, nx, ny, nz]. Rows and
  // columns follow the net: U up for R, F, L, B; F at the bottom of U's
  // picture and at the top of D's.
  const F = [
    (r, c) => [c - 1, 1, r - 1, 0, 1, 0], // U
    (r, c) => [1, 1 - r, 1 - c, 1, 0, 0], // R
    (r, c) => [c - 1, 1 - r, 1, 0, 0, 1], // F
    (r, c) => [c - 1, -1, 1 - r, 0, -1, 0], // D
    (r, c) => [-1, 1 - r, c - 1, -1, 0, 0], // L
    (r, c) => [1 - c, 1 - r, -1, 0, 0, -1], // B
  ];
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) FACELET_POS.push(F[f](r, c));
    }
  }
})();

const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

function findFacelet(pos, n) {
  for (let i = 0; i < 54; i++) {
    const a = FACELET_POS[i];
    if (a[0] === pos[0] && a[1] === pos[1] && a[2] === pos[2] && a[3] === n[0] && a[4] === n[1] && a[5] === n[2]) return i;
  }
  return -1;
}

// rot maps [x, y, z] to [x', y', z']. Returns { P, sigma, invSigma }:
// P[i] is the new facelet index of the facelet at i, sigma[f] the new name
// of face f, invSigma its inverse.
function makeRotation(rot) {
  const P = new Array(54);
  for (let i = 0; i < 54; i++) {
    const a = FACELET_POS[i];
    P[i] = findFacelet(rot([a[0], a[1], a[2]]), rot([a[3], a[4], a[5]]));
  }
  const sigma = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n2 = rot(FACE_NORMALS[f]);
    sigma[f] = FACE_NORMALS.findIndex((n) => n[0] === n2[0] && n[1] === n2[1] && n[2] === n2[2]);
  }
  const invSigma = new Array(6);
  for (let f = 0; f < 6; f++) invSigma[sigma[f]] = f;
  return { P, sigma, invSigma };
}

// The two rotations that change the U/D axis: about the F axis (the old
// R/L axis becomes U/D) and about the R axis (the old F/B axis becomes U/D).
const ROT_A = makeRotation((v) => [v[1], -v[0], v[2]]);
const ROT_B = makeRotation((v) => [v[0], -v[2], v[1]]);

function rotateString(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.P[i]] = FACE_NAMES[rot.sigma[FACE_NAMES.indexOf(s[i])]];
  return out.join('');
}

function unrotateMoves(moves, rot) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[i];
    out[i] = rot.invSigma[(m / 3) | 0] * 3 + (m % 3);
  }
  return out;
}

// ------------------------------------------------------------------ facelets
function parseFacelets(s) {
  s = s.trim();
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACE_NAMES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  const seenE = new Set();
  for (let i = 0; i < 8; i++) {
    const F = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[F[ori]] !== 'U' && s[F[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[F[ori]] + s[F[(ori + 1) % 3]] + s[F[(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(key);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const F = EDGE_FACELET[i];
    const a = s[F[0]];
    const b = s[F[1]];
    let j = EDGE_COLOR.indexOf(a + b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.indexOf(b + a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  const c = { cp, co, ep, eo };
  if (toFacelets(c) !== s) return null;
  return c;
}

function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACE_NAMES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

function cloneCubie(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function invertCubie(c) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[c.cp[i]] = i;
    co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[c.ep[i]] = i;
    eo[c.ep[i]] = c.eo[i];
  }
  return { cp, co, ep, eo };
}

// Replay a move list on a copy of the cube; true when it ends solved.
function verifySolution(cubie, moves) {
  const c = cloneCubie(cubie);
  for (const m of moves) applyMove(c.cp, c.co, c.ep, c.eo, MOVES[m]);
  return isSolved(c);
}

// ------------------------------------------------------------------ coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// Binomial coefficients C[n][k] for n <= 12, k <= 4.
const C = [];
for (let n = 0; n <= 12; n++) {
  C.push([1, 0, 0, 0, 0]);
  for (let k = 1; k <= 4; k++) C[n][k] = n < k ? 0 : C[n - 1][k - 1] + C[n - 1][k];
}

// Corner twist: base-3 number of co[0..6] (co[7] is forced). 0..2186.
function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}

// Edge flip: base-2 number of eo[0..10] (eo[11] is forced). 0..2047.
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}

// Slice: combination index of the positions of the four middle-slice edges
// (FR, FL, BL, BR, values 8..11) among the 12 edge slots, ranked so the
// solved state (slice edges in slots 8..11) is 0. 0..494.
function sliceOf(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  const q0 = 11 - p[3];
  const q1 = 11 - p[2];
  const q2 = 11 - p[1];
  const q3 = 11 - p[0];
  return C[q0][1] + C[q1][2] + C[q2][3] + C[q3][4];
}

// Factorial number system (Lehmer code) of a permutation of 0..n-1.
function permOf(arr, n) {
  let p = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (arr[j] < arr[i]) c++;
    p += c * FACT[n - 1 - i];
  }
  return p;
}

function unpermute(code, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out = new Array(n);
  let c = code;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (c / f) | 0;
    c -= d * f;
    out[i] = avail.splice(d, 1)[0];
  }
  return out;
}

// Corner permutation, 0..40319.
function cornPermOf(cp) {
  return permOf(cp, 8);
}

// Permutation of the eight U/D edges (values 0..7) in slot order, 0..40319.
// Only meaningful inside the subgroup, where those edges never leave their
// eight slots.
function edgePermOf(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) seq.push(ep[i]);
  return permOf(seq, 8);
}

// Permutation of the four slice edges (values 8..11) in slot order, 0..23.
function slicePermOf(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) seq.push(ep[i] - 8);
  return permOf(seq, 4);
}

// Positions (ascending) of the slice edges for a slice coordinate.
function slicePositions(idx) {
  const q = new Array(4);
  let rem = idx;
  let prev = 12;
  for (let k = 4; k >= 1; k--) {
    let x = prev - 1;
    while (x >= 0 && C[x][k] > rem) x--;
    q[4 - k] = x;
    rem -= C[x][k];
    prev = x;
  }
  return [11 - q[0], 11 - q[1], 11 - q[2], 11 - q[3]];
}

// ------------------------------------------------------------------ move tables
// Each table maps (coordinate, move) -> coordinate after the move, built by
// applying the move to a representative cubie state carrying that coordinate
// and reading the coordinate back. A coordinate after a move depends only on
// that coordinate and the move, never on the other coordinates.
let twistMove;
let flipMove;
let sliceMove;
let cornMove10;
let edgeMove10;
let slicePermMove10;

const _sco = new Array(8);
const _seo = new Array(12);
const _sep = new Array(12);
const _scp = new Array(8);

function buildMoveTables() {
  twistMove = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = new Array(8).fill(0);
    let x = t;
    let sum = 0;
    for (let i = 0; i < 7; i++) {
      co[i] = x % 3;
      sum += co[i];
      x = (x / 3) | 0;
    }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 8; i++) _sco[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
      twistMove[t * 18 + m] = twistOf(_sco);
    }
  }
  flipMove = new Uint16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const eo = new Array(12).fill(0);
    let sum = 0;
    for (let i = 0; i < 11; i++) {
      eo[i] = (f >> i) & 1;
      sum += eo[i];
    }
    eo[11] = sum % 2;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 12; i++) _seo[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2;
      flipMove[f * 18 + m] = flipOf(_seo);
    }
  }
  sliceMove = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const ep = new Array(12);
    const p = slicePositions(s);
    let v = 0;
    for (let i = 0; i < 12; i++) {
      if (i === p[0] || i === p[1] || i === p[2] || i === p[3]) {
        ep[i] = 8 + p.indexOf(i);
      } else {
        ep[i] = v++;
      }
    }
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 12; i++) _sep[i] = ep[mv.ep[i]];
      sliceMove[s * 18 + m] = sliceOf(_sep);
    }
  }
  cornMove10 = new Uint16Array(40320 * 10);
  for (let p = 0; p < 40320; p++) {
    const cp = unpermute(p, 8);
    for (let s = 0; s < 10; s++) {
      const mv = MOVES[P2_MOVES[s]];
      for (let i = 0; i < 8; i++) _scp[i] = cp[mv.cp[i]];
      cornMove10[p * 10 + s] = permOf(_scp, 8);
    }
  }
  edgeMove10 = new Uint16Array(40320 * 10);
  for (let p = 0; p < 40320; p++) {
    const seq = unpermute(p, 8);
    const ep = new Array(12);
    for (let i = 0; i < 8; i++) ep[i] = seq[i];
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let s = 0; s < 10; s++) {
      const mv = MOVES[P2_MOVES[s]];
      for (let i = 0; i < 12; i++) _sep[i] = ep[mv.ep[i]];
      edgeMove10[p * 10 + s] = edgePermOf(_sep);
    }
  }
  slicePermMove10 = new Uint16Array(24 * 10);
  for (let p = 0; p < 24; p++) {
    const seq = unpermute(p, 4);
    const ep = new Array(12);
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let i = 0; i < 4; i++) ep[8 + i] = 8 + seq[i];
    for (let s = 0; s < 10; s++) {
      const mv = MOVES[P2_MOVES[s]];
      for (let i = 0; i < 12; i++) _sep[i] = ep[mv.ep[i]];
      slicePermMove10[p * 10 + s] = slicePermOf(_sep);
    }
  }
}

// ------------------------------------------------------------------ pruning tables
// Breadth-first search from the solved coordinate pair; the value at a pair
// is the exact distance to solved inside that pair's coordinate subspace,
// hence an admissible heuristic for the full search.
function bfsPairs(n1, n2, tab1, tab2, stride, nMoves) {
  const N = n1 * n2;
  const dist = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let head = 0;
  let tail = 0;
  dist[0] = 0;
  q[tail++] = 0;
  while (head < tail) {
    const cur = q[head++];
    const d = dist[cur];
    const a = (cur / n2) | 0;
    const b = cur % n2;
    const base1 = a * stride;
    const base2 = b * stride;
    for (let m = 0; m < nMoves; m++) {
      const idx = tab1[base1 + m] * n2 + tab2[base2 + m];
      if (dist[idx] < 0) {
        dist[idx] = d + 1;
        q[tail++] = idx;
      }
    }
  }
  return dist;
}

let flipSlicePrun;
let twistSlicePrun;
let cornSlicePrun;
let edgeSlicePrun;

function buildPruningTables() {
  flipSlicePrun = bfsPairs(2048, 495, flipMove, sliceMove, 18, 18);
  twistSlicePrun = bfsPairs(2187, 495, twistMove, sliceMove, 18, 18);
  cornSlicePrun = bfsPairs(40320, 24, cornMove10, slicePermMove10, 10, 10);
  edgeSlicePrun = bfsPairs(40320, 24, edgeMove10, slicePermMove10, 10, 10);
}

function h1(twist, flip, slice) {
  const a = flipSlicePrun[flip * 495 + slice];
  const b = twistSlicePrun[twist * 495 + slice];
  return a > b ? a : b;
}

function h2(corn, edge, sp) {
  const a = cornSlicePrun[corn * 24 + sp];
  const b = edgeSlicePrun[edge * 24 + sp];
  const av = a < 0 ? 99 : a;
  const bv = b < 0 ? 99 : b;
  return av > bv ? av : bv;
}

// ------------------------------------------------------------------ search
// All search state lives in module-level variables; calls are sequential, so
// no re-entrancy occurs. The only budget is `nodesLeft`, counted search
// nodes; the wall clock is never read and nothing random is used.

// Tunables (counted nodes, not time). The first pass gives every variant a
// fixed budget; improvement rounds then spend the leftover budget on the
// longest solutions, with a much larger per-depth cap so a bigger budget
// always explores further instead of re-hitting the same cap.
const TOTAL_NODES = 75000000; // whole set, all cubes and all variants
const FIRST_BUDGET = 150000; // nodes per variant in the first pass
const EXTRA_CHUNK = 4000000; // nodes per variant per improvement round
const ENUM_CAP_FIRST = 150; // phase-1 solutions tried per depth, first pass
const ENUM_CAP_EXTRA = 20000; // phase-1 solutions tried per depth, later rounds
const P1_DMAX = 13; // deepest phase-1 search
const P2_NODE_CAP = 300000; // nodes spent inside one phase-2 call, at most
const P2_DMAX = 20; // deepest phase-2 search for a first solution

let nodesLeft = 0;
let aborted = false;
let nodesSpentTotal = 0;
let p1Nodes = 0;
let p2Nodes = 0;

let bestMoves = null;
let bestLen = Infinity;
let firstD1 = -1;
let initCubie = null;

const P1_MAXD = 16;
const p1Twist = new Int32Array(P1_MAXD + 1);
const p1Flip = new Int32Array(P1_MAXD + 1);
const p1Slice = new Int32Array(P1_MAXD + 1);
const p1Move = new Int32Array(P1_MAXD + 1);

const P2_MAXD = 24;
const p2Corn = new Int32Array(P2_MAXD + 1);
const p2Edge = new Int32Array(P2_MAXD + 1);
const p2Sp = new Int32Array(P2_MAXD + 1);
const p2Move = new Int32Array(P2_MAXD + 1);
let p2SolLen = 0;
let p2StartLeft = 0;
let p2Cutoff = false;

let enumCapNow = 0;
let enumGoals = 0;
let enumStop = false;

// A move is redundant after the previous moves when it turns the same face
// twice in a row (the two turns collapse into one), when it turns the
// opposite face in the non-canonical order (opposite-face turns commute, so
// only one order need be tried), or when it sandwiches an opposite-face
// turn between two turns of one face (X Y X = X2 Y, shorter). Skipping such
// moves never removes every shortest solution.
function moveAllowed(m, lastMove, prevMove) {
  if (lastMove < 0) return true;
  const f = (m / 3) | 0;
  const lf = (lastMove / 3) | 0;
  if (f === lf) return false;
  if ((f % 3) === (lf % 3)) {
    if (f < lf) return false;
    if (prevMove >= 0 && ((prevMove / 3) | 0) === f) return false;
  }
  return true;
}

// Phase-2 depth-first search with iterative deepening done by the caller.
// Returns true when the cube at depth d is solved (moves in p2Move[0..d-1]).
function dfs2(d, maxD) {
  p2Nodes++;
  if (--nodesLeft <= 0) {
    aborted = true;
    return false;
  }
  if (p2StartLeft - nodesLeft > P2_NODE_CAP) {
    p2Cutoff = true;
    return false;
  }
  const corn = p2Corn[d];
  const edge = p2Edge[d];
  const sp = p2Sp[d];
  const h = h2(corn, edge, sp);
  if (h === 0) {
    p2SolLen = d;
    return true;
  }
  if (d + h > maxD) return false;
  const lm = d > 0 ? p2Move[d - 1] : -1;
  const pm = d > 1 ? p2Move[d - 2] : -1;
  for (let s = 0; s < 10; s++) {
    const m = P2_MOVES[s];
    if (!moveAllowed(m, lm, pm)) continue;
    const nc = cornMove10[corn * 10 + s];
    const ne = edgeMove10[edge * 10 + s];
    const ns = slicePermMove10[sp * 10 + s];
    if (d + 1 + h2(nc, ne, ns) > maxD) continue;
    p2Corn[d + 1] = nc;
    p2Edge[d + 1] = ne;
    p2Sp[d + 1] = ns;
    p2Move[d] = m;
    if (dfs2(d + 1, maxD)) return true;
    if (aborted || p2Cutoff) return false;
  }
  return false;
}

// Phase-2 search from a subgroup state: the shortest completion of length
// at most maxDepth, or null. Iterative deepening from the heuristic bound.
function phase2Search(corn, edge, sp, maxDepth) {
  const h = h2(corn, edge, sp);
  if (h > maxDepth) return null;
  p2Corn[0] = corn;
  p2Edge[0] = edge;
  p2Sp[0] = sp;
  p2Move[0] = -1;
  p2StartLeft = nodesLeft;
  p2Cutoff = false;
  for (let depth = h; depth <= maxDepth; depth++) {
    if (dfs2(0, depth)) {
      const out = new Array(p2SolLen);
      for (let i = 0; i < p2SolLen; i++) out[i] = p2Move[i];
      return out;
    }
    if (aborted || p2Cutoff) return null;
  }
  return null;
}

// Replay the phase-1 moves found so far on the initial cube, to recover the
// full cubie state at a phase-1 goal (needed for its phase-2 coordinates).
const _rcp = new Array(8);
const _rco = new Array(8);
const _rep = new Array(12);
const _reo = new Array(12);
function replayPhase1(depth) {
  for (let i = 0; i < 8; i++) {
    _rcp[i] = initCubie.cp[i];
    _rco[i] = initCubie.co[i];
  }
  for (let i = 0; i < 12; i++) {
    _rep[i] = initCubie.ep[i];
    _reo[i] = initCubie.eo[i];
  }
  for (let d = 0; d < depth; d++) applyMove(_rcp, _rco, _rep, _reo, MOVES[p1Move[d]]);
  return { cp: _rcp, co: _rco, ep: _rep, eo: _reo };
}

// Handle one phase-1 goal node at depth targetD: try to complete it inside
// the subgroup and keep the solution when it beats the current best.
function onPhase1Goal(targetD) {
  enumGoals++;
  if (enumGoals > enumCapNow) {
    enumStop = true;
    return;
  }
  if (targetD === firstD1 && enumGoals === 1) return; // already solved in the first pass
  const state = replayPhase1(targetD);
  const corn = cornPermOf(state.cp);
  const edge = edgePermOf(state.ep);
  const sp = slicePermOf(state.ep);
  const p2lb = h2(corn, edge, sp);
  if (targetD + p2lb >= bestLen) return; // cannot improve the best solution
  const cap = bestLen === Infinity ? P2_DMAX : bestLen - 1 - targetD;
  const p2 = phase2Search(corn, edge, sp, cap);
  if (p2 !== null) {
    const total = targetD + p2.length;
    if (total < bestLen) {
      bestLen = total;
      bestMoves = new Array(total);
      for (let i = 0; i < targetD; i++) bestMoves[i] = p1Move[i];
      for (let i = 0; i < p2.length; i++) bestMoves[targetD + i] = p2[i];
    }
  }
}

// Phase-1 depth-first search to exactly targetD moves. At every node the
// phase-1 heuristic prunes branches that cannot reach the subgroup in time.
function dfs1(d, targetD) {
  p1Nodes++;
  if (--nodesLeft <= 0) {
    aborted = true;
    return;
  }
  const twist = p1Twist[d];
  const flip = p1Flip[d];
  const slice = p1Slice[d];
  if (d === targetD) {
    if (h1(twist, flip, slice) === 0) onPhase1Goal(targetD);
    return;
  }
  if (d + h1(twist, flip, slice) > targetD) return;
  const lm = d > 0 ? p1Move[d - 1] : -1;
  const pm = d > 1 ? p1Move[d - 2] : -1;
  for (let m = 0; m < 18; m++) {
    if (!moveAllowed(m, lm, pm)) continue;
    const nt = twistMove[twist * 18 + m];
    const nf = flipMove[flip * 18 + m];
    const ns = sliceMove[slice * 18 + m];
    if (d + 1 + h1(nt, nf, ns) > targetD) continue;
    p1Twist[d + 1] = nt;
    p1Flip[d + 1] = nf;
    p1Slice[d + 1] = ns;
    p1Move[d] = m;
    dfs1(d + 1, targetD);
    if (aborted || enumStop) return;
  }
}

// Search one cube (or its inverse) with a node budget. rec carries the best
// solution found for this variant across calls, so later calls resume the
// improvement instead of starting over. Returns the nodes spent.
function runVariant(cubie, budget, rec, enumCap) {
  const startLeft = budget;
  nodesLeft = budget;
  aborted = false;
  initCubie = cubie;
  bestMoves = rec.bestMoves;
  bestLen = rec.bestLen;
  firstD1 = rec.firstD1;
  const t0 = twistOf(cubie.co);
  const f0 = flipOf(cubie.eo);
  const s0 = sliceOf(cubie.ep);
  const h1min = h1(t0, f0, s0);
  let didPassA = false;
  if (bestMoves === null) {
    // First pass: find one solution as fast as possible, at the shallowest
    // phase-1 depth that has any solution.
    didPassA = true;
    for (let d1 = h1min; d1 <= 12 && bestMoves === null && !aborted; d1++) {
      p1Twist[0] = t0;
      p1Flip[0] = f0;
      p1Slice[0] = s0;
      p1Move[0] = -1;
      enumCapNow = 1;
      enumGoals = 0;
      enumStop = false;
      dfs1(0, d1);
      if (bestMoves !== null) firstD1 = d1;
    }
  }
  if (bestMoves !== null && !aborted) {
    // Improvement: enumerate more phase-1 solutions at each depth from the
    // shallowest that has one, keeping anything shorter than the best.
    for (let d1 = firstD1; d1 <= P1_DMAX && !aborted; d1++) {
      p1Twist[0] = t0;
      p1Flip[0] = f0;
      p1Slice[0] = s0;
      p1Move[0] = -1;
      enumCapNow = enumCap;
      enumGoals = 0;
      enumStop = false;
      dfs1(0, d1);
    }
  }
  rec.bestMoves = bestMoves;
  rec.bestLen = bestLen;
  rec.firstD1 = firstD1;
  const spent = startLeft - nodesLeft;
  nodesSpentTotal += spent;
  return spent;
}

// ------------------------------------------------------------------ driver
// Each cube is searched in six variants: the standard axis, and the two
// whole-cube rotations that make another axis the U/D axis, each forward
// and on the inverse cube. A variant holds the cube in its own terms, a
// record of its best solution, and how to map a solution back to moves on
// the original cube.
function makeVariants(str, cubie) {
  const variants = [];
  const rotations = [null, ROT_A, ROT_B];
  for (const rot of rotations) {
    let vc = cubie;
    let toOriginal = (moves) => moves;
    if (rot !== null) {
      const rotated = parseFacelets(rotateString(str, rot));
      if (rotated === null) continue;
      vc = rotated;
      toOriginal = (moves) => unrotateMoves(moves, rot);
    }
    variants.push({ cubie: vc, toOriginal, rec: { bestMoves: null, bestLen: Infinity, firstD1: -1 } });
    const inv = invertCubie(vc);
    const toOriginalInv = toOriginal;
    variants.push({
      cubie: inv,
      toOriginal: (moves) => toOriginalInv(invertMoves(moves)),
      rec: { bestMoves: null, bestLen: Infinity, firstD1: -1 },
    });
  }
  return variants;
}

function solveFirstPass(st, budgetPerVariant) {
  for (const v of st.variants) runVariant(v.cubie, budgetPerVariant, v.rec, ENUM_CAP_FIRST);
  refreshBest(st);
}

function improveCube(st, budgetPerVariant) {
  for (const v of st.variants) runVariant(v.cubie, budgetPerVariant, v.rec, ENUM_CAP_EXTRA);
  refreshBest(st);
}

// Pick the best verified solution over all variants.
function refreshBest(st) {
  let best = null;
  let len = Infinity;
  for (const v of st.variants) {
    const m = v.rec.bestMoves;
    if (m === null || m.length >= len) continue;
    const cand = v.toOriginal(m);
    if (verifySolution(st.cubie, cand)) {
      best = cand;
      len = cand.length;
    }
  }
  st.bestMoves = best;
  st.bestLen = len;
}

function main() {
  buildMoveTables();
  buildPruningTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I, { withFileTypes: true })
    .filter((d) => d.isDirectory())
    .map((d) => d.name)
    .sort();
  const states = [];
  for (const id of ids) {
    let cubie = null;
    let str = '';
    try {
      str = readFileSync(join(I, id, 'cube.txt'), 'utf8');
      cubie = parseFacelets(str);
    } catch {
      cubie = null;
    }
    states.push({
      id,
      cubie,
      variants: cubie === null ? [] : makeVariants(str, cubie),
      bestMoves: null,
      bestLen: Infinity,
      rounds: 0,
    });
  }
  // First pass: every cube, both variants, a fixed node budget each.
  for (const st of states) {
    if (st.cubie === null) continue;
    const remain = TOTAL_NODES - nodesSpentTotal;
    if (remain <= 0) break;
    solveFirstPass(st, Math.min(FIRST_BUDGET, remain));
  }
  // Leftover budget goes to the longest solutions first, in rounds. Among
  // equally long solutions the cube with the fewest rounds so far is
  // picked, so one stuck cube cannot hog every round while others starve.
  for (;;) {
    const remain = TOTAL_NODES - nodesSpentTotal;
    if (remain <= 0) break;
    let worst = null;
    for (const st of states) {
      if (st.cubie === null) continue;
      if (
        worst === null ||
        st.bestLen > worst.bestLen ||
        (st.bestLen === worst.bestLen && st.rounds < worst.rounds)
      ) worst = st;
    }
    if (worst === null) break;
    // One round searches every variant of the worst cube; scale the chunk
    // so the round stays inside the remaining budget.
    const chunk = Math.min(EXTRA_CHUNK, Math.floor(remain / worst.variants.length));
    if (chunk <= 0) break;
    const before = nodesSpentTotal;
    worst.rounds++;
    improveCube(worst, chunk);
    if (nodesSpentTotal === before) break; // no nodes were spent; avoid looping
  }
  // Write every answer, verified; an unsolved cube gets an empty solution.
  for (const st of states) {
    mkdirSync(join(O, st.id), { recursive: true });
    let text = '\n';
    if (st.bestMoves !== null && st.cubie !== null && verifySolution(st.cubie, st.bestMoves)) {
      text = st.bestMoves.map(moveName).join(' ') + '\n';
    }
    writeFileSync(join(O, st.id, 'solution.txt'), text);
    console.error(st.id + ': ' + (st.bestMoves === null ? 'unsolved' : st.bestMoves.length + ' moves'));
  }
  console.error('nodes spent: ' + nodesSpentTotal + ' / ' + TOTAL_NODES + ' (phase1 ' + p1Nodes + ', phase2 ' + p2Nodes + ')');
}

main();
