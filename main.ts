// rubiks-solver: a two-phase (Kociemba) 3x3x3 solver tuned for short solutions.
//
// Reads MAKEFUN_INPUT_DIR (default /input), one directory per instance holding cube.txt (a 54-letter
// facelet string, faces U R F D L B), and writes MAKEFUN_OUTPUT_DIR (default /output)/<id>/solution.txt
// with a space-separated move string in the half-turn metric.
//
// Method: standard two-phase coordinates (twist, flip, slice, URFtoDLF, URtoDF, parity) with move and
// pruning tables built in memory at startup. On top of the plain algorithm the driver searches six
// views of each cube (the cube, its inverse, and both under two whole-cube reorientations) and keeps
// the shortest solution found. All budgets are node counts, never the clock, so runs are deterministic.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ cubie model
// Faces U R F D L B (0..5). A move number is face * 3 + power: power 0 a clockwise quarter turn,
// 1 a half turn, 2 a counter-clockwise quarter turn. The six quarter turns as cubie permutations
// and orientation changes (the cube's definition, as the competition's subject states it).
const FACES = 'URFDLB';
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

const fl = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FACELET = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function newCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

function multiplyInto(c, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { const s = m.cp[i]; cp[i] = c.cp[s]; co[i] = (c.co[s] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const s = m.ep[i]; ep[i] = c.ep[s]; eo[i] = (c.eo[s] + m.eo[i]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}

function applyMove(c, m) {
  const face = BASIC[(m / 3) | 0];
  for (let k = 0; k <= m % 3; k++) multiplyInto(c, face);
  return c;
}

function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = newCube();
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[CORNER_FACELET[i][ori]], b = s[CORNER_FACELET[i][(ori + 1) % 3]], d = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b), o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return cubeToFacelets(c) === s ? c : null;
}

function invertCube(c) {
  const r = newCube();
  for (let i = 0; i < 8; i++) { r.cp[c.cp[i]] = i; r.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { r.ep[c.ep[i]] = i; r.eo[c.ep[i]] = c.eo[i]; }
  return r;
}

// ------------------------------------------------------- whole-cube reorientations
// Each facelet gets a 3D position and outward normal from its place in the net (see the subject's
// drawing). A rotation of the cube then permutes facelets; two rotations are used, one putting the
// R face on top, one putting the F face on top, so the two-phase subgroup axis changes.
const FACELET_POS = [], FACELET_NORM = [];
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let col = 0; col < 3; col++) {
  let p, n;
  if (f === 0) { p = [col - 1, 1, r - 1]; n = [0, 1, 0]; }            // U: F at the bottom of its picture
  else if (f === 3) { p = [col - 1, -1, 1 - r]; n = [0, -1, 0]; }     // D: F at the top of its picture
  else if (f === 2) { p = [col - 1, 1 - r, 1]; n = [0, 0, 1]; }       // F
  else if (f === 5) { p = [1 - col, 1 - r, -1]; n = [0, 0, -1]; }     // B
  else if (f === 1) { p = [1, 1 - r, 1 - col]; n = [1, 0, 0]; }       // R: F at the left of its picture
  else { p = [-1, 1 - r, col - 1]; n = [-1, 0, 0]; }                   // L: B at the left of its picture
  FACELET_POS.push(p); FACELET_NORM.push(n);
}
const SLOT_OF = new Map();
for (let i = 0; i < 54; i++) SLOT_OF.set(FACELET_POS[i].join(',') + '|' + FACELET_NORM[i].join(','), i);
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

/** Builds {perm, faceMap} for a rotation rot([x,y,z]) -> [x',y',z'] (with its inverse inv). */
function makeRotation(rot, inv) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p = inv(FACELET_POS[i]), n = inv(FACELET_NORM[i]);
    perm[i] = SLOT_OF.get(p.join(',') + '|' + n.join(','));
  }
  const faceMap = new Array(6);
  for (let g = 0; g < 6; g++) {
    const n = inv(FACE_NORMAL[g]);
    faceMap[g] = FACE_NORMAL.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
  }
  return { perm, faceMap };
}
const ROT_A = makeRotation(([x, y, z]) => [z, x, y], ([x, y, z]) => [y, z, x]); // R face goes to the top
const ROT_B = makeRotation(([x, y, z]) => [y, z, x], ([x, y, z]) => [z, x, y]); // F face goes to the top

function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[rot.perm[i]];
  return out.join('');
}

/** The rotated cube as a cubie cube in the rotated frame: rotate the facelets, then rename each
 *  colour to the face it sits on now (the centres move under a rotation), then parse as usual. */
function rotatedCube(s, rot) {
  const rs = rotateFacelets(s, rot);
  const mapChar = {};
  for (let g = 0; g < 6; g++) mapChar[FACES[rot.faceMap[g]]] = FACES[g];
  let renamed = '';
  for (let i = 0; i < 54; i++) renamed += mapChar[rs[i]];
  return cubeFromFacelets(renamed);
}

// ------------------------------------------------------------------ coordinates
const Cnk = (n, k) => {
  if (k < 0 || n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const FACT = [1, 1, 2, 6, 24, 120, 720];

function rotateLeft(a, l, r) { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; }
function rotateRight(a, l, r) { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; }

/** Combinatorial index of the cubies start..end inside perm (the standard Lehmer-style indexing). */
function permIndexGet(perm, start, end, fromEnd) {
  const maxAll = perm.length - 1, maxOur = end - start, maxB = FACT[maxOur + 1];
  const our = new Array(maxOur + 1).fill(0);
  let a = 0, b = 0, x = 0;
  if (fromEnd) {
    for (let j = maxAll; j >= 0; j--) if (perm[j] >= start && perm[j] <= end) { a += Cnk(maxAll - j, x + 1); our[maxOur - x] = perm[j]; x++; }
  } else {
    for (let j = 0; j <= maxAll; j++) if (perm[j] >= start && perm[j] <= end) { a += Cnk(j, x + 1); our[x] = perm[j]; x++; }
  }
  for (let j = maxOur; j >= 0; j--) {
    let k = 0;
    while (our[j] !== start + j) { rotateLeft(our, 0, j); k++; }
    b = (j + 1) * b + k;
  }
  return a * maxB + b;
}

function permIndexSet(perm, start, end, fromEnd, index) {
  const maxAll = perm.length - 1, maxOur = end - start, maxB = FACT[maxOur + 1];
  const our = new Array(maxOur + 1);
  for (let i = 0; i <= maxOur; i++) our[i] = i + start;
  let b = index % maxB, a = (index / maxB) | 0;
  for (let i = 0; i <= maxAll; i++) perm[i] = -1;
  for (let j = 1; j <= maxOur; j++) {
    let k = b % (j + 1);
    b = (b / (j + 1)) | 0;
    while (k-- > 0) rotateRight(our, 0, j);
  }
  let x = maxOur;
  if (fromEnd) {
    for (let j = 0; j <= maxAll; j++) { const c = Cnk(maxAll - j, x + 1); if (a - c >= 0) { perm[j] = our[maxOur - x]; a -= c; x--; } }
  } else {
    for (let j = maxAll; j >= 0; j--) { const c = Cnk(j, x + 1); if (a - c >= 0) { perm[j] = our[x]; a -= c; x--; } }
  }
}

const COORD = {
  twist: {
    get(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; },
    set(c, v) { let p = 0; for (let i = 6; i >= 0; i--) { const o = v % 3; v = (v / 3) | 0; c.co[i] = o; p += o; } c.co[7] = (3 - (p % 3)) % 3; },
  },
  flip: {
    get(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; },
    set(c, v) { let p = 0; for (let i = 10; i >= 0; i--) { const o = v % 2; v = (v / 2) | 0; c.eo[i] = o; p += o; } c.eo[11] = (2 - (p % 2)) % 2; },
  },
  frToBr: {
    get(c) { return permIndexGet(c.ep, 8, 11, true); },
    set(c, v) { permIndexSet(c.ep, 8, 11, true, v); },
  },
  urfToDlf: {
    get(c) { return permIndexGet(c.cp, 0, 5, false); },
    set(c, v) { permIndexSet(c.cp, 0, 5, false, v); },
  },
  urToDf: {
    get(c) { return permIndexGet(c.ep, 0, 5, false); },
    set(c, v) { permIndexSet(c.ep, 0, 5, false, v); },
  },
  urToUl: {
    get(c) { return permIndexGet(c.ep, 0, 2, false); },
    set(c, v) { permIndexSet(c.ep, 0, 2, false, v); },
  },
  ubToDf: {
    get(c) { return permIndexGet(c.ep, 3, 5, false); },
    set(c, v) { permIndexSet(c.ep, 3, 5, false, v); },
  },
};

function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

function coordsOf(c) {
  const fr = COORD.frToBr.get(c);
  return {
    flip: COORD.flip.get(c),
    twist: COORD.twist.get(c),
    slice: (fr / 24) | 0,
    urfToDlf: COORD.urfToDlf.get(c),
    urToUl: COORD.urToUl.get(c),
    ubToDf: COORD.ubToDf.get(c),
    parity: cornerParity(c),
  };
}

// ------------------------------------------------------------------ tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_FRTOBR = 11880;
const N_URFTODLF = 20160, N_URTOUL = 1320, N_UBTODF = 1320;
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];
const NEXT1 = [], NEXT2 = [];
for (let last = 0; last < 7; last++) {
  const a = [], b = [];
  for (let face = 0; face < 6; face++) {
    if (last !== 6 && (face === last || face === last - 3)) continue;
    for (let p = 0; p < 3; p++) a.push(face * 3 + p);
    for (const m of MOVES2) if (((m / 3) | 0) === face) b.push(m);
  }
  NEXT1.push(Int8Array.from(a));
  NEXT2.push(Int8Array.from(b));
}

function cornerMultiplyInto(c, m) {
  const cp = new Array(8), co = new Array(8);
  for (let i = 0; i < 8; i++) { const s = m.cp[i]; cp[i] = c.cp[s]; co[i] = (c.co[s] + m.co[i]) % 3; }
  c.cp = cp; c.co = co;
}
function edgeMultiplyInto(c, m) {
  const ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 12; i++) { const s = m.ep[i]; ep[i] = c.ep[s]; eo[i] = (c.eo[s] + m.eo[i]) % 2; }
  c.ep = ep; c.eo = eo;
}

function buildMoveTable(coordName, corners, size) {
  const table = new Int32Array(size * 18);
  const cube = newCube();
  const coord = COORD[coordName];
  const mul = corners ? cornerMultiplyInto : edgeMultiplyInto;
  for (let i = 0; i < size; i++) {
    coord.set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) { mul(cube, BASIC[j]); table[i * 18 + j * 3 + k] = coord.get(cube); }
      mul(cube, BASIC[j]);
    }
  }
  return table;
}

/** Breadth-first exact-distance table over an encoded state space (frontier expansion). */
function buildPruning(size, moves, nextOf) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  let frontier = new Int32Array(size), spare = new Int32Array(size);
  frontier[0] = 0;
  let fLen = 1, done = 1, depth = 0;
  while (done < size && fLen > 0) {
    let nLen = 0;
    for (let i = 0; i < fLen; i++) {
      const s = frontier[i];
      for (let k = 0; k < moves.length; k++) {
        const t = nextOf(s, moves[k]);
        if (table[t] === 255) { table[t] = depth + 1; spare[nLen++] = t; done++; }
      }
    }
    const tmp = frontier; frontier = spare; spare = tmp;
    fLen = nLen;
    depth++;
  }
  return table;
}

const T = {};
function initTables() {
  if (T.ready) return;
  T.twist = buildMoveTable('twist', true, N_TWIST);
  T.flip = buildMoveTable('flip', false, N_FLIP);
  T.frToBr = buildMoveTable('frToBr', false, N_FRTOBR);
  T.urfToDlf = buildMoveTable('urfToDlf', true, N_URFTODLF);
  T.urToUl = buildMoveTable('urToUl', false, N_URTOUL);
  T.ubToDf = buildMoveTable('ubToDf', false, N_UBTODF);
  // URtoDF move table built directly (edges 0..5), no merge step needed.
  T.urToDf = buildMoveTable('urToDf', false, 20160);
  // Slice-only transitions for phase 1 (the slice coordinate of FRtoBR / 24).
  T.sliceMove = new Int16Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) for (let m = 0; m < 18; m++) T.sliceMove[s * 18 + m] = (T.frToBr[(s * 24) * 18 + m] / 24) | 0;
  const ALL = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  T.sliceTwist = buildPruning(N_TWIST * N_SLICE, ALL, (s, m) => {
    const tw = (s / N_SLICE) | 0, sl = s % N_SLICE;
    return T.twist[tw * 18 + m] * N_SLICE + T.sliceMove[sl * 18 + m];
  });
  T.sliceFlip = buildPruning(N_FLIP * N_SLICE, ALL, (s, m) => {
    const f = (s / N_SLICE) | 0, sl = s % N_SLICE;
    return T.flip[f * 18 + m] * N_SLICE + T.sliceMove[sl * 18 + m];
  });
  T.sliceUrfParity = buildPruning(N_URFTODLF * 24 * 2, MOVES2, (s, m) => {
    const par = s % 2, sl = ((s / 2) | 0) % 24, co = (s / 48) | 0;
    return (T.urfToDlf[co * 18 + m] * 24 + T.frToBr[sl * 18 + m]) * 2 + PARITY_MOVE[par][m];
  });
  T.sliceUrParity = buildPruning(20160 * 24 * 2, MOVES2, (s, m) => {
    const par = s % 2, sl = ((s / 2) | 0) % 24, co = (s / 48) | 0;
    return (T.urToDf[co * 18 + m] * 24 + T.frToBr[sl * 18 + m]) * 2 + PARITY_MOVE[par][m];
  });
  // The same two phase-2 projections without parity: extra lower bounds folded into dist2.
  T.sliceUr = buildPruning(20160 * 24, MOVES2, (s, m) => {
    const sl = s % 24, co = (s / 24) | 0;
    return T.urToDf[co * 18 + m] * 24 + T.frToBr[sl * 18 + m];
  });
  T.sliceUrf = buildPruning(N_URFTODLF * 24, MOVES2, (s, m) => {
    const sl = s % 24, co = (s / 24) | 0;
    return T.urfToDlf[co * 18 + m] * 24 + T.frToBr[sl * 18 + m];
  });
  T.ready = true;
}

// ------------------------------------------------------------------ search
// One two-phase search over fixed coordinates. Returns the shortest solution found whose length is
// < limitLen, or null. Stops early when a solution of length <= stopLen is in hand, when `first` and
// any solution is in hand, or when the node budget is spent. Node counts only: fully deterministic.
function search(c0, budget, limitLen, stopLen, first) {
  const flipM = T.flip, twistM = T.twist, sliceM = T.sliceMove, frM = T.frToBr;
  const urfM = T.urfToDlf, urM = T.urToDf;
  const pT = T.sliceTwist, pF = T.sliceFlip, pU = T.sliceUrfParity, pR = T.sliceUrParity, pU0 = T.sliceUrf, pR0 = T.sliceUr;
  const path = new Int8Array(64);
  let best = null, bestLen = limitLen, spent = 0, stop = false;

  const dist1 = (flip, twist, slice) => {
    const a = pF[flip * N_SLICE + slice], b = pT[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (ur, urf, fr, par) => {
    let d = pR[(ur * 24 + fr) * 2 + par];
    const b = pU[(urf * 24 + fr) * 2 + par]; if (b > d) d = b;
    const c = pR0[ur * 24 + fr]; if (c > d) d = c;
    const e = pU0[urf * 24 + fr]; if (e > d) d = e;
    return d;
  };

  function phase2(depth, togo, ur, urf, fr, par, last) {
    if (++spent > budget) { stop = true; return false; }
    if (togo === 0) return dist2(ur, urf, fr, par) === 0;
    if (dist2(ur, urf, fr, par) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, urM[ur * 18 + m], urfM[urf * 18 + m], frM[fr * 18 + m], PARITY_MOVE[par][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urf = c0.urfToDlf, fr = c0.frToBr, par = c0.parity, urUl = c0.urToUl, ubDf = c0.ubToDf;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urf = urfM[urf * 18 + m];
      fr = frM[fr * 18 + m];
      par = PARITY_MOVE[par][m];
      urUl = T.urToUl[urUl * 18 + m];
      ubDf = T.ubToDf[ubDf * 18 + m];
    }
    const ur = urToDfFromParts(urUl, ubDf);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(ur, urf, fr, par);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, ur, urf, fr, par, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first || bestLen <= stopLen) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > budget) { stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipM[flip * 18 + m], twistM[twist * 18 + m], sliceM[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, c0.flip, c0.twist, c0.slice, 6);
  return { moves: best, nodes: spent };
}

// Improvement search: same phase-1 enumeration, but each phase-1 endpoint gets only a small,
// capped phase-2 attempt at its bound depth (and bound + 2). A single hard phase-2 proof can no
// longer eat the whole budget; breadth across endpoints and views does the work instead.
function improve(c0, budget, limitLen, stopLen) {
  const flipM = T.flip, twistM = T.twist, sliceM = T.sliceMove, frM = T.frToBr;
  const urfM = T.urfToDlf, urM = T.urToDf;
  const pT = T.sliceTwist, pF = T.sliceFlip, pU = T.sliceUrfParity, pR = T.sliceUrParity, pU0 = T.sliceUrf, pR0 = T.sliceUr;
  const path = new Int8Array(64);
  let best = null, bestLen = limitLen, spent = 0, stop = false;

  const dist1 = (flip, twist, slice) => {
    const a = pF[flip * N_SLICE + slice], b = pT[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (ur, urf, fr, par) => {
    let d = pR[(ur * 24 + fr) * 2 + par];
    const b = pU[(urf * 24 + fr) * 2 + par]; if (b > d) d = b;
    const c = pR0[ur * 24 + fr]; if (c > d) d = c;
    const e = pU0[urf * 24 + fr]; if (e > d) d = e;
    return d;
  };

  let p2spent = 0, p2abort = false;
  function phase2(depth, togo, ur, urf, fr, par, last, cap) {
    if (++p2spent > cap) { p2abort = true; return false; }
    if (++spent > budget) { stop = true; return false; }
    if (togo === 0) return dist2(ur, urf, fr, par) === 0;
    if (dist2(ur, urf, fr, par) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, urM[ur * 18 + m], urfM[urf * 18 + m], frM[fr * 18 + m], PARITY_MOVE[par][m], (m / 3) | 0, cap)) return true;
      if (p2abort || stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urf = c0.urfToDlf, fr = c0.frToBr, par = c0.parity, urUl = c0.urToUl, ubDf = c0.ubToDf;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urf = urfM[urf * 18 + m];
      fr = frM[fr * 18 + m];
      par = PARITY_MOVE[par][m];
      urUl = T.urToUl[urUl * 18 + m];
      ubDf = T.ubToDf[ubDf * 18 + m];
    }
    const ur = urToDfFromParts(urUl, ubDf);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(ur, urf, fr, par);
    if (d1 + d2min >= bestLen) return;
    for (const d2 of [d2min, d2min + 2, d2min + 1]) {
      if (d1 + d2 >= bestLen) continue;
      p2spent = 0; p2abort = false;
      if (phase2(d1, d2, ur, urf, fr, par, last, 6000)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (bestLen <= stopLen) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > budget) { stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipM[flip * 18 + m], twistM[twist * 18 + m], sliceM[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, c0.flip, c0.twist, c0.slice, 6);
  return { moves: best, nodes: spent };
}

// URtoDF coordinate of a phase-2 state, from its URtoUL and UBtoDF coordinates: rebuild the edge
// permutation's relevant part. Only called on subgroup states, where both are <= 335.
const _mergeCubeA = newCube(), _mergeCubeB = newCube();
function urToDfFromParts(urToUl, ubToDf) {
  COORD.urToUl.set(_mergeCubeA, urToUl);
  COORD.ubToDf.set(_mergeCubeB, ubToDf);
  for (let i = 0; i < 12; i++) {
    if (_mergeCubeA.ep[i] !== -1) {
      if (_mergeCubeB.ep[i] !== -1) return -1;
      _mergeCubeB.ep[i] = _mergeCubeA.ep[i];
    }
  }
  return COORD.urToDf.get(_mergeCubeB);
}

// ------------------------------------------------------------------ views and driver
const INVERT_POWER = [2, 1, 0];
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = ((m / 3) | 0) * 3 + INVERT_POWER[m % 3];
  }
  return out;
}

function viewsOf(cube) {
  const facelets = cubeToFacelets(cube);
  const mk = (cub, recover) => ({ coords: null, cub, recover });
  const views = [];
  views.push(mk(cube, (m) => m));
  views.push(mk(invertCube(cube), (m) => invertMoves(m)));
  const cubeA = rotatedCube(facelets, ROT_A);
  const mapA = (m) => m.map((x) => ROT_A.faceMap[(x / 3) | 0] * 3 + (x % 3));
  views.push(mk(cubeA, mapA));
  views.push(mk(invertCube(cubeA), (m) => mapA(invertMoves(m))));
  const cubeB = rotatedCube(facelets, ROT_B);
  const mapB = (m) => m.map((x) => ROT_B.faceMap[(x / 3) | 0] * 3 + (x % 3));
  views.push(mk(cubeB, mapB));
  views.push(mk(invertCube(cubeB), (m) => mapB(invertMoves(m))));
  for (const v of views) {
    v.coords = coordsOf(v.cub);
    v.coords.frToBr = COORD.frToBr.get(v.cub);
  }
  return views;
}

function solveCube(cube) {
  const views = viewsOf(cube);
  let bestMoves = null, bestLen = Infinity;
  const consider = (view, r) => {
    if (r.moves) {
      const mapped = view.recover(r.moves);
      if (mapped.length < bestLen) { bestMoves = mapped; bestLen = mapped.length; }
    }
  };
  // Phase A: a first solution on the plain view (falls back to an unbounded search if ever needed).
  let r = search(views[0].coords, 4000000, 26, 0, true);
  if (!r.moves) r = search(views[0].coords, Infinity, 26, 0, true);
  consider(views[0], r);
  // Phase B: deterministic improvement rounds across the views.
  const rounds = [
    { views: [0, 1, 2, 3, 4, 5], budget: 2000000 },
    { views: [0, 1, 2, 3, 4, 5], budget: 4000000 },
  ];
  for (const round of rounds) {
    if (bestLen <= 14) break;
    for (const vi of round.views) {
      if (bestLen <= 14) break;
      consider(views[vi], improve(views[vi].coords, round.budget, bestLen, 14));
    }
  }
  return bestMoves;
}

// ------------------------------------------------------------------ main
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

function main() {
  initTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    const cube = cubeFromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    if (cube === null) throw new Error(id + '/cube.txt names no cube');
    const moves = solveCube(cube);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
  }
}

import { fileURLToPath } from 'node:url';
import { resolve } from 'node:path';
if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) main();

export { initTables, solveCube, cubeFromFacelets, cubeToFacelets, coordsOf, COORD, search, improve, applyMove, newCube, invertCube, rotateFacelets, rotatedCube, ROT_A, ROT_B, viewsOf, T };
