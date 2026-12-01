// Rubik's Cube solver — fresh two-phase implementation, written from first
// principles for make.fun rubiks-cube-solver-01-run-20261129.
// Node 22, stdlib only, fully deterministic: every search budget is a node
// count, never wall-clock time. No clock, no randomness, no network.
//
// Method: Kociemba-style two-phase search over cubie coordinates.
//   Phase 1: reach the G1 subgroup (corner twist 0, edge flip 0, UD-slice
//   edges in their slice) with an IDA* guided by pruning tables built at
//   runtime by BFS (twist+flip combined, slice).
//   Phase 2: solve inside G1 (corner perm, UD-edge perm, slice perm) with an
//   IDA* guided by slice+corner / slice+edge pruning tables, also built at
//   runtime. Several phase-1 prefixes are tried and the shortest total wins.
//
// Cube geometry (interface contract: kit generator/subject/cube.mjs):
// faces U R F D L B; corners URF UFL ULB UBR DFR DLF DBL DRB;
// edges UR UF UL UB DR DF DL DB FR FL BL BR. Move number m = face*3+power,
// power 0 = quarter turn, 1 = half, 2 = counter-quarter.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// Phase-2 moves (G1-preserving): U U2 U' D D2 D' R2 L2 F2 B2, as move numbers.
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// The six quarter-turns, as cubie permutations + orientation deltas.
// (Transcribed from the kit's published move definitions, cube.mjs BASIC.)
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet positions of each corner / edge (Kociemba order, U R F D L B).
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

// ---------- cubie state helpers ----------
function identity() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function cloneSt(st) {
  return { cp: st.cp.slice(), co: st.co.slice(), ep: st.ep.slice(), eo: st.eo.slice() };
}
// Apply one quarter-turn of face f to st, in place (cube.mjs multiply rule).
function applyFace(st, f) {
  const m = BASIC[f];
  const ocp = st.cp, oco = st.co, oep = st.ep, oeo = st.eo;
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = ocp[m.cp[i]]; nco[i] = (oco[m.cp[i]] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = oep[m.ep[i]]; neo[i] = (oeo[m.ep[i]] + m.eo[i]) % 2; }
  st.cp = ncp; st.co = nco; st.ep = nep; st.eo = neo;
}
function applyMove(st, mv) {
  const f = (mv / 3) | 0;
  for (let k = 0; k <= mv % 3; k++) applyFace(st, f);
}

// Parse a 54-letter facelet string into cubie form (interface: cube.mjs).
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = identity();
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
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// ---------- coordinates ----------
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
function twistOf(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * POW3[i]; return t; }
function flipOf(eo) { let f = 0; for (let i = 0; i < 11; i++) f += eo[i] * (1 << i); return f; }
function sliceOf(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return binom(p[0], 1) + binom(p[1], 2) + binom(p[2], 3) + binom(p[3], 4);
}
function lehmer(a, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function cpIdxOf(cp) { return lehmer(cp, 8); }
function epIdxOf(ep) {
  const a = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) a.push(ep[i]);
  return lehmer(a, 8);
}
function spIdxOf(ep) {
  const a = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) a.push(ep[i] - 8);
  return lehmer(a, 4);
}
function twistToCo(t) {
  const co = [0, 0, 0, 0, 0, 0, 0, 0];
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
function flipToEo(f) {
  const eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; f >>= 1; s += eo[i]; }
  eo[11] = s % 2;
  return eo;
}
function sliceToEp(s) {
  const pos = [0, 0, 0, 0];
  let rem = s;
  for (let i = 3; i >= 0; i--) {
    let p = i;
    while (binom(p + 1, i + 1) <= rem) p++;
    pos[i] = p;
    rem -= binom(p, i + 1);
  }
  const ep = new Array(12);
  let si = 0, ni = 0;
  for (let i = 0; i < 12; i++) {
    if (si < 4 && pos[si] === i) { ep[i] = 8 + si; si++; }
    else { ep[i] = ni; ni++; }
  }
  return ep;
}
function unlehmer(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const a = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const c = (idx / f) | 0;
    idx -= c * f;
    a[i] = avail.splice(c, 1)[0];
  }
  return a;
}

// The slice coordinate is a combination rank: the solved slice (slice edges
// at positions 8,9,10,11) ranks 494, not 0.
const SLICE_SOLVED = 494;
// MOVE18[m]: cubie permutation of move m.
const MOVE18 = [];
for (let m = 0; m < 18; m++) {
  const st = identity();
  applyMove(st, m);
  MOVE18.push({ cp: st.cp, co: st.co, ep: st.ep, eo: st.eo });
}
// Phase-1 tables: twist/flip/slice under all 18 moves.
const TW = new Uint16Array(2187 * 18);
const FL = new Uint16Array(2048 * 18);
const SL = new Uint16Array(495 * 18);
// Phase-2 tables: corner perm / UD-edge perm / slice perm under the 10 G1 moves.
const CPM = new Uint16Array(40320 * 10);
const EPM = new Uint16Array(40320 * 10);
const SPM = new Uint16Array(24 * 10);

function buildMoveTables() {
  for (let t = 0; t < 2187; t++) {
    const co = twistToCo(t);
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      let nt = 0;
      for (let i = 0; i < 7; i++) nt += ((co[M.cp[i]] + M.co[i]) % 3) * POW3[i];
      TW[t * 18 + m] = nt;
    }
  }
  for (let f = 0; f < 2048; f++) {
    const eo = flipToEo(f);
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      let nf = 0;
      for (let i = 0; i < 11; i++) nf += ((eo[M.ep[i]] + M.eo[i]) % 2) * (1 << i);
      FL[f * 18 + m] = nf;
    }
  }
  for (let s = 0; s < 495; s++) {
    const ep = sliceToEp(s);
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      const nep = new Array(12);
      for (let i = 0; i < 12; i++) nep[i] = ep[M.ep[i]];
      SL[s * 18 + m] = sliceOf(nep);
    }
  }
  for (let c = 0; c < 40320; c++) {
    const cp = unlehmer(c, 8);
    for (let mi = 0; mi < 10; mi++) {
      const M = MOVE18[P2[mi]];
      const ncp = new Array(8);
      for (let i = 0; i < 8; i++) ncp[i] = cp[M.cp[i]];
      CPM[c * 10 + mi] = cpIdxOf(ncp);
    }
  }
  for (let e = 0; e < 40320; e++) {
    const u = unlehmer(e, 8);
    const ep = u.concat([8, 9, 10, 11]);
    for (let mi = 0; mi < 10; mi++) {
      const M = MOVE18[P2[mi]];
      const nep = new Array(12);
      for (let i = 0; i < 12; i++) nep[i] = ep[M.ep[i]];
      EPM[e * 10 + mi] = epIdxOf(nep);
    }
  }
  for (let s = 0; s < 24; s++) {
    const sp = unlehmer(s, 4);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + sp[0], 8 + sp[1], 8 + sp[2], 8 + sp[3]];
    for (let mi = 0; mi < 10; mi++) {
      const M = MOVE18[P2[mi]];
      const nep = new Array(12);
      for (let i = 0; i < 12; i++) nep[i] = ep[M.ep[i]];
      SPM[s * 10 + mi] = spIdxOf(nep);
    }
  }
}

// ---------- pruning tables (BFS at runtime) ----------
let TFPRUN; // 2187*2048: min moves to fix twist+flip
let SLPRUN; // 495: min moves to fix slice
let STPRUN; // 495*2187: min moves to fix slice+twist
let SFPRUN; // 495*2048: min moves to fix slice+flip
let SCPRUN; // 24*40320: min phase-2 moves to fix slice perm + corner perm
let SEPRUN; // 24*40320: min phase-2 moves to fix slice perm + UD-edge perm

function bfsFill(tab, n, next, start) {
  tab.fill(255);
  tab[start] = 0;
  const q = new Int32Array(n);
  let qh = 0, qt = 0;
  q[qt++] = start;
  while (qh < qt) {
    const idx = q[qh++];
    const d = tab[idx] + 1;
    for (let mi = 0; mi < next.moves; mi++) {
      const nidx = next.fn(idx, mi);
      if (tab[nidx] === 255) { tab[nidx] = d; q[qt++] = nidx; }
    }
  }
}

function buildPruningTables() {
  TFPRUN = new Uint8Array(2187 * 2048);
  bfsFill(TFPRUN, 2187 * 2048, {
    moves: 18,
    fn: (idx, m) => TW[((idx / 2048) | 0) * 18 + m] * 2048 + FL[(idx % 2048) * 18 + m],
  }, 0);
  SLPRUN = new Uint8Array(495);
  bfsFill(SLPRUN, 495, { moves: 18, fn: (idx, m) => SL[idx * 18 + m] }, SLICE_SOLVED);
  STPRUN = new Uint8Array(495 * 2187);
  bfsFill(STPRUN, 495 * 2187, {
    moves: 18,
    fn: (idx, m) => SL[((idx / 2187) | 0) * 18 + m] * 2187 + TW[(idx % 2187) * 18 + m],
  }, SLICE_SOLVED * 2187 + 0);
  SFPRUN = new Uint8Array(495 * 2048);
  bfsFill(SFPRUN, 495 * 2048, {
    moves: 18,
    fn: (idx, m) => SL[((idx / 2048) | 0) * 18 + m] * 2048 + FL[(idx % 2048) * 18 + m],
  }, SLICE_SOLVED * 2048 + 0);
  SCPRUN = new Uint8Array(24 * 40320);
  bfsFill(SCPRUN, 24 * 40320, {
    moves: 10,
    fn: (idx, mi) => SPM[((idx / 40320) | 0) * 10 + mi] * 40320 + CPM[(idx % 40320) * 10 + mi],
  }, 0);
  SEPRUN = new Uint8Array(24 * 40320);
  bfsFill(SEPRUN, 24 * 40320, {
    moves: 10,
    fn: (idx, mi) => SPM[((idx / 40320) | 0) * 10 + mi] * 40320 + EPM[(idx % 40320) * 10 + mi],
  }, 0);
}

// ---------- search ----------
let nodes = 0;          // nodes spent on the current cube
let nodeLimit = 0;      // hard stop for the current cube (deterministic)
let p1Prefixes = [];    // collected phase-1 prefixes (arrays of move numbers)
let p1Cap = 0;          // stop collecting after this many prefixes
let p1NodeCap = 0;      // stop collecting phase-1 prefixes after this many nodes
const path1 = [];       // phase-1 DFS path
const path2 = [];       // phase-2 DFS path

// Phase-1 IDA* at exact depth. Returns 1 = stop (cap reached / prefix found
// and cap reached), 0 = exhausted, 2 = node budget out.
function dfsP1(tw, fl, sl, depth, lastFace) {
  nodes++;
  if (nodes > nodeLimit) return 2;
  if (depth === 0) {
    if (tw === 0 && fl === 0 && sl === SLICE_SOLVED) {
      p1Prefixes.push(path1.slice());
      return p1Prefixes.length >= p1Cap ? 1 : 0;
    }
    return 0;
  }
  if (nodes > p1NodeCap && p1Prefixes.length > 0) return 1;
  const b = TFPRUN[tw * 2048 + fl];
  if (b > depth) return 0;
  if (SLPRUN[sl] > depth) return 0;
  if (STPRUN[sl * 2187 + tw] > depth) return 0;
  if (SFPRUN[sl * 2048 + fl] > depth) return 0;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    // Same-face only: opposite faces commute, but a minimal solution can
    // still need adjacent opposite-face moves (e.g. U D R2), so they must
    // stay in the search. Only same-face repeats are always mergeable.
    if (f === lastFace) continue;
    path1.push(m);
    const r = dfsP1(TW[tw * 18 + m], FL[fl * 18 + m], SL[sl * 18 + m], depth - 1, f);
    if (r === 0) path1.pop();
    else return r;
  }
  return 0;
}

// Phase-2 IDA* at exact depth. Returns 1 = solved, 0 = exhausted, 2 = budget out.
function dfsP2(cp, ep, sp, depth, lastFace) {
  nodes++;
  if (nodes > nodeLimit) return 2;
  if (depth === 0) return (cp === 0 && ep === 0 && sp === 0) ? 1 : 0;
  const b = SCPRUN[sp * 40320 + cp];
  const b2 = SEPRUN[sp * 40320 + ep];
  if ((b > b2 ? b : b2) > depth) return 0;
  for (let mi = 0; mi < 10; mi++) {
    const f = (P2[mi] / 3) | 0;
    if (f === lastFace) continue;
    path2.push(P2[mi]);
    const r = dfsP2(CPM[cp * 10 + mi], EPM[ep * 10 + mi], SPM[sp * 10 + mi], depth - 1, f);
    if (r === 0) path2.pop();
    else return r;
  }
  return 0;
}

// Minimal phase-2 length for the cube state reached by `prefix` (a list of
// move numbers), capped at `cap`. Returns the move list or null.
function solvePhase2(cube, prefix, cap) {
  const st = cloneSt(cube);
  for (const m of prefix) applyMove(st, m);
  const cp = cpIdxOf(st.cp), ep = epIdxOf(st.ep), sp = spIdxOf(st.ep);
  const lb = Math.max(SCPRUN[sp * 40320 + cp], SEPRUN[sp * 40320 + ep]);
  for (let d = lb; d <= cap; d++) {
    path2.length = 0;
    const r = dfsP2(cp, ep, sp, d, -1);
    if (r === 1) return path2.slice();
    if (r === 2) return null;
  }
  return null;
}

const PER_CUBE_NODES = 12000000;


// Collect phase-1 prefixes of exact length d1, spread over first moves:
// up to `perFirst` prefixes per first move, so the set is diverse instead of
// sharing one DFS opening. Fills p1Prefixes. Stops on node budget (returns 2).
function collectP1(tw0, fl0, sl0, d1, perFirst) {
  p1Prefixes = [];
  if (d1 === 0) {
    if (tw0 === 0 && fl0 === 0 && sl0 === SLICE_SOLVED) p1Prefixes.push([]);
    return 0;
  }
  p1NodeCap = nodeLimit; // budget enforced by nodeLimit alone here
  for (let m0 = 0; m0 < 18; m0++) {
    if (nodes > nodeLimit) return 2;
    p1Cap = p1Prefixes.length + perFirst;
    path1.length = 0;
    path1.push(m0);
    const r = dfsP1(TW[tw0 * 18 + m0], FL[fl0 * 18 + m0], SL[sl0 * 18 + m0], d1 - 1, (m0 / 3) | 0);
    if (r === 2) return 2;
  }
  return 0;
}

// Try phase 2 on each prefix (deduped via `tried`), keeping the shortest
// total in `best`. Prefixes are tried in order of their phase-2 lower bound,
// so a short phase 2 is found first and the cap tightens early for the rest.
function tryPrefixes(cube, prefixes, d1, best, tried) {
  const scored = [];
  for (const prefix of prefixes) {
    const key = prefix.join(',');
    if (tried.has(key)) continue;
    tried.add(key);
    const st = cloneSt(cube);
    for (const m of prefix) applyMove(st, m);
    const cp = cpIdxOf(st.cp), ep = epIdxOf(st.ep), sp = spIdxOf(st.ep);
    const lb2 = Math.max(SCPRUN[sp * 40320 + cp], SEPRUN[sp * 40320 + ep]);
    scored.push({ prefix, lb2 });
  }
  scored.sort((a, b) => a.lb2 - b.lb2);
  for (const { prefix, lb2 } of scored) {
    if (nodes > nodeLimit) break;
    if (best !== null && best.length <= 14) break;
    const p2cap = best === null ? 18 : best.length - d1 - 1;
    if (p2cap < 0) break;
    if (lb2 > p2cap) continue;
    const sol2 = solvePhase2(cube, prefix, p2cap);
    if (sol2 !== null) {
      const total = prefix.concat(sol2);
      if (best === null || total.length < best.length) best = total;
    }
  }
  return best;
}

function solveCube(cube) {
  nodes = 0;
  nodeLimit = PER_CUBE_NODES;
  const tw0 = twistOf(cube.co), fl0 = flipOf(cube.eo), sl0 = sliceOf(cube.ep);
  const lb1 = Math.max(TFPRUN[tw0 * 2048 + fl0], SLPRUN[sl0], STPRUN[sl0 * 2187 + tw0], SFPRUN[sl0 * 2048 + fl0]);
  let best = null; // move list
  const tried = new Set();
  // 1. Deepen phase 1 until prefixes exist at all.
  let d1min = -1;
  for (let d1 = lb1; d1 <= 14; d1++) {
    if (nodes > nodeLimit * 0.7) break;
    collectP1(tw0, fl0, sl0, d1, 50);
    if (p1Prefixes.length > 0) { d1min = d1; break; }
  }
  if (d1min < 0) {
    // Budget out before any prefix: single-prefix fallback at deeper depths.
    for (let d1 = lb1; d1 <= 14 && best === null; d1++) {
      p1Prefixes = [];
      p1Cap = 1;
      p1NodeCap = nodeLimit;
      path1.length = 0;
      dfsP1(tw0, fl0, sl0, d1, -1);
      best = tryPrefixes(cube, p1Prefixes, d1, best, tried);
    }
    return best === null ? [] : best;
  }
  // 2. Phase 2 on the minimal-depth prefixes.
  best = tryPrefixes(cube, p1Prefixes, d1min, best, tried);
  // 3. Improvement passes: deeper phase 1 (often much shorter phase 2),
  // then a wider net at the minimal depth if budget remains.
  for (let d1 = d1min + 1; d1 <= d1min + 6 && d1 <= 14; d1++) {
    if (best !== null && best.length <= 14) break;
    if (nodes > nodeLimit * 0.9) break;
    collectP1(tw0, fl0, sl0, d1, 80);
    if (p1Prefixes.length === 0) continue;
    best = tryPrefixes(cube, p1Prefixes, d1, best, tried);
  }
  if (best !== null && best.length > 16 && nodes < nodeLimit * 0.7) {
    collectP1(tw0, fl0, sl0, d1min, 150);
    best = tryPrefixes(cube, p1Prefixes, d1min, best, tried);
  }
  if (best !== null && best.length > 17 && nodes < nodeLimit * 0.6 && d1min + 1 <= 14) {
    collectP1(tw0, fl0, sl0, d1min + 1, 150);
    best = tryPrefixes(cube, p1Prefixes, d1min + 1, best, tried);
  }
  return best === null ? [] : best;
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------- main ----------
buildMoveTables();
buildPruningTables();

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const s = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = fromFacelets(s);
  const sol = cube === null ? [] : solveCube(cube);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), sol.map(moveName).join(' ') + '\n');
}
