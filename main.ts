// Rubik's Cube Solver — Kociemba two-phase dengan IDA* anytime + anggaran node.
//
// Strategi:
//  - Tabel gerak koordinat + tabel pruning dibangun BFS di memori saat startup
//    (typed arrays, tanpa file tabel, repo tetap kecil).
//  - Pencarian: iterative deepening atas total kedalaman D. Phase-1 DFS memakai
//    pruning max(twist x slice, flip x slice); begitu state masuk subgroup
//    phase-2, phase-2 diselesaikan dengan IDA* sendiri (pruning corner x
//    sliceSorted dan edge x sliceSorted). D pertama yang menghasilkan solusi
//    memberi solusi terpendek untuk arah itu.
//  - Trik invers: kubus invers juga diselesaikan; solusi dibalik dan diambil
//    yang terpendek.
//  - DETERMINISTIK TOTAL: tidak ada Date.now / performance.now / Math.random.
//    Semua batas berupa anggaran NODE (hitungan ekspansi) yang tetap, dengan
//    rollover: sisa anggaran kubus yang cepat selesai pindah ke kubus berikut.
//
// Kontrak I/O:
//  - Baca env MAKEFUN_INPUT_DIR (default '/input') dan MAKEFUN_OUTPUT_DIR
//    (default '/output'). Untuk tiap direktori instance (urut nama): baca
//    <input>/<id>/cube.txt (54 huruf facelet urutan Kociemba U,R,F,D,L,B),
//    tulis <output>/<id>/solution.txt berisi token gerak dipisah spasi
//    (metrik half-turn: U, U2, U' masing-masing 1 langkah).

import { readdirSync, readFileSync, mkdirSync, writeFileSync } from "node:fs";
import { join } from "node:path";

// ---------------------------------------------------------------------------
// Konstanta dasar
// ---------------------------------------------------------------------------

const FACE_LETTERS = "URFDLB"; // indeks wajah: U=0 R=1 F=2 D=3 L=4 B=5

// Indeks sudut: URF=0 UFL=1 ULB=2 UBR=3 DFR=4 DLF=5 DBL=6 DRB=7
// Indeks tepi : UR=0 UF=1 UL=2 UB=3 DR=4 DF=5 DL=6 DB=7 FR=8 FL=9 BL=10 BR=11

// Tabel gerak dasar (quarter turn searah jarum jam) representasi cubie,
// konvensi Kociemba: setelah gerak, posisi i diisi cubie cp[i], dan orientasi
// posisi i bertambah co[i] (sudut) / eo[i] (tepi).
const BASE_CP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const BASE_CO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
const BASE_EP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const BASE_EO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

// Facelet tiap sudut (indeks 0..53 dalam urutan U1..U9,R1..R9,F1..F9,D1..D9,
// L1..L9,B1..B9) dan warna asal tiap cubie sudut.
const CORNER_FACELET: number[][] = [
  [8, 9, 20], // URF
  [6, 18, 38], // UFL
  [0, 36, 47], // ULB
  [2, 45, 11], // UBR
  [29, 26, 15], // DFR
  [27, 44, 24], // DLF
  [33, 53, 42], // DBL
  [35, 17, 51], // DRB
];
const CORNER_COLOR: string[][] = [
  ["U", "R", "F"],
  ["U", "F", "L"],
  ["U", "L", "B"],
  ["U", "B", "R"],
  ["D", "F", "R"],
  ["D", "L", "F"],
  ["D", "B", "L"],
  ["D", "R", "B"],
];
// Facelet tiap tepi dan warna asalnya.
const EDGE_FACELET: number[][] = [
  [5, 10], // UR
  [7, 19], // UF
  [3, 37], // UL
  [1, 46], // UB
  [32, 16], // DR
  [28, 25], // DF
  [30, 43], // DL
  [34, 52], // DB
  [23, 12], // FR
  [21, 41], // FL
  [50, 39], // BL
  [48, 14], // BR
];
const EDGE_COLOR: string[][] = [
  ["U", "R"],
  ["U", "F"],
  ["U", "L"],
  ["U", "B"],
  ["D", "R"],
  ["D", "F"],
  ["D", "L"],
  ["D", "B"],
  ["F", "R"],
  ["F", "L"],
  ["B", "L"],
  ["B", "R"],
];

// ---------------------------------------------------------------------------
// Representasi cubie dan komposisi gerak
// ---------------------------------------------------------------------------

type Cubie = { cp: number[]; co: number[]; ep: number[]; eo: number[] };

function identityCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// Terapkan gerak b SETELAH state a (a dulu, lalu b): hasil.cp[i] = a.cp[b.cp[i]].
function composeCubie(a: Cubie, b: Cubie): Cubie {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// Tabel 18 gerak: indeks gerak = wajah*3 + power (0=searah, 1=setengah, 2=lawan).
const MOVE_CP: number[][] = [];
const MOVE_CO: number[][] = [];
const MOVE_EP: number[][] = [];
const MOVE_EO: number[][] = [];
{
  for (let f = 0; f < 6; f++) {
    const q: Cubie = {
      cp: BASE_CP[f].slice(),
      co: BASE_CO[f].slice(),
      ep: BASE_EP[f].slice(),
      eo: BASE_EO[f].slice(),
    };
    const h = composeCubie(q, q);
    const t = composeCubie(h, q);
    const powers = [q, h, t];
    for (let p = 0; p < 3; p++) {
      MOVE_CP.push(powers[p].cp);
      MOVE_CO.push(powers[p].co);
      MOVE_EP.push(powers[p].ep);
      MOVE_EO.push(powers[p].eo);
    }
  }
}

const ALL_MOVES: number[] = [];
for (let m = 0; m < 18; m++) ALL_MOVES.push(m);
// Gerak yang sah di phase-2: U/D bebas, wajah lain hanya setengah putar.
const P2_MOVES: number[] = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];

function applyMoveToCubie(s: Cubie, m: number): Cubie {
  const mc = MOVE_CP[m];
  const mo = MOVE_CO[m];
  const me = MOVE_EP[m];
  const eo = MOVE_EO[m];
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  const ep = new Array<number>(12);
  const eo2 = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = s.cp[mc[i]];
    co[i] = (s.co[mc[i]] + mo[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = s.ep[me[i]];
    eo2[i] = (s.eo[me[i]] + eo[i]) % 2;
  }
  return { cp, co, ep, eo: eo2 };
}

function applyMovesToCubie(s: Cubie, moves: number[]): Cubie {
  let cur = s;
  for (const m of moves) cur = applyMoveToCubie(cur, m);
  return cur;
}

function isSolvedCubie(s: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (s.cp[i] !== i || s.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (s.ep[i] !== i || s.eo[i] !== 0) return false;
  return true;
}

// Invers state: solusi untuk kubus invers, dibalik, adalah solusi kubus asal.
function invertCubie(s: Cubie): Cubie {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    cp[s.cp[i]] = i;
    co[s.cp[i]] = (3 - s.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[s.ep[i]] = i;
    eo[s.ep[i]] = s.eo[i];
  }
  return { cp, co, ep, eo };
}

function invertMove(m: number): number {
  const f = (m / 3) | 0;
  const p = m % 3;
  const pi = p === 1 ? 1 : p === 0 ? 2 : 0;
  return f * 3 + pi;
}

function invertMoveSeq(moves: number[]): number[] {
  const out: number[] = [];
  for (let i = moves.length - 1; i >= 0; i--) out.push(invertMove(moves[i]));
  return out;
}

// ---------------------------------------------------------------------------
// Parsing facelet -> cubie
// ---------------------------------------------------------------------------

function parseCube(facelets: string): Cubie {
  const cp = new Array<number>(8).fill(0);
  const co = new Array<number>(8).fill(0);
  const ep = new Array<number>(12).fill(0);
  const eo = new Array<number>(12).fill(0);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    for (let k = 0; k < 3; k++) {
      const c = facelets[CORNER_FACELET[i][k]];
      if (c === "U" || c === "D") {
        ori = k;
        break;
      }
    }
    const col1 = facelets[CORNER_FACELET[i][ori]];
    const col2 = facelets[CORNER_FACELET[i][(ori + 1) % 3]];
    for (let j = 0; j < 8; j++) {
      if (CORNER_COLOR[j][0] === col1 && CORNER_COLOR[j][1] === col2) {
        cp[i] = j;
        break;
      }
    }
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = facelets[EDGE_FACELET[i][0]];
    const b = facelets[EDGE_FACELET[i][1]];
    for (let j = 0; j < 12; j++) {
      if (EDGE_COLOR[j][0] === a && EDGE_COLOR[j][1] === b) {
        ep[i] = j;
        eo[i] = 0;
        break;
      }
      if (EDGE_COLOR[j][0] === b && EDGE_COLOR[j][1] === a) {
        ep[i] = j;
        eo[i] = 1;
        break;
      }
    }
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Koordinat
// ---------------------------------------------------------------------------

const FACT: number[] = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function permRank(a: number[]): number {
  let rank = 0;
  const n = a.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    rank += c * FACT[n - 1 - i];
  }
  return rank;
}

function permUnrank(rank: number, n: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out: number[] = [];
  let r = rank;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = Math.floor(r / f);
    r -= idx * f;
    out.push(avail.splice(idx, 1)[0]);
  }
  return out;
}

function twistOf(co: number[]): number {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}

function coOfTwist(t: number): number[] {
  const co = new Array<number>(8).fill(0);
  let s = 0;
  let x = t;
  for (let i = 6; i >= 0; i--) {
    co[i] = x % 3;
    s += co[i];
    x = Math.floor(x / 3);
  }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}

function flipOf(eo: number[]): number {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + eo[i];
  return f;
}

function eoOfFlip(f: number): number[] {
  const eo = new Array<number>(12).fill(0);
  let s = 0;
  let x = f;
  for (let i = 10; i >= 0; i--) {
    eo[i] = x % 2;
    s += eo[i];
    x = Math.floor(x / 2);
  }
  eo[11] = s % 2;
  return eo;
}

// Koordinat slice: himpunan posisi yang ditempati 4 tepi slice (FR,FL,BL,BR =
// tepi 8..11). Diindeks lewat daftar semua masker 12-bit berpopcount 4 yang
// terurut menaik + peta masker -> rank, jadi rank/unrank konsisten konstruksi.
const SLICE_LIST: number[] = [];
const SLICE_RANK = new Map<number, number>();
{
  for (let mask = 0; mask < 4096; mask++) {
    let bits = 0;
    let x = mask;
    while (x) {
      bits += x & 1;
      x >>= 1;
    }
    if (bits === 4) {
      SLICE_RANK.set(mask, SLICE_LIST.length);
      SLICE_LIST.push(mask);
    }
  }
}
const SLICE_N = 495;
const SLICE_SOLVED_MASK = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11);
const SLICE_SOLVED = SLICE_RANK.get(SLICE_SOLVED_MASK) as number;

function sliceOf(ep: number[]): number {
  let mask = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) mask |= 1 << i;
  return SLICE_RANK.get(mask) as number;
}

function phase2Coords(s: Cubie): { c: number; e: number; ss: number } {
  return {
    c: permRank(s.cp),
    e: permRank(s.ep.slice(0, 8)),
    ss: permRank(s.ep.slice(8).map((x) => x - 8)),
  };
}

// ---------------------------------------------------------------------------
// Tabel gerak koordinat (dibangun dari state representatif)
// ---------------------------------------------------------------------------

const TWIST_N = 2187;
const FLIP_N = 2048;
const CORNER_N = 40320;
const EDGE_N = 40320;
const SS_N = 24;

const TWIST_MOVE = new Int32Array(TWIST_N * 18);
const FLIP_MOVE = new Int32Array(FLIP_N * 18);
const SLICE_MOVE = new Int32Array(SLICE_N * 18);
const CORNER_MOVE = new Int32Array(CORNER_N * 18);
const EDGE_MOVE = new Int32Array(EDGE_N * 18);
const SS_MOVE = new Int32Array(SS_N * 18);

function buildMoveTables(): void {
  const idc = identityCubie();
  for (let t = 0; t < TWIST_N; t++) {
    const st: Cubie = { cp: idc.cp.slice(), co: coOfTwist(t), ep: idc.ep.slice(), eo: idc.eo.slice() };
    for (let m = 0; m < 18; m++) {
      TWIST_MOVE[t * 18 + m] = twistOf(applyMoveToCubie(st, m).co);
    }
  }
  for (let f = 0; f < FLIP_N; f++) {
    const st: Cubie = { cp: idc.cp.slice(), co: idc.co.slice(), ep: idc.ep.slice(), eo: eoOfFlip(f) };
    for (let m = 0; m < 18; m++) {
      FLIP_MOVE[f * 18 + m] = flipOf(applyMoveToCubie(st, m).eo);
    }
  }
  for (let s = 0; s < SLICE_N; s++) {
    const mask = SLICE_LIST[s];
    for (let m = 0; m < 18; m++) {
      const me = MOVE_EP[m];
      let nm = 0;
      for (let i = 0; i < 12; i++) if (mask & (1 << me[i])) nm |= 1 << i;
      SLICE_MOVE[s * 18 + m] = SLICE_RANK.get(nm) as number;
    }
  }
  // Tabel phase-2 hanya diisi untuk gerak phase-2 (gerak lain tidak dipakai).
  for (let c = 0; c < CORNER_N; c++) {
    const st: Cubie = { cp: permUnrank(c, 8), co: idc.co.slice(), ep: idc.ep.slice(), eo: idc.eo.slice() };
    for (const m of P2_MOVES) {
      CORNER_MOVE[c * 18 + m] = permRank(applyMoveToCubie(st, m).cp);
    }
  }
  for (let e = 0; e < EDGE_N; e++) {
    const ep = permUnrank(e, 8).concat([8, 9, 10, 11]);
    const st: Cubie = { cp: idc.cp.slice(), co: idc.co.slice(), ep, eo: idc.eo.slice() };
    for (const m of P2_MOVES) {
      EDGE_MOVE[e * 18 + m] = permRank(applyMoveToCubie(st, m).ep.slice(0, 8));
    }
  }
  for (let ss = 0; ss < SS_N; ss++) {
    const p = permUnrank(ss, 4);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + p[0], 8 + p[1], 8 + p[2], 8 + p[3]];
    const st: Cubie = { cp: idc.cp.slice(), co: idc.co.slice(), ep, eo: idc.eo.slice() };
    for (const m of P2_MOVES) {
      const ne = applyMoveToCubie(st, m).ep;
      SS_MOVE[ss * 18 + m] = permRank([ne[8] - 8, ne[9] - 8, ne[10] - 8, ne[11] - 8]);
    }
  }
}

// ---------------------------------------------------------------------------
// Tabel pruning (BFS dari state terpecahkan)
// ---------------------------------------------------------------------------

function buildPrune(
  size: number,
  start: number,
  step: (idx: number, m: number) => number,
  moves: number[]
): Int8Array {
  const dist = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  let qh = 0;
  let qt = 0;
  dist[start] = 0;
  queue[qt++] = start;
  while (qh < qt) {
    const cur = queue[qh++];
    const d = dist[cur] + 1;
    for (const m of moves) {
      const nx = step(cur, m);
      if (dist[nx] === -1) {
        dist[nx] = d;
        queue[qt++] = nx;
      }
    }
  }
  return dist;
}

let PRUNE_TS: Int8Array; // twist x slice, phase-1
let PRUNE_FS: Int8Array; // flip x slice, phase-1
let PRUNE_CP: Int8Array; // cornerPerm x sliceSorted, phase-2
let PRUNE_EP: Int8Array; // edgePerm x sliceSorted, phase-2

function buildPruneTables(): void {
  PRUNE_TS = buildPrune(
    TWIST_N * SLICE_N,
    SLICE_SOLVED,
    (idx, m) => {
      const t = (idx / SLICE_N) | 0;
      const s = idx % SLICE_N;
      return TWIST_MOVE[t * 18 + m] * SLICE_N + SLICE_MOVE[s * 18 + m];
    },
    ALL_MOVES
  );
  PRUNE_FS = buildPrune(
    FLIP_N * SLICE_N,
    SLICE_SOLVED,
    (idx, m) => {
      const f = (idx / SLICE_N) | 0;
      const s = idx % SLICE_N;
      return FLIP_MOVE[f * 18 + m] * SLICE_N + SLICE_MOVE[s * 18 + m];
    },
    ALL_MOVES
  );
  PRUNE_CP = buildPrune(
    CORNER_N * SS_N,
    0,
    (idx, m) => {
      const c = (idx / SS_N) | 0;
      const ss = idx % SS_N;
      return CORNER_MOVE[c * 18 + m] * SS_N + SS_MOVE[ss * 18 + m];
    },
    P2_MOVES
  );
  PRUNE_EP = buildPrune(
    EDGE_N * SS_N,
    0,
    (idx, m) => {
      const e = (idx / SS_N) | 0;
      const ss = idx % SS_N;
      return EDGE_MOVE[e * 18 + m] * SS_N + SS_MOVE[ss * 18 + m];
    },
    P2_MOVES
  );
}

// ---------------------------------------------------------------------------
// Pencarian
// ---------------------------------------------------------------------------

type Ctx = { used: number; budget: number; over: boolean };

function oppositeFace(f: number): number {
  return (f + 3) % 6;
}

// Aturan pemangkas urutan gerak yang aman (gerak wajah sama selalu bisa
// digabung; gerak wajah berlawanan saling komutatif sehingga urutan kanonik
// menaik cukup diperiksa sekali).
function moveAllowed(face: number, prevFace: number): boolean {
  if (prevFace < 0) return true;
  if (face === prevFace) return false;
  if (face === oppositeFace(prevFace) && face < prevFace) return false;
  return true;
}

// IDA* phase-2: cari penyelesaian terpendek (<= maxDepth) dari koordinat
// phase-2 yang diberikan. Mengembalikan daftar gerak atau null.
function solvePhase2(
  c0: number,
  e0: number,
  ss0: number,
  maxDepth: number,
  ctx: Ctx
): number[] | null {
  const h0 = Math.max(PRUNE_CP[c0 * SS_N + ss0], PRUNE_EP[e0 * SS_N + ss0]);
  for (let d = h0; d <= maxDepth; d++) {
    const path: number[] = [];
    const res = dfs2(c0, e0, ss0, d, -1, path, ctx);
    if (res !== null) return res;
    if (ctx.over) return null;
  }
  return null;
}

function dfs2(
  c: number,
  e: number,
  ss: number,
  rem: number,
  prevFace: number,
  path: number[],
  ctx: Ctx
): number[] | null {
  ctx.used++;
  if (ctx.used > ctx.budget) {
    ctx.over = true;
    return null;
  }
  const h = Math.max(PRUNE_CP[c * SS_N + ss], PRUNE_EP[e * SS_N + ss]);
  if (h > rem) return null;
  if (h === 0) return path.slice(); // kedua tabel 0 hanya di state terpecahkan
  if (rem === 0) return null;
  for (const m of P2_MOVES) {
    const face = (m / 3) | 0;
    if (!moveAllowed(face, prevFace)) continue;
    path.push(m);
    const res = dfs2(
      CORNER_MOVE[c * 18 + m],
      EDGE_MOVE[e * 18 + m],
      SS_MOVE[ss * 18 + m],
      rem - 1,
      face,
      path,
      ctx
    );
    if (res !== null) return res;
    path.pop();
    if (ctx.over) return null;
  }
  return null;
}

// Batas panjang solusi yang masih berguna pada pencarian utama: solusi
// total > 21 langkah kalah dari baseline house, jadi tidak dicari.
const MAX_TOTAL_MAIN = 21;
// Kedalaman phase-1 maksimum pada enumerasi klasik.
const MAX_D1_MAIN = 12;

// Penampung solusi terbaik selama enumerasi phase-1 satu arah (dibagi
// lewat referensi agar setiap node subgroup bisa memperbaruinya).
type BestHolder = { best: number[] | null };

// DFS enumerasi phase-1 klasik: kunjungi SEMUA jalur sepanjang TEPAT d1
// yang berakhir di subgroup (twist=0, flip=0, slice=SLICE_SOLVED), dipangkas
// tabel pruning phase-1. Di tiap node subgroup, phase-2 dicoba dan
// holder.best diperbarui bila totalnya lebih pendek dari yang sudah ada.
// State cubie penuh untuk handoff phase-2 diperoleh dengan memutar ulang
// path dari state awal (murah, jarang terjadi).
function dfs1Enum(
  start: Cubie,
  twist: number,
  flip: number,
  slice: number,
  d1: number,
  depth: number,
  prevFace: number,
  path: number[],
  ctx: Ctx,
  holder: BestHolder
): void {
  ctx.used++;
  if (ctx.used > ctx.budget) {
    ctx.over = true;
    return;
  }
  const rem = d1 - depth;
  const h1 = Math.max(
    PRUNE_TS[twist * SLICE_N + slice],
    PRUNE_FS[flip * SLICE_N + slice]
  );
  if (h1 > rem) return;
  if (rem === 0) {
    if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) {
      const state = applyMovesToCubie(start, path);
      const pc = phase2Coords(state);
      const h2 = Math.max(
        PRUNE_CP[pc.c * SS_N + pc.ss],
        PRUNE_EP[pc.e * SS_N + pc.ss]
      );
      const bestLen = holder.best ? holder.best.length : 99;
      if (d1 + h2 >= bestLen) return;
      if (d1 + h2 > MAX_TOTAL_MAIN) return;
      const cap =
        Math.min(MAX_TOTAL_MAIN, holder.best ? holder.best.length - 1 : MAX_TOTAL_MAIN) - d1;
      if (cap < h2) return;
      const p2 = solvePhase2(pc.c, pc.e, pc.ss, cap, ctx);
      if (p2 !== null && d1 + p2.length < (holder.best ? holder.best.length : 99)) {
        holder.best = path.concat(p2);
      }
    }
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (!moveAllowed(face, prevFace)) continue;
    path.push(m);
    dfs1Enum(
      start,
      TWIST_MOVE[twist * 18 + m],
      FLIP_MOVE[flip * 18 + m],
      SLICE_MOVE[slice * 18 + m],
      d1,
      depth + 1,
      face,
      path,
      ctx,
      holder
    );
    path.pop();
    if (ctx.over) return;
  }
}

// Pencarian utama satu arah: skema two-phase klasik. Untuk kedalaman
// phase-1 d1 yang menaik (dari batas bawah h1 sampai MAX_D1_MAIN), semua
// jalur phase-1 sepanjang tepat d1 dienumerasi SEKALI (tanpa pengulangan
// awalan antar-kedalaman seperti iterative deepening atas kedalaman
// total), dan solusi total terpendek yang ditemukan dikembalikan.
function searchTotal(state: Cubie, ctx: Ctx): number[] | null {
  const twist = twistOf(state.co);
  const flip = flipOf(state.eo);
  const slice = sliceOf(state.ep);
  const h1 = Math.max(
    PRUNE_TS[twist * SLICE_N + slice],
    PRUNE_FS[flip * SLICE_N + slice]
  );
  const holder: BestHolder = { best: null };
  for (let d1 = h1; d1 <= MAX_D1_MAIN; d1++) {
    if (holder.best !== null && d1 >= holder.best.length) break;
    if (d1 > MAX_TOTAL_MAIN) break;
    const path: number[] = [];
    dfs1Enum(state, twist, flip, slice, d1, 0, -1, path, ctx, holder);
    if (ctx.over) break;
  }
  return holder.best;
}

// ==== SOLVE ORCHESTRATION: verifikasi internal + fallback wajib ====

// Verifikasi murah sebelum solusi ditulis: terapkan solusi ke state awal
// secara internal dan pastikan kubus benar-benar terpecahkan.
function verifySolution(state: Cubie, moves: number[]): boolean {
  return isSolvedCubie(applyMovesToCubie(state, moves));
}

// DFS phase-1 versi rakus untuk fallback: berhenti di state subgroup PERTAMA
// yang ditemukan (bukan yang terpendek), dibatasi kedalaman fase-1.
function dfs1First(
  twist: number,
  flip: number,
  slice: number,
  rem: number,
  prevFace: number,
  path: number[],
  ctx: Ctx
): boolean {
  ctx.used++;
  if (ctx.used > ctx.budget) {
    ctx.over = true;
    return false;
  }
  if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) return true;
  const h1 = Math.max(
    PRUNE_TS[twist * SLICE_N + slice],
    PRUNE_FS[flip * SLICE_N + slice]
  );
  if (h1 > rem || rem === 0) return false;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (!moveAllowed(face, prevFace)) continue;
    path.push(m);
    const ok = dfs1First(
      TWIST_MOVE[twist * 18 + m],
      FLIP_MOVE[flip * 18 + m],
      SLICE_MOVE[slice * 18 + m],
      rem - 1,
      face,
      path,
      ctx
    );
    if (ok) return true;
    path.pop();
    if (ctx.over) return false;
  }
  return false;
}

// FALLBACK: two-phase first-solution klasik. Selalu mengembalikan solusi valid
// (<= sekitar 22-26 langkah) selama anggaran darurat cukup; dipakai hanya bila
// pencarian utama kehabisan anggaran. Setiap kubus WAJIB terjawab — kubus
// kosong bernilai 0 dan menggugurkan kelayakan hadiah.
function fallbackSolve(state: Cubie, ctx: Ctx): number[] | null {
  const twist = twistOf(state.co);
  const flip = flipOf(state.eo);
  const slice = sliceOf(state.ep);
  for (const cap1 of [12, 14, 16]) {
    const path: number[] = [];
    const ok = dfs1First(twist, flip, slice, cap1, -1, path, ctx);
    if (!ok) {
      if (ctx.over) return null;
      continue;
    }
    const mid = applyMovesToCubie(state, path);
    const pc = phase2Coords(mid);
    const p2 = solvePhase2(pc.c, pc.e, pc.ss, 20, ctx);
    if (p2 !== null) return path.concat(p2);
    if (ctx.over) return null;
  }
  return null;
}

let cubeUsedNodes = 0;

// Urutan upaya per kubus (semua kandidat diverifikasi internal sebelum
// diterima; arah invers dicoba untuk memperpendek dan sebagai cadangan):
//  1. pencarian utama arah normal (terpendek dalam anggaran),
//  2. pencarian utama arah invers dengan sisa anggaran -> dibalik,
//  3. fallback first-solution arah normal (anggaran darurat tetap),
//  4. fallback arah invers -> dibalik.
// Anggaran darurat bersifat tetap per kubus agar perilaku deterministik.
const EMERGENCY_NODES = 600000;

function solveCube(state: Cubie, budgetNodes: number): number[] {
  const ctx: Ctx = { used: 0, budget: budgetNodes, over: false };
  let best: number[] | null = null;

  const cand = searchTotal(state, ctx);
  if (cand !== null && verifySolution(state, cand)) best = cand;

  if (!ctx.over) {
    const inv = invertCubie(state);
    const solInv = searchTotal(inv, ctx);
    if (solInv !== null) {
      const candInv = invertMoveSeq(solInv);
      if (verifySolution(state, candInv)) {
        if (best === null || candInv.length < best.length) best = candInv;
      }
    }
  }

  if (best === null) {
    const ectx: Ctx = { used: 0, budget: EMERGENCY_NODES, over: false };
    const fb = fallbackSolve(state, ectx);
    ctx.used += ectx.used;
    if (fb !== null && verifySolution(state, fb)) {
      best = fb;
    } else {
      const ectx2: Ctx = { used: 0, budget: EMERGENCY_NODES, over: false };
      const inv = invertCubie(state);
      const fbInv = fallbackSolve(inv, ectx2);
      ctx.used += ectx2.used;
      if (fbInv !== null) {
        const candFb = invertMoveSeq(fbInv);
        if (verifySolution(state, candFb)) best = candFb;
      }
    }
  }

  cubeUsedNodes = ctx.used;
  return best === null ? [] : best;
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

const BASE_NODES_PER_CUBE = 10000000;

function moveToken(m: number): string {
  const f = (m / 3) | 0;
  const p = m % 3;
  return FACE_LETTERS[f] + (p === 0 ? "" : p === 1 ? "2" : "'");
}

function main(): void {
  buildMoveTables();
  buildPruneTables();
  const inDir = process.env.MAKEFUN_INPUT_DIR || "/input";
  const outDir = process.env.MAKEFUN_OUTPUT_DIR || "/output";
  const entries = readdirSync(inDir, { withFileTypes: true });
  const ids = entries
    .filter((e) => e.isDirectory())
    .map((e) => e.name)
    .sort();
  let carry = 0;
  for (const id of ids) {
    const raw = readFileSync(join(inDir, id, "cube.txt"), "utf8");
    const facelets = raw.replace(/\s+/g, "");
    const state = parseCube(facelets);
    const budget = BASE_NODES_PER_CUBE + carry;
    const sol = solveCube(state, budget);
    const leftover = budget - cubeUsedNodes;
    carry = leftover > 0 ? leftover : 0;
    mkdirSync(join(outDir, id), { recursive: true });
    writeFileSync(join(outDir, id, "solution.txt"), sol.map(moveToken).join(" "));
  }
}

main();
