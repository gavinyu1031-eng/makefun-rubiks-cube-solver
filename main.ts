// Rubik's Cube solver for make.fun's rubiks-cube-solver-01: a multi-view two-phase solver
// with a premove (neighbour) attack as its final stage.
//
// The cubie model, the two-phase coordinates, move tables, pruning tables and the core IDA* search are
// adapted from make.fun's house baseline "two-phase 1.0.0" (baselines/two-phase/ in the competition kit),
// which is itself derived from cubejs 1.3.2 (MIT; Copyright (c) 2013-2017 Petri Lehtinen
// <petri@digip.org>, Copyright (c) 2018 Ludovic Fernandez) -- see NOTICE in this repository.
//
// What is different from the baseline (and why it scores higher):
//   * The baseline takes the FIRST solution of at most 22 moves in ONE view of the cube. This solver
//     searches six views of every cube -- the three phase-1 axes (the cube as given, and the facelet
//     string re-expressed under two whole-cube rotations) times the cube and its inverse -- and keeps
//     deepening the target length (21, 20, 19, ... down to 15) across all views until a fixed,
//     deterministic node budget is spent. All budgeting is by node counts, never by the clock, so two
//     runs of the program on the same set produce byte-identical outputs.
//   * A final pass shortens each solution by merging same-face neighbours made adjacent by commuting
//     opposite-face moves (U<->D, R<->L, F<->B), which the raw two-phase output can contain.
//   * Stage C, the premove attack: two-phase decompositions plateau at 19-20 moves on hard cubes --
//     no view, traversal order or extra budget within reach changes that (a single view probed with
//     300M nodes finds nothing shorter). But a cube one move away is a different two-phase problem
//     whose tree may hold a shorter decomposition: for each of the 18 moves m, the solver searches
//     the neighbour cube C+m (and its inverse) for a solution of at most best-2 moves; prepending m
//     then solves C in best-1. Neighbours are tried in order of their phase-1 distance, each with a
//     small first-solution search, under their own deterministic node budgets.
//
// The program reads only /input (MAKEFUN_INPUT_DIR) and writes only /output (MAKEFUN_OUTPUT_DIR).
// It reads no clock, no environment and no network: its answers are a pure function of the input set.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ============================================================================
// Cubie cube (adapted from the kit's cube.mjs, cubejs-derived, MIT)
// ============================================================================

const FACES = 'URFDLB';

// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB and edges UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
const [URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB] = [0, 1, 2, 3, 4, 5, 6, 7];
const [UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const f9 = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f9('U', 9), f9('R', 1), f9('F', 3)], [f9('U', 7), f9('F', 1), f9('L', 3)],
  [f9('U', 1), f9('L', 1), f9('B', 3)], [f9('U', 3), f9('B', 1), f9('R', 3)],
  [f9('D', 3), f9('F', 9), f9('R', 7)], [f9('D', 1), f9('L', 9), f9('F', 7)],
  [f9('D', 7), f9('B', 9), f9('L', 7)], [f9('D', 9), f9('R', 9), f9('B', 7)],
];
const EDGE_FACELET = [
  [f9('U', 6), f9('R', 2)], [f9('U', 8), f9('F', 2)], [f9('U', 4), f9('L', 2)], [f9('U', 2), f9('B', 2)],
  [f9('D', 6), f9('R', 8)], [f9('D', 2), f9('F', 8)], [f9('D', 4), f9('L', 8)], [f9('D', 8), f9('B', 8)],
  [f9('F', 6), f9('R', 4)], [f9('F', 4), f9('L', 6)], [f9('B', 6), f9('L', 4)], [f9('B', 4), f9('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** The six face turns as cubie permutations and orientation changes (cubejs's Cube.moves, U R F D L B). */
const BASIC = Object.freeze([
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
]);

/** A cube in cubie form: cp, co (8 corners), ep, eo (12 edges). */
class Cube {
  constructor(o) {
    this.cp = o ? o.cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = o ? o.co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = o ? o.ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = o ? o.eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }

  clone() {
    return new Cube(this);
  }

  cornerMultiply(m) {
    const cp = new Array(8);
    const co = new Array(8);
    for (let to = 0; to < 8; to++) {
      const from = m.cp[to];
      cp[to] = this.cp[from];
      co[to] = (this.co[from] + m.co[to]) % 3;
    }
    this.cp = cp;
    this.co = co;
    return this;
  }

  edgeMultiply(m) {
    const ep = new Array(12);
    const eo = new Array(12);
    for (let to = 0; to < 12; to++) {
      const from = m.ep[to];
      ep[to] = this.ep[from];
      eo[to] = (this.eo[from] + m.eo[to]) % 2;
    }
    this.ep = ep;
    this.eo = eo;
    return this;
  }

  /** Applies move number `m` (face x 3 + power: power 0 a quarter turn, 1 a half, 2 a counter-quarter). */
  turn(m) {
    const face = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) this.cornerMultiply(face).edgeMultiply(face);
    return this;
  }

  apply(moves) {
    for (const m of moves) this.turn(m);
    return this;
  }

  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }

  /** The cube a facelet string names, or null when it names none a cube can be in. */
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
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
}

/** The name of move number m: U, U2, U', R, ... */
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ============================================================================
// Two-phase coordinates, move tables and pruning tables (adapted from the
// kit's twophase.mjs, cubejs-derived, MIT)
// ============================================================================

const Cnk = (n, k) => {
  if (n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) {
    s *= i;
    s /= j;
  }
  return s;
};
const factorial = (n) => {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
};
const rotateLeft = (a, l, r) => {
  const t = a[l];
  for (let i = l; i < r; i++) a[i] = a[i + 1];
  a[r] = t;
};
const rotateRight = (a, l, r) => {
  const t = a[r];
  for (let i = r; i > l; i--) a[i] = a[i - 1];
  a[l] = t;
};

/** cubejs's permutationIndex: {get(cube), set(cube, index)} for the cubies start..end of the corners or the edges. */
function permutationIndex(corners, start, end, fromEnd = false) {
  const maxOur = end - start;
  const maxB = factorial(maxOur + 1);
  const maxAll = corners ? 7 : 11;
  const name = corners ? 'cp' : 'ep';
  const our = new Array(maxOur + 1).fill(0);
  return {
    set(cube, index) {
      for (let i = 0; i <= maxOur; i++) our[i] = i + start;
      let b = index % maxB;
      let a = (index / maxB) | 0;
      const perm = cube[name];
      for (let i = 0; i <= maxAll; i++) perm[i] = -1;
      for (let j = 1; j <= maxOur; j++) {
        let k = b % (j + 1);
        b = (b / (j + 1)) | 0;
        while (k > 0) {
          rotateRight(our, 0, j);
          k--;
        }
      }
      let x = maxOur;
      if (fromEnd) {
        for (let j = 0; j <= maxAll; j++) {
          const c = Cnk(maxAll - j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[maxOur - x];
            a -= c;
            x--;
          }
        }
      } else {
        for (let j = maxAll; j >= 0; j--) {
          const c = Cnk(j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[x];
            a -= c;
            x--;
          }
        }
      }
      return cube;
    },
    get(cube) {
      const perm = cube[name];
      for (let i = 0; i <= maxOur; i++) our[i] = -1;
      let a = 0;
      let b = 0;
      let x = 0;
      if (fromEnd) {
        for (let j = maxAll; j >= 0; j--) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(maxAll - j, x + 1);
            our[maxOur - x] = perm[j];
            x++;
          }
        }
      } else {
        for (let j = 0; j <= maxAll; j++) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(j, x + 1);
            our[x] = perm[j];
            x++;
          }
        }
      }
      for (let j = maxOur; j >= 0; j--) {
        let k = 0;
        while (our[j] !== start + j) {
          rotateLeft(our, 0, j);
          k++;
        }
        b = (j + 1) * b + k;
      }
      return a * maxB + b;
    },
  };
}

const COORD = {
  twist: {
    set(cube, twist) {
      let parity = 0;
      for (let i = 6; i >= 0; i--) {
        const ori = twist % 3;
        twist = (twist / 3) | 0;
        cube.co[i] = ori;
        parity += ori;
      }
      cube.co[7] = (3 - (parity % 3)) % 3;
      return cube;
    },
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 6; i++) v = 3 * v + cube.co[i];
      return v;
    },
  },
  flip: {
    set(cube, flip) {
      let parity = 0;
      for (let i = 10; i >= 0; i--) {
        const ori = flip % 2;
        flip = (flip / 2) | 0;
        cube.eo[i] = ori;
        parity += ori;
      }
      cube.eo[11] = (2 - (parity % 2)) % 2;
      return cube;
    },
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 10; i++) v = 2 * v + cube.eo[i];
      return v;
    },
  },
  URFtoDLF: permutationIndex(true, 0, 5),
  URtoUL: permutationIndex(false, 0, 2),
  UBtoDF: permutationIndex(false, 3, 5),
  URtoDF: permutationIndex(false, 0, 5),
  FRtoBR: permutationIndex(false, 8, 11, true),
};

const cornerParity = (cube) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) s++;
  return s % 2;
};

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880;
const N_SLICE1 = 495;
const N_SLICE2 = 24;
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;
const N_URtoUL = 1320;
const N_UBtoDF = 1320;
const N_PARITY = 2;

const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

/** The moves allowed after a move of face f (no face twice running, opposite faces only in the order U D, R L, F B). */
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) if (last === 6 || (face !== last && face !== last - 3)) for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return Int8Array.from(out);
});
const NEXT2 = Array.from({ length: 7 }, (_, last) => Int8Array.from(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3))));

const T = {};

function moveTable(corners, coord, size) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  const apply = corners ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    COORD[coord].set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](BASIC[j]);
        table[i * 18 + j * 3 + k] = COORD[coord].get(cube);
      }
      cube[apply](BASIC[j]);
    }
  }
  return table;
}

function pruningTable(size, moves, next) {
  // Breadth-first distances from the solved coordinate, as the baseline's level scan computes
  // them, but with a queue: each state is expanded once instead of the array being rescanned at
  // every depth, which is most of the table-build time. The distances are the same.
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (const m of moves) {
      const j = next(i, m);
      if (table[j] === 255) {
        table[j] = d;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

/** Builds every table once. */
function initTables() {
  if (T.ready) return;
  T.twist = moveTable(true, 'twist', N_TWIST);
  T.flip = moveTable(false, 'flip', N_FLIP);
  T.FRtoBR = moveTable(false, 'FRtoBR', N_FRtoBR);
  T.URFtoDLF = moveTable(true, 'URFtoDLF', N_URFtoDLF);
  T.URtoDF = moveTable(false, 'URtoDF', N_URtoDF);
  T.URtoUL = moveTable(false, 'URtoUL', N_URtoUL);
  T.UBtoDF = moveTable(false, 'UBtoDF', N_UBtoDF);
  T.merge = new Int32Array(336 * 336);
  const a = new Cube();
  const b = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      let v = 0;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) {
            v = -1;
            break;
          }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = v === -1 ? -1 : COORD.URtoDF.get(b);
    }
  }
  const all = Array.from({ length: 18 }, (_, m) => m);
  T.sliceTwist = pruningTable(N_SLICE1 * N_TWIST, all, (i, m) => {
    const slice = i % N_SLICE1;
    const twist = (i / N_SLICE1) | 0;
    return T.twist[twist * 18 + m] * N_SLICE1 + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  T.sliceFlip = pruningTable(N_SLICE1 * N_FLIP, all, (i, m) => {
    const slice = i % N_SLICE1;
    const flip = (i / N_SLICE1) | 0;
    return T.flip[flip * 18 + m] * N_SLICE1 + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  T.sliceURFtoDLFParity = pruningTable(N_SLICE2 * N_URFtoDLF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = ((i / 2 / N_SLICE2) | 0);
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = pruningTable(N_SLICE2 * N_URtoDF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = ((i / 2 / N_SLICE2) | 0);
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
}

/**
 * The core two-phase search (the baseline's solve, unchanged in logic): phase 1 by iterative deepening
 * to the subgroup <U, D, R2, F2, L2, B2>, then phase 2 inside the moves left for each phase-1 solution.
 * With `first` it stops at its first solution; otherwise it keeps searching for shorter ones until
 * `nodes` are spent. {moves, nodes}; moves null when none fits maxLength.
 */
function solve(cube, { maxLength = 22, nodes = Infinity, first = false } = {}) {
  initTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const { flip: tFlip, twist: tTwist, FRtoBR: tFRtoBR, URtoDF: tURtoDF, URFtoDLF: tURFtoDLF, URtoUL: tURtoUL, UBtoDF: tUBtoDF, merge: tMerge, sliceFlip: tSliceFlip, sliceTwist: tSliceTwist, sliceURtoDFParity: tSliceURtoDF, sliceURFtoDLFParity: tSliceURFtoDLF } = T;
  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) => Math.max(tSliceFlip[N_SLICE1 * flip + slice], tSliceTwist[N_SLICE1 * twist + slice]);
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(tSliceURtoDF[(N_SLICE2 * urtodf + frtobr) * 2 + parity], tSliceURFtoDLF[(N_SLICE2 * urftodlf + frtobr) * 2 + parity]);

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, tURtoDF[urtodf * 18 + m], tURFtoDLF[urftodlf * 18 + m], tFRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = tURFtoDLF[urftodlf * 18 + m];
      frtobr = tFRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = tURtoUL[urtoul * 18 + m];
      ubtodf = tUBtoDF[ubtodf * 18 + m];
    }
    const urtodf = tMerge[urtoul * 336 + ubtodf];
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) {
      stop = true;
      return;
    }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, tFlip[flip * 18 + m], tTwist[twist * 18 + m], (tFRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(spent, nodes) };
}

// ============================================================================
// Views of the cube: whole-cube rotations (new in this entry) and inversion.
// A rotation re-expresses the facelet string in a rotated frame (positions and
// colour names both carried by the rotation), so the ordinary two-phase search
// runs with a different face pair as its U/D axis; a solution found there maps
// back face by face. The inverse cube's solution, reversed and inverted, solves
// the cube. Both transforms are exact: they change the search, never the cube.
// ============================================================================

/** (position, normal) of facelet (face, row, col), from the net's geometry. */
function faceletGeom(face, r, c) {
  switch (face) {
    case 0: return [[c - 1, 1, r - 1], [0, 1, 0]]; // U
    case 1: return [[1, 1 - r, 1 - c], [1, 0, 0]]; // R
    case 2: return [[c - 1, 1 - r, 1], [0, 0, 1]]; // F
    case 3: return [[c - 1, -1, 1 - r], [0, -1, 0]]; // D
    case 4: return [[-1, 1 - r, c - 1], [-1, 0, 0]]; // L
    default: return [[1 - c, 1 - r, -1], [0, 0, -1]]; // B
  }
}
const GEOM = [];
const IDX_OF = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const g = faceletGeom(f, r, c);
      GEOM.push(g);
      IDX_OF.set(g[0].join(',') + '|' + g[1].join(','), f * 9 + r * 3 + c);
    }
  }
}
const FACE_OF_NORMAL = (n) => {
  for (let f = 0; f < 6; f++) {
    const nn = faceletGeom(f, 1, 1)[1];
    if (nn[0] === n[0] && nn[1] === n[1] && nn[2] === n[2]) return f;
  }
  return -1;
};

/** Two proper rotations: A tips the F/B axis into the U/D axis, B tips the R/L axis into it. */
const ROTS = [
  { apply: ([x, y, z]) => [x, -z, y], invApply: ([x, y, z]) => [x, z, -y] }, // about +x
  { apply: ([x, y, z]) => [-y, x, z], invApply: ([x, y, z]) => [y, -x, z] }, // about +z
];

/** The facelet string of the same physical cube, described in the frame rotation R carries the cube to. */
function rotateFacelets(s, R) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = GEOM[i];
    const src = IDX_OF.get(R.invApply(p).join(',') + '|' + R.invApply(n).join(','));
    const home = FACES.indexOf(s[src]);
    out[i] = FACES[FACE_OF_NORMAL(R.apply(faceletGeom(home, 1, 1)[1]))];
  }
  return out.join('');
}

/** The original-frame face that a rotated-frame face's turn acts on (same power: R is a proper rotation). */
const moveFaceBack = (face, R) => FACE_OF_NORMAL(R.invApply(faceletGeom(face, 1, 1)[1]));

/** The inverse of a cubie cube. */
function inverseCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}
const INV_POWER = [2, 1, 0];

/**
 * Shortens a move sequence without changing the cube it makes: merges adjacent turns of one face,
 * first commuting an opposite-face turn past a same-face pair where that makes a merge possible.
 * Every step preserves the sequence's product, so the result solves what the input solved.
 */
function reduceMoves(moves) {
  const mv = moves.slice();
  const face = (m) => (m / 3) | 0;
  const mergeAt = (i) => {
    const q = ((mv[i] % 3) + 1 + (mv[i + 1] % 3) + 1) % 4;
    if (q === 0) mv.splice(i, 2);
    else {
      mv[i] = face(mv[i]) * 3 + (q - 1);
      mv.splice(i + 1, 1);
    }
  };
  for (;;) {
    let did = false;
    for (let i = 0; i + 1 < mv.length && !did; i++) {
      if (face(mv[i]) === face(mv[i + 1])) {
        mergeAt(i);
        did = true;
      } else if (i + 2 < mv.length && face(mv[i + 2]) === face(mv[i]) && Math.abs(face(mv[i + 1]) - face(mv[i])) === 3) {
        const t = mv[i + 1];
        mv[i + 1] = mv[i + 2];
        mv[i + 2] = t;
        mergeAt(i);
        did = true;
      }
    }
    if (!did) return mv;
  }
}

// ============================================================================
// The driver: six views per cube, deepening targets, node-count budgets only.
// ============================================================================

const QUICK_NODES = 1000000; // per view, for a first solution of at most 22
const CUBE_NODE_CAP = 11500000; // per cube, all views and stages together
const SET_NODE_BUDGET = 115000000; // whole set; spent only via returned node counts, so it is deterministic
const LENGTH_FLOOR = 15; // below 15 no scored cube can gain: par is at most 16, and 15 already pays 897+ of 1000
const SWEEP_NODES = 800000; // stage A: one short deepening call per view
const ATTACK_CALL_NODES = 2000000; // stage C: per-neighbour first-solution search cap
const ATTACK_CUBE_CAP = 55000000; // stage C: per-cube neighbour-attack budget
const SET_ATTACK_BUDGET = 190000000; // stage C: whole-set neighbour-attack budget
const DEEP_VIEWS = 2; // stage B: the two most promising views get one long call each

let setSpent = 0;

/** The six views of one cube: three axes x {the cube, its inverse}, each with its map back. */
function buildVariants(facelets) {
  const variants = [];
  const defs = [
    { rot: null, inv: false },
    { rot: ROTS[0], inv: false },
    { rot: ROTS[1], inv: false },
    { rot: null, inv: true },
    { rot: ROTS[0], inv: true },
    { rot: ROTS[1], inv: true },
  ];
  for (const d of defs) {
    const s = d.rot ? rotateFacelets(facelets, d.rot) : facelets;
    let cube = Cube.fromFacelets(s);
    if (cube === null) continue;
    if (d.inv) cube = inverseCube(cube);
    variants.push({
      cube,
      mapBack: (moves) => {
        let mv = moves;
        if (d.inv) mv = mv.slice().reverse().map((m) => ((m / 3) | 0) * 3 + INV_POWER[m % 3]);
        if (d.rot) mv = mv.map((m) => moveFaceBack((m / 3) | 0, d.rot) * 3 + (m % 3));
        return mv;
      },
    });
  }
  return variants;
}

let setAttackSpent = 0;

/** The phase-1 distance of a cube under the solver's own tables (cheap neighbour ranking). */
function dist1Of(c) {
  const slice = (COORD.FRtoBR.get(c) / 24) | 0;
  return Math.max(T.sliceFlip[N_SLICE1 * COORD.flip.get(c) + slice], T.sliceTwist[N_SLICE1 * COORD.twist.get(c) + slice]);
}

/** The shortest solution of one cube the budgets buy, as move numbers in the cube's own frame. */
function solveCube(facelets, cubeIndex) {
  const variants = buildVariants(facelets);
  let best = null;
  let cubeSpent = 0;
  const spend = (n) => {
    cubeSpent += n;
    setSpent += n;
  };
  const inBudget = () => cubeSpent <= CUBE_NODE_CAP && setSpent <= SET_NODE_BUDGET;

  const quickLen = new Array(variants.length).fill(Infinity);
  for (let vi = 0; vi < variants.length; vi++) {
    if (!inBudget()) break;
    const v = variants[vi];
    const r = solve(v.cube, { maxLength: 22, nodes: QUICK_NODES, first: true });
    spend(r.nodes);
    if (r.moves) {
      const mapped = reduceMoves(v.mapBack(r.moves));
      quickLen[vi] = mapped.length;
      if (!best || mapped.length < best.length) best = mapped;
    }
  }
  if (!best) {
    // No view produced a solution inside the quick caps: fall back to one long first-solution
    // search in the plain view, the same guarantee the baseline entry runs on.
    const r = solve(variants[0].cube, { maxLength: 22, nodes: 60000000, first: true });
    spend(r.nodes);
    if (r.moves) best = reduceMoves(variants[0].mapBack(r.moves));
  }

  // Deepening, in two stages. Every call is told the current best length minus one, so its
  // pruning bound is as tight as the best solution already held, and it keeps every improvement
  // it finds along the way (first: false).
  //   Stage A sweeps all six views with a short call each: views differ enough that a view whose
  //     quick solution was mediocre sometimes holds the short ones.
  //   Stage B concentrates what is left of the cube's budget on the two most promising views,
  //     one long call each: a restarted search re-pays the phase-1 enumeration, so long calls
  //     reach lengths that the same nodes spread over restarts do not.
  const order = variants
    .map((v, vi) => vi)
    .filter((vi) => quickLen[vi] < Infinity)
    .sort((a, b) => quickLen[a] - quickLen[b] || a - b);
  const deepen = (vi, nodes) => {
    if (!best || best.length <= LENGTH_FLOOR || !inBudget()) return;
    const v = variants[vi];
    const r = solve(v.cube, { maxLength: best.length - 1, nodes, first: false });
    spend(r.nodes);
    if (r.moves) {
      const mapped = reduceMoves(v.mapBack(r.moves));
      if (mapped.length < best.length) best = mapped;
    }
  };
  for (let k = 0; k < order.length; k++) deepen(order[(cubeIndex + k) % order.length], SWEEP_NODES);
  const finalists = order.slice(0, DEEP_VIEWS);
  for (let k = 0; k < finalists.length; k++) {
    const left = Math.min(CUBE_NODE_CAP - cubeSpent, SET_NODE_BUDGET - setSpent);
    if (left <= 0) break;
    // First finalist gets 55% of what is left; the last one gets all of it, so the cube's cap is used up.
    deepen(finalists[k], k === finalists.length - 1 ? left : Math.max(1, Math.floor(left * 0.55)));
  }

  // Stage C: the premove attack (see the header). Only cubes still at 20+ moves are attacked:
  // a shorter incumbent would need a neighbour solution two moves under it, which the attack's
  // small searches do not reach in practice. Attack nodes are budgeted separately from the
  // two-phase budgets above, again purely by returned node counts.
  if (best && best.length >= 20) {
    const target = best.length - 2;
    const base = Cube.fromFacelets(facelets);
    const combos = [];
    for (let m = 0; m < 18; m++) {
      const turned = base.clone().turn(m);
      for (const inv of [false, true]) {
        const cc = inv ? inverseCube(turned) : turned;
        combos.push({ m, inv, cc, d1: dist1Of(cc) });
      }
    }
    combos.sort((a, b) => a.d1 - b.d1 || a.m - b.m || (a.inv ? 1 : 0) - (b.inv ? 1 : 0));
    let attackSpent = 0;
    for (const combo of combos) {
      const room = Math.min(ATTACK_CUBE_CAP - attackSpent, SET_ATTACK_BUDGET - setAttackSpent);
      if (room <= 0) break;
      const r = solve(combo.cc, { maxLength: target, nodes: Math.min(ATTACK_CALL_NODES, room), first: true });
      attackSpent += r.nodes;
      setAttackSpent += r.nodes;
      if (r.moves) {
        let seq = combo.inv ? r.moves.slice().reverse().map((x) => ((x / 3) | 0) * 3 + INV_POWER[x % 3]) : r.moves.slice();
        seq = [combo.m].concat(seq);
        const cand = reduceMoves(seq);
        // The splice is exact by construction; the replay check is a safety net, never a filter
        // the search depends on -- a candidate that fails it is simply dropped.
        if (cand.length < best.length && base.clone().apply(cand).isSolved()) {
          best = cand;
          break;
        }
      }
    }
  }
  return best;
}

// ============================================================================
// Main: answer every instance of the set.
// ============================================================================

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = Cube.fromFacelets(facelets);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(facelets, Number(id.slice(1)) || 0);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
