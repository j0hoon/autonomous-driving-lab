// Small dense linear algebra on arrays of rows, a QP solver and a seeded random generator.
"use strict";

const LA = (() => {
  const zeros = (n, m) => Array.from({ length: n }, () => new Array(m).fill(0));
  const eye = (n, value = 1) => zeros(n, n).map((row, i) => { row[i] = value; return row; });
  const diag = (values) => zeros(values.length, values.length).map((row, i) => { row[i] = values[i]; return row; });
  const T = (A) => A[0].map((_, j) => A.map((row) => row[j]));
  const add = (A, B, scale = 1) => A.map((row, i) => row.map((v, j) => v + scale * B[i][j]));
  const scale = (A, k) => A.map((row) => row.map((v) => v * k));
  const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
  const mv = (A, x) => A.map((row) => dot(row, x));

  function mul(A, B, ...rest) {
    const C = zeros(A.length, B[0].length);
    for (let i = 0; i < A.length; i += 1) {
      for (let k = 0; k < B.length; k += 1) {
        const a = A[i][k];
        if (a !== 0) for (let j = 0; j < B[0].length; j += 1) C[i][j] += a * B[k][j];
      }
    }
    return rest.length ? mul(C, ...rest) : C;
  }

  /** Solve A X = B with partial pivoting; B is a matrix. */
  function solve(A, B) {
    const n = A.length;
    const M = A.map((row, i) => [...row, ...B[i]]);
    for (let c = 0; c < n; c += 1) {
      let p = c;
      for (let r = c + 1; r < n; r += 1) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      for (let r = c + 1; r < n; r += 1) {
        const f = M[r][c] / M[c][c];
        if (f !== 0) for (let k = c; k < M[r].length; k += 1) M[r][k] -= f * M[c][k];
      }
    }
    for (let c = n - 1; c >= 0; c -= 1) {
      for (let k = n; k < M[c].length; k += 1) {
        for (let j = c + 1; j < n; j += 1) M[c][k] -= M[c][j] * M[j][k];
        M[c][k] /= M[c][c];
      }
    }
    return M.map((row) => row.slice(n));
  }
  const inv = (A) => solve(A, eye(A.length));
  const solveVec = (A, b) => solve(A, b.map((v) => [v])).map((row) => row[0]);

  function cholesky(A) {
    const L = zeros(A.length, A.length);
    for (let i = 0; i < A.length; i += 1) {
      for (let j = 0; j <= i; j += 1) {
        let sum = A[i][j];
        for (let k = 0; k < j; k += 1) sum -= L[i][k] * L[j][k];
        L[i][j] = i === j ? Math.sqrt(sum) : sum / L[j][j];
      }
    }
    return L;
  }

  function expm(A) {
    const size = Math.max(...A.map((row) => row.reduce((s, v) => s + Math.abs(v), 0)));
    const halvings = Math.max(0, Math.ceil(Math.log2(size || 1)) + 4);
    const M = scale(A, 2 ** -halvings);
    let [term, sum] = [eye(A.length), eye(A.length)];
    for (let k = 1; k <= 14; k += 1) {
      term = scale(mul(term, M), 1 / k);
      sum = add(sum, term);
    }
    for (let k = 0; k < halvings; k += 1) sum = mul(sum, sum);
    return sum;
  }

  /** Discrete algebraic Riccati equation by the structure-preserving doubling iteration. */
  function dare(A, B, Q, R) {
    let [a, g, h] = [A, mul(B, inv(R), T(B)), Q];
    for (let k = 0; k < 60; k += 1) {
      const w = inv(add(eye(a.length), mul(g, h)));
      const next = add(h, mul(T(a), h, w, a));
      const change = Math.max(...next.flatMap((row, i) => row.map((v, j) => Math.abs(v - h[i][j]))));
      g = add(g, mul(a, w, g, T(a)));
      a = mul(a, w, a);
      h = next;
      if (change < 1e-13) break;
    }
    return h;
  }

  /**
   * ADMM for min 0.5 x'Hx + q'x with l <= Ax <= u, the method used by OSQP.
   * factor(rho) returns a solver for (H + 1e-6 I + rho A'A) x = b.
   */
  function admm({ q, A, At, H, factor, l, u, x, y, rho = 1, eps = 1e-6, limit = 20000 }) {
    const sigma = 1e-6;
    let solver = factor(rho);
    x = x || q.map(() => 0);
    let z = A(x).map((v, i) => Math.min(Math.max(v, l[i]), u[i]));
    y = y || z.map(() => 0);
    const norm = (v) => v.reduce((m, e) => Math.max(m, Math.abs(e)), 0);
    for (let k = 1; k <= limit; k += 1) {
      const pull = At(z.map((v, i) => rho * v - y[i]));
      x = solver(x.map((v, i) => sigma * v - q[i] + pull[i]));
      const Ax = A(x);
      z = Ax.map((v, i) => Math.min(Math.max(v + y[i] / rho, l[i]), u[i]));
      y = y.map((v, i) => v + rho * (Ax[i] - z[i]));
      if (k % 25 === 0) {
        const Hx = H(x);
        const Aty = At(y);
        const primal = norm(Ax.map((v, i) => v - z[i]));
        const dual = norm(Hx.map((v, i) => v + q[i] + Aty[i]));
        const primalSize = Math.max(norm(Ax), norm(z), 1e-9);
        const dualSize = Math.max(norm(Hx), norm(Aty), norm(q), 1e-9);
        if (primal < eps * (1 + primalSize) && dual < eps * (1 + dualSize)) return { x, y, iterations: k, solved: true };
        const ratio = Math.sqrt((primal / primalSize) / Math.max(dual / dualSize, 1e-12));
        if (k % 100 === 0 && (ratio > 5 || ratio < 0.2)) {
          rho = Math.min(Math.max(rho * ratio, 1e-6), 1e6);
          solver = factor(rho);
        }
      }
    }
    return { x, y, iterations: limit, solved: false };
  }

  /** Seeded generator (mulberry32) with normal samples. */
  function random(seed) {
    let state = (seed * 2654435761 + 1) >>> 0;
    const next = () => {
      state = (state + 0x6d2b79f5) >>> 0;
      let t = state;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    return {
      uniform: (low = 0, high = 1) => low + (high - low) * next(),
      normal: (std = 1) => std * Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next()),
    };
  }

  return { zeros, eye, diag, T, add, scale, dot, mv, mul, solve, inv, solveVec, cholesky, expm, dare, admm, random };
})();

if (typeof module !== "undefined") module.exports = LA;
