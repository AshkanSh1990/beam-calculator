"use strict";
// ===================== ENGINE START =====================
function analyzeBeam(m) {
  const res = { errors: [], warnings: [] };
  const L = m.L, EI = m.EI, EA = m.EA;
  const fin = v => typeof v === "number" && Number.isFinite(v);
  if (!(fin(L) && L > 0)) res.errors.push("Beam length L must be a number greater than 0.");
  if (!(fin(EI) && EI > 0)) res.errors.push("EI must be a number greater than 0.");
  if (!(fin(EA) && EA > 0)) res.errors.push("EA must be a number greater than 0.");
  if (res.errors.length) return res;

  const tol = 1e-6 * L;
  const inside = x => fin(x) && x >= -tol && x <= L + tol;
  const clamp = x => Math.min(L, Math.max(0, x));

  // ---------- validation ----------
  if (!m.supports.length) res.errors.push("Add at least one support.");
  m.supports.forEach((s, i) => {
    const n = "Support S" + (i + 1);
    if (!inside(s.x)) res.errors.push(n + ": position x must be between 0 and L = " + L + " m.");
    if (s.type === "spring") {
      const ks = [s.kv, s.kh, s.kr];
      if (ks.some(k => !(fin(k) && k >= 0))) res.errors.push(n + ": spring stiffnesses must be numbers ≥ 0 (0 = free).");
      else if (ks.every(k => k === 0)) res.errors.push(n + ": a spring support needs at least one stiffness > 0.");
    }
  });
  const hinges = [];
  m.hinges.forEach((h, i) => {
    if (!inside(h)) res.errors.push("Hinge G" + (i + 1) + ": position must be between 0 and L.");
    else if (h <= 1e-4 * L || h >= L - 1e-4 * L) res.warnings.push("Hinge G" + (i + 1) + " is at a beam end and has no effect – ignored.");
    else hinges.push(h);
  });
  m.loads.forEach((ld, i) => {
    const n = "Load " + (i + 1);
    if (ld.type === "point") {
      if (!inside(ld.x)) res.errors.push(n + ": position x must be between 0 and L.");
      if (!fin(ld.Fv) || !fin(ld.Fh)) res.errors.push(n + ": enter numbers for F and H (0 if not used).");
    } else if (ld.type === "moment") {
      if (!inside(ld.x)) res.errors.push(n + ": position x must be between 0 and L.");
      if (!fin(ld.M)) res.errors.push(n + ": enter a number for M.");
    } else {
      if (!inside(ld.x1) || !inside(ld.x2)) res.errors.push(n + ": start and end must be between 0 and L.");
      else if (!(ld.x2 > ld.x1 + tol)) res.errors.push(n + ": end x2 must be greater than start x1.");
      const vals = ld.type === "uniform" ? [ld.q] : ld.type === "triangle" ? [ld.q1, ld.q2] : [ld.p];
      if (vals.some(v => !fin(v))) res.errors.push(n + ": enter numbers for the load values.");
    }
  });
  if (res.errors.length) return res;

  // ---------- mesh ----------
  const keyTol = 1e-4 * L;
  const keys = [0, L];
  m.supports.forEach(s => keys.push(clamp(s.x)));
  hinges.forEach(h => keys.push(h));
  m.loads.forEach(ld => {
    if (ld.type === "point" || ld.type === "moment") keys.push(clamp(ld.x));
    else { keys.push(clamp(ld.x1)); keys.push(clamp(ld.x2)); }
  });
  keys.sort((a, b) => a - b);
  const pts = [];
  for (const k of keys) if (!pts.length || k - pts[pts.length - 1] > keyTol) pts.push(k);
  if (L - pts[pts.length - 1] <= keyTol) pts[pts.length - 1] = L; else pts.push(L);

  const target = L / 160;
  const X = [0];
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i], b = pts[i + 1];
    const n = Math.max(1, Math.ceil((b - a) / target - 1e-9));
    for (let j = 1; j < n; j++) X.push(a + (b - a) * j / n);
    X.push(b);
  }
  const nN = X.length, nE = nN - 1;
  const nodeAt = x => {
    let lo = 0, hi = nN - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (X[mid] <= x) lo = mid; else hi = mid; }
    return (x - X[lo] <= X[hi] - x) ? lo : hi;
  };

  // ---------- DOF numbering ----------
  // node i: u = 3i, v = 3i+1 (upward), theta = 3i+2 (CCW, "left" rotation)
  let nd = 3 * nN;
  const thR = new Array(nN).fill(-1);
  const hingeNodes = [];
  hinges.forEach(h => {
    const i = nodeAt(h);
    if (thR[i] < 0) { thR[i] = nd++; hingeNodes.push(i); }
  });
  const thetaRight = i => (thR[i] >= 0 ? thR[i] : 3 * i + 2);

  // ---------- elements & distributed loads ----------
  const els = [];
  for (let e = 0; e < nE; e++) {
    const xa = X[e], xb = X[e + 1];
    els.push({ e, xa, xb, h: xb - xa, dofs: [3 * e, 3 * e + 1, thetaRight(e), 3 * (e + 1), 3 * (e + 1) + 1, 3 * (e + 1) + 2], qa: 0, qb: 0, pa: 0, pb: 0 });
  }
  for (const ld of m.loads) {
    if (ld.type !== "uniform" && ld.type !== "triangle" && ld.type !== "axial") continue;
    const x1 = clamp(ld.x1), x2 = clamp(ld.x2);
    const v1 = ld.type === "uniform" ? ld.q : ld.type === "triangle" ? ld.q1 : ld.p;
    const v2 = ld.type === "uniform" ? ld.q : ld.type === "triangle" ? ld.q2 : ld.p;
    const at = x => v1 + (v2 - v1) * (x - x1) / (x2 - x1);
    for (const el of els) {
      if (el.xa >= x1 - keyTol && el.xb <= x2 + keyTol) {
        const a = at(el.xa), b = at(el.xb);
        if (ld.type === "axial") { el.pa += a; el.pb += b; } else { el.qa += a; el.qb += b; }
      }
    }
  }

  // ---------- assemble ----------
  const K = new Float64Array(nd * nd);
  const F = new Float64Array(nd);
  for (const el of els) {
    const h = el.h, a = EA / h, b = EI / (h * h * h);
    const k = [
      a, 0, 0, -a, 0, 0,
      0, 12 * b, 6 * b * h, 0, -12 * b, 6 * b * h,
      0, 6 * b * h, 4 * b * h * h, 0, -6 * b * h, 2 * b * h * h,
      -a, 0, 0, a, 0, 0,
      0, -12 * b, -6 * b * h, 0, 12 * b, -6 * b * h,
      0, 6 * b * h, 2 * b * h * h, 0, -6 * b * h, 4 * b * h * h];
    const A = -el.qa, B = -el.qb; // upward load intensities
    const fe = [h * (2 * el.pa + el.pb) / 6, h * (7 * A + 3 * B) / 20, h * h * (3 * A + 2 * B) / 60,
                h * (el.pa + 2 * el.pb) / 6, h * (3 * A + 7 * B) / 20, -h * h * (2 * A + 3 * B) / 60];
    el.k = k; el.fe = fe;
    for (let r = 0; r < 6; r++) {
      F[el.dofs[r]] += fe[r];
      const row = el.dofs[r] * nd;
      for (let c = 0; c < 6; c++) K[row + el.dofs[c]] += k[r * 6 + c];
    }
  }
  let hasAxialLoad = false;
  for (const ld of m.loads) {
    if (ld.type === "point") {
      const i = nodeAt(clamp(ld.x));
      F[3 * i] += ld.Fh; F[3 * i + 1] -= ld.Fv;
      if (ld.Fh !== 0) hasAxialLoad = true;
    } else if (ld.type === "moment") {
      const i = nodeAt(clamp(ld.x));
      F[3 * i + 2] -= ld.M; // clockwise positive input -> CCW internal
    } else if (ld.type === "axial" && ld.p !== 0) hasAxialLoad = true;
  }

  // ---------- supports ----------
  const restr = new Uint8Array(nd);
  let r = 0, hasH = false;
  const sup = m.supports.map((s, idx) => {
    const i = nodeAt(clamp(s.x));
    const o = { idx, node: i, type: s.type, x: s.x, u: 3 * i, v: 3 * i + 1, t: 3 * i + 2, tR: thR[i] };
    if (s.type === "pinned") { restr[o.u] = restr[o.v] = 1; r += 2; hasH = true; }
    else if (s.type === "roller") { restr[o.v] = 1; r += 1; }
    else if (s.type === "fixed") { restr[o.u] = restr[o.v] = restr[o.t] = 1; if (o.tR >= 0) restr[o.tR] = 1; r += 3; hasH = true; }
    else if (s.type === "spring") {
      o.kv = s.kv; o.kh = s.kh; o.kr = s.kr;
      K[o.v * nd + o.v] += s.kv; K[o.u * nd + o.u] += s.kh; K[o.t * nd + o.t] += s.kr;
      r += (s.kv > 0) + (s.kh > 0) + (s.kr > 0);
      if (s.kh > 0) hasH = true;
    }
    return o;
  });
  let artificialH = false;
  if (!hasH) {
    if (hasAxialLoad) {
      res.errors.push("No support holds the beam horizontally (only rollers / vertical springs), but there are horizontal loads. Use a pinned or fixed support, or a spring with kh > 0.");
      return res;
    }
    restr[0] = 1; artificialH = true;
    res.warnings.push("No support holds the beam horizontally. There are no horizontal loads, so only bending is calculated (N = 0).");
  }
  const g = hingeNodes.length;
  const nDet = r - (hasH ? 3 : 2) - g;
  res.det = { r, g, n: nDet, hasH };

  // ---------- solve ----------
  const free = [];
  for (let i = 0; i < nd; i++) if (!restr[i]) free.push(i);
  const nf = free.length;
  const Am = new Float64Array(nf * nf), bv = new Float64Array(nf);
  for (let a = 0; a < nf; a++) {
    const ra = free[a] * nd;
    for (let b = 0; b < nf; b++) Am[a * nf + b] = K[ra + free[b]];
    bv[a] = F[free[a]];
  }
  const sol = solveDense(Am, bv, nf);
  if (sol.singular || nDet < 0) {
    res.errors.push("The structure is unstable (a mechanism) – it cannot carry loads. Check supports and hinges, e.g. not enough supports, a hinge without a support next to it, or all supports at one point.");
    res.unstable = true;
    return res;
  }
  const d = new Float64Array(nd);
  for (let a = 0; a < nf; a++) d[free[a]] = sol.x[a];

  // ---------- reactions ----------
  const Rf = dof => { let s = 0; const row = dof * nd; for (let j = 0; j < nd; j++) s += K[row + j] * d[j]; return s - F[dof]; };
  const used = new Set();
  const take = dof => { if (dof < 0 || used.has(dof)) return 0; used.add(dof); return Rf(dof); };
  const reactions = sup.map(o => {
    const R = { idx: o.idx, x: o.x, type: o.type, H: null, V: null, M: null };
    if (o.type === "pinned") { R.H = take(o.u); R.V = take(o.v); }
    else if (o.type === "roller") { R.V = take(o.v); }
    else if (o.type === "fixed") { R.H = take(o.u); R.V = take(o.v); R.M = -(take(o.t) + take(o.tR)); }
    else {
      if (o.kh > 0) R.H = -o.kh * d[o.u];
      if (o.kv > 0) R.V = -o.kv * d[o.v];
      if (o.kr > 0) R.M = o.kr * d[o.t];
    }
    return R;
  });

  // ---------- element forces ----------
  for (const el of els) {
    const de = el.dofs.map(i => d[i]);
    const f = new Array(6).fill(0);
    for (let a = 0; a < 6; a++) { let s = 0; for (let b = 0; b < 6; b++) s += el.k[a * 6 + b] * de[b]; f[a] = s - el.fe[a]; }
    el.d = de; el.N0 = -f[0]; el.V0 = f[1]; el.M0 = -f[2];
  }
  const elAt = (el, s) => {
    const h = el.h, dq = el.qb - el.qa, dp = el.pb - el.pa;
    const V = el.V0 - (el.qa * s + dq * s * s / (2 * h));
    const M = el.M0 + el.V0 * s - (el.qa * s * s / 2 + dq * s * s * s / (6 * h));
    const N = el.N0 - (el.pa * s + dp * s * s / (2 * h));
    const xi = s / h, dd = el.d, xi2 = xi * xi, xi3 = xi2 * xi;
    const v = (1 - 3 * xi2 + 2 * xi3) * dd[1] + h * (xi - 2 * xi2 + xi3) * dd[2] + (3 * xi2 - 2 * xi3) * dd[4] + h * (xi3 - xi2) * dd[5];
    const qm = (el.qa + el.qb) / 2, pm = (el.pa + el.pb) / 2;
    const w = -v + qm * s * s * (h - s) * (h - s) / (24 * EI);
    const u = (1 - xi) * dd[0] + xi * dd[3] + pm * s * (h - s) / (2 * EA);
    return { N, V, M, w, u };
  };

  // ---------- sampling ----------
  const S = { x: [], N: [], V: [], M: [], w: [], u: [] };
  const push = (x, q) => {
    const n = S.x.length;
    if (n && Math.abs(S.x[n - 1] - x) < 1e-12 * L &&
        ["N", "V", "M", "w", "u"].every(k => Math.abs(S[k][n - 1] - q[k]) <= 1e-12 * (1 + Math.abs(q[k])))) return;
    S.x.push(x); for (const k of ["N", "V", "M", "w", "u"]) S[k].push(q[k]);
  };
  for (const el of els) {
    const h = el.h, ss = [0, h / 4, h / 2, 3 * h / 4, h];
    const a2 = (el.qb - el.qa) / (2 * h), a1 = el.qa, a0 = -el.V0; // V=0 <=> a2 s^2 + a1 s + a0 = 0
    const roots = [];
    if (Math.abs(a2) < 1e-14) { if (Math.abs(a1) > 1e-14) roots.push(-a0 / a1); }
    else { const D = a1 * a1 - 4 * a2 * a0; if (D >= 0) { const sq = Math.sqrt(D); roots.push((-a1 + sq) / (2 * a2), (-a1 - sq) / (2 * a2)); } }
    roots.forEach(s => { if (s > 1e-9 * h && s < h * (1 - 1e-9)) ss.push(s); });
    ss.sort((a, b) => a - b);
    for (const s of ss) push(el.xa + s, elAt(el, s));
  }

  const evalAt = x => {
    x = clamp(x);
    let e = 0, lo = 0, hi = nN - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (X[mid] <= x) lo = mid; else hi = mid; }
    e = lo;
    const i = nodeAt(x);
    if (Math.abs(X[i] - x) <= keyTol * 0.5) {
      const left = i > 0 ? elAt(els[i - 1], els[i - 1].h) : null;
      const right = i < nE ? elAt(els[i], 0) : null;
      return { x: X[i], left: left || right, right: right || left };
    }
    const v = elAt(els[e], x - X[e]);
    return { x, left: v, right: v };
  };

  // ---------- extremes ----------
  const ext = {};
  for (const k of ["N", "V", "M", "w", "u"]) {
    let iMax = 0, iMin = 0;
    S[k].forEach((v, i) => { if (v > S[k][iMax]) iMax = i; if (v < S[k][iMin]) iMin = i; });
    ext[k] = { max: S[k][iMax], xMax: S.x[iMax], min: S[k][iMin], xMin: S.x[iMin] };
  }

  // ---------- equilibrium totals ----------
  let loadV = 0, loadH = 0;
  for (const ld of m.loads) {
    if (ld.type === "point") { loadV += ld.Fv; loadH += ld.Fh; }
    else if (ld.type === "uniform") loadV += ld.q * (clamp(ld.x2) - clamp(ld.x1));
    else if (ld.type === "triangle") loadV += (ld.q1 + ld.q2) / 2 * (clamp(ld.x2) - clamp(ld.x1));
    else if (ld.type === "axial") loadH += ld.p * (clamp(ld.x2) - clamp(ld.x1));
  }
  let sumRV = 0, sumRH = 0;
  reactions.forEach(R => { sumRV += R.V || 0; sumRH += R.H || 0; });

  Object.assign(res, { ok: true, L, X, els, samples: S, reactions, evalAt, ext, artificialH,
    totals: { loadV, loadH, sumRV, sumRH } });
  return res;
}

function solveDense(A, b, n) {
  let maxDiag = 0;
  for (let i = 0; i < n; i++) maxDiag = Math.max(maxDiag, Math.abs(A[i * n + i]));
  const tolP = 1e-11 * maxDiag;
  for (let k = 0; k < n; k++) {
    let p = k, mx = Math.abs(A[k * n + k]);
    for (let i = k + 1; i < n; i++) { const v = Math.abs(A[i * n + k]); if (v > mx) { mx = v; p = i; } }
    if (!(mx > tolP)) return { singular: true };
    if (p !== k) {
      for (let j = k; j < n; j++) { const t = A[k * n + j]; A[k * n + j] = A[p * n + j]; A[p * n + j] = t; }
      const t = b[k]; b[k] = b[p]; b[p] = t;
    }
    const akk = A[k * n + k];
    for (let i = k + 1; i < n; i++) {
      const f = A[i * n + k] / akk;
      if (f === 0) continue;
      A[i * n + k] = 0;
      for (let j = k + 1; j < n; j++) A[i * n + j] -= f * A[k * n + j];
      b[i] -= f * b[k];
    }
  }
  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let s = b[i];
    for (let j = i + 1; j < n; j++) s -= A[i * n + j] * x[j];
    x[i] = s / A[i * n + i];
  }
  return { x };
}
// ===================== ENGINE END =====================

// ===================== UI =====================
const ML = 58, MR = 26;
const $ = id => document.getElementById(id);
const parseNum = s => { s = String(s).trim().replace(",", "."); return s === "" ? NaN : Number(s); };
const fmt = (v, d = 2) => {
  if (v === null || v === undefined || !Number.isFinite(v)) return "–";
  let s = v.toFixed(d);
  if (/^-0(\.0*)?$/.test(s)) s = s.slice(1);
  return s;
};
const show = v => (Number.isFinite(v) ? String(+v.toPrecision(10)) : "");

const SUP_TYPES = { pinned: "Pinned (holds ↔ ↕)", roller: "Roller (holds ↕)", fixed: "Fixed (holds ↔ ↕ ↻)", spring: "Spring (kv, kh, kφ)" };
const LOAD_TYPES = { point: "Point load", moment: "Point moment", uniform: "Uniform load", triangle: "Triangle / trapezoid", axial: "Axial distributed load" };
const LOAD_FIELDS = {
  point: [["x", "x [m]"], ["Fv", "F ↓ [kN]"], ["Fh", "H → [kN]"]],
  moment: [["x", "x [m]"], ["M", "M ↻ [kNm]"]],
  uniform: [["x1", "start x1 [m]"], ["x2", "end x2 [m]"], ["q", "q ↓ [kN/m]"]],
  triangle: [["x1", "start x1 [m]"], ["x2", "end x2 [m]"], ["q1", "q at x1 ↓ [kN/m]"], ["q2", "q at x2 ↓ [kN/m]"]],
  axial: [["x1", "start x1 [m]"], ["x2", "end x2 [m]"], ["p", "p → [kN/m]"]],
};
const SPRING_FIELDS = [["kv", "kv ↕ [kN/m]"], ["kh", "kh ↔ [kN/m]"], ["kr", "kφ ↻ [kNm/rad]"]];

const sp = (x, type, k = {}) => Object.assign({ x, type, kv: 0, kh: 0, kr: 0 }, k);
const DEFAULT_STATE = { L: 6, EI: 17547.6, EA: 1129800, supports: [sp(0, "pinned"), sp(6, "roller")], hinges: [], loads: [{ type: "uniform", x1: 0, x2: 6, q: 10 }] };

const has = (o, k) => Object.prototype.hasOwnProperty.call(o, k);
const toNum = v => (typeof v === "number" ? v : NaN); // JSON stores NaN as null
// Rebuild the saved data field by field, so only known types and plain numbers are accepted.
function sanitizeState(raw) {
  if (!raw || typeof raw !== "object" || !Array.isArray(raw.supports)) return null;
  const s = { L: toNum(raw.L), EI: toNum(raw.EI), EA: toNum(raw.EA), supports: [], hinges: [], loads: [] };
  raw.supports.slice(0, 30).forEach(o => {
    if (o && typeof o === "object" && typeof o.type === "string" && has(SUP_TYPES, o.type))
      s.supports.push({ type: o.type, x: toNum(o.x), kv: toNum(o.kv), kh: toNum(o.kh), kr: toNum(o.kr) });
  });
  (Array.isArray(raw.hinges) ? raw.hinges : []).slice(0, 30).forEach(h => s.hinges.push(toNum(h)));
  (Array.isArray(raw.loads) ? raw.loads : []).slice(0, 50).forEach(o => {
    if (!o || typeof o !== "object" || typeof o.type !== "string" || !has(LOAD_TYPES, o.type)) return;
    const l = { type: o.type };
    LOAD_FIELDS[o.type].forEach(([k]) => l[k] = toNum(o[k]));
    s.loads.push(l);
  });
  if (!s.supports.length) return null;
  s.supports.forEach(o => ["kv", "kh", "kr"].forEach(k => { if (!Number.isFinite(o[k])) o[k] = 0; }));
  return s;
}

let state = null;
const STORE = "beamCalc.v1";
try { state = sanitizeState(JSON.parse(localStorage.getItem(STORE))); } catch (e) { state = null; }
if (!state) state = JSON.parse(JSON.stringify(DEFAULT_STATE));

let R = null, hoverX = null;

function save() { try { localStorage.setItem(STORE, JSON.stringify(state)); } catch (e) {} }

function field(list, i, k, label, val) {
  const bad = Number.isFinite(val) ? "" : " bad";
  return `<label class="f">${label}<input class="${bad}" data-list="${list}" data-i="${i}" data-k="${k}" inputmode="decimal" value="${show(val)}"></label>`;
}

function renderBeam() {
  document.querySelectorAll("input[data-k]:not([data-list])").forEach(inp => {
    inp.value = show(state[inp.dataset.k]);
    inp.classList.toggle("bad", !Number.isFinite(state[inp.dataset.k]));
  });
}
function renderSupports() {
  $("supList").innerHTML = state.supports.map((s, i) => {
    let f = field("supports", i, "x", "x [m]", s.x);
    if (s.type === "spring") f += SPRING_FIELDS.map(([k, l]) => field("supports", i, k, l, s[k])).join("");
    return `<div class="row"><div class="row-head"><b>S${i + 1}</b>
      <select data-list="supports" data-i="${i}" data-k="type">${Object.entries(SUP_TYPES).map(([k, v]) => `<option value="${k}"${k === s.type ? " selected" : ""}>${v}</option>`).join("")}</select>
      <button class="del" data-del="supports" data-i="${i}" title="Delete">✕</button></div>
      <div class="fields">${f}</div></div>`;
  }).join("");
}
function renderHinges() {
  $("hingeList").innerHTML = state.hinges.map((h, i) =>
    `<div class="row"><div class="row-head"><b>G${i + 1}</b>${field("hinges", i, "x", "", h).replace('<label class="f">', '<label class="f" style="flex:1">')}
     <button class="del" data-del="hinges" data-i="${i}" title="Delete">✕</button></div></div>`).join("");
}
function renderLoads() {
  $("loadList").innerHTML = state.loads.map((l, i) =>
    `<div class="row"><div class="row-head"><b>${i + 1}</b>
      <select data-list="loads" data-i="${i}" data-k="type">${Object.entries(LOAD_TYPES).map(([k, v]) => `<option value="${k}"${k === l.type ? " selected" : ""}>${v}</option>`).join("")}</select>
      <button class="del" data-del="loads" data-i="${i}" title="Delete">✕</button></div>
      <div class="fields">${LOAD_FIELDS[l.type].map(([k, lab]) => field("loads", i, k, lab, l[k])).join("")}</div></div>`).join("") ||
    `<div class="muted" style="margin-bottom:8px">No loads yet.</div>`;
}
function renderCounts() {
  ["supports", "hinges", "loads"].forEach(k => { $("cnt-" + k).value = state[k].length; });
}
function renderAll() { renderBeam(); renderCounts(); renderSupports(); renderHinges(); renderLoads(); }

const COUNT_LIMITS = { supports: [1, 30], hinges: [0, 30], loads: [0, 50] };
function setCount(list, n) {
  const [lo, hi] = COUNT_LIMITS[list];
  n = Math.round(n);
  if (!Number.isFinite(n)) return;
  n = Math.min(hi, Math.max(lo, n));
  const arr = state[list];
  while (arr.length < n) {
    if (list === "supports") arr.push(sp(newSupportX(), arr.length === 0 ? "pinned" : "roller"));
    else if (list === "hinges") arr.push(newHingeX());
    else arr.push(newLoad("point"));
  }
  arr.length = n;
  renderCounts();
  if (list === "supports") renderSupports(); else if (list === "hinges") renderHinges(); else renderLoads();
  schedule();
}
function newHingeX() {
  const L = Number.isFinite(state.L) ? state.L : 1;
  const xs = [0, L, ...state.hinges.filter(Number.isFinite)].sort((a, b) => a - b);
  let best = 0, bx = L / 2;
  for (let i = 0; i < xs.length - 1; i++) if (xs[i + 1] - xs[i] > best) { best = xs[i + 1] - xs[i]; bx = (xs[i] + xs[i + 1]) / 2; }
  return +bx.toFixed(3);
}

function newLoad(type, old) {
  const L = Number.isFinite(state.L) ? state.L : 1;
  const d = { point: { x: L / 2, Fv: 10, Fh: 0 }, moment: { x: L / 2, M: 10 }, uniform: { x1: 0, x2: L, q: 10 },
    triangle: { x1: 0, x2: L, q1: 0, q2: 10 }, axial: { x1: 0, x2: L, p: 5 } }[type];
  const l = Object.assign({ type }, d);
  if (old) { // keep positions when switching type
    if ("x" in l && Number.isFinite(old.x)) l.x = old.x;
    if ("x" in l && Number.isFinite(old.x1)) l.x = old.x1;
    if ("x1" in l && Number.isFinite(old.x1)) { l.x1 = old.x1; l.x2 = old.x2; }
  }
  return l;
}
function newSupportX() {
  const L = Number.isFinite(state.L) ? state.L : 1;
  if (!state.supports.length) return 0;
  const xs = [0, L, ...state.supports.map(s => s.x).filter(Number.isFinite)].sort((a, b) => a - b);
  let best = 0, bx = L;
  for (let i = 0; i < xs.length - 1; i++) if (xs[i + 1] - xs[i] > best) { best = xs[i + 1] - xs[i]; bx = (xs[i] + xs[i + 1]) / 2; }
  if (!state.supports.some(s => Math.abs(s.x - L) < 1e-9)) return L;
  return +bx.toFixed(3);
}

// ---------- events ----------
document.addEventListener("input", ev => {
  const t = ev.target;
  if (!t.dataset || !t.dataset.k) return;
  const { list, i, k } = t.dataset;
  if (k === "type") return; // handled on change
  const v = parseNum(t.value);
  t.classList.toggle("bad", !Number.isFinite(v));
  if (!list) state[k] = v;
  else if (list === "hinges") state.hinges[+i] = v;
  else state[list][+i][k] = v;
  schedule();
});
document.addEventListener("change", ev => {
  const t = ev.target;
  if (t.dataset && t.dataset.k === "type") {
    const i = +t.dataset.i;
    if (t.dataset.list === "supports") { state.supports[i].type = t.value; renderSupports(); }
    else { state.loads[i] = newLoad(t.value, state.loads[i]); renderLoads(); }
    schedule();
  }
});
document.addEventListener("click", ev => {
  const t = ev.target.closest("[data-del]");
  if (!t) return;
  const list = t.dataset.del;
  if (list === "supports" && state.supports.length <= 1) return; // keep at least one support
  state[list].splice(+t.dataset.i, 1);
  renderAll(); schedule();
});
document.addEventListener("click", ev => {
  const b = ev.target.closest("[data-step]");
  if (b) setCount(b.dataset.step, state[b.dataset.step].length + Number(b.dataset.d));
});
document.querySelectorAll("[data-count]").forEach(inp => {
  // apply while typing (when the value is a valid number) and again on leaving the field
  inp.addEventListener("input", () => { const n = parseNum(inp.value); if (Number.isFinite(n)) setCount(inp.dataset.count, n); });
  inp.addEventListener("change", () => { const n = parseNum(inp.value); if (Number.isFinite(n)) setCount(inp.dataset.count, n); else renderCounts(); });
});
$("btnReset").onclick = () => {
  if (!confirm("Reset everything to the start values?")) return;
  state = JSON.parse(JSON.stringify(DEFAULT_STATE));
  hoverX = null; renderAll(); schedule();
};
$("btnHelper").onclick = () => {
  const E = parseNum($("hE").value), I = parseNum($("hI").value), A = parseNum($("hA").value);
  if (Number.isFinite(E) && Number.isFinite(I)) state.EI = +(E * I * 1e-5).toPrecision(8); // N/mm² * cm⁴ -> kNm²
  if (Number.isFinite(E) && Number.isFinite(A)) state.EA = +(E * A * 0.1).toPrecision(8);  // N/mm² * cm² -> kN
  renderBeam(); schedule();
};
$("mTension").onchange = drawAll;
$("xq").addEventListener("input", () => {
  const v = parseNum($("xq").value);
  if (Number.isFinite(v) && R && R.ok) { hoverX = Math.min(R.L, Math.max(0, v)); drawAll(false); }
});

let timer = null;
function schedule() { clearTimeout(timer); timer = setTimeout(calc, 120); }

function calc() {
  save();
  R = analyzeBeam(state);
  if (R.ok && (hoverX === null || hoverX > R.L)) hoverX = R.L / 2;
  renderStatus(); renderTables(); drawAll();
}

// ---------- status & tables ----------
function renderStatus() {
  let h = "";
  if (!R.ok) {
    h = `<div class="bad">${R.unstable ? "✕ Unstable system" : "Please check the input"}</div><ul class="err">${R.errors.map(e => `<li>${e}</li>`).join("")}</ul>`;
  } else {
    const d = R.det;
    const formula = `n = r − ${d.hasH ? 3 : 2} − g = ${d.r} − ${d.hasH ? 3 : 2} − ${d.g} = ${d.n}`;
    h = d.n === 0 ? `<div class="ok">✓ Statically determinate</div>`
      : `<div class="ok">✓ Statically indeterminate – degree ${d.n}</div>`;
    h += `<div class="muted">${formula}${d.hasH ? "" : " (bending only: no horizontal support)"}</div>`;
  }
  if (R.warnings.length) h += `<ul class="warn">${R.warnings.map(e => `<li>${e}</li>`).join("")}</ul>`;
  $("status").innerHTML = h;
}
function renderTables() {
  if (!R.ok) { $("reactTable").innerHTML = $("extTable").innerHTML = $("eqCheck").textContent = ""; return; }
  $("reactTable").innerHTML = `<table><tr><th>Support</th><th>x [m]</th><th>H → [kN]</th><th>V ↑ [kN]</th><th>M ↻ [kNm]</th></tr>` +
    R.reactions.map(r => `<tr><td>S${r.idx + 1} <span class="muted">${r.type}</span></td><td>${fmt(r.x, 3)}</td><td>${fmt(r.H)}</td><td>${fmt(r.V)}</td><td>${fmt(r.M)}</td></tr>`).join("") + `</table>`;
  const t = R.totals;
  $("eqCheck").textContent = `Check: vertical loads ↓ = ${fmt(t.loadV)} kN, sum of V ↑ = ${fmt(t.sumRV)} kN · horizontal loads → = ${fmt(t.loadH)} kN, sum of H → = ${fmt(t.sumRH)} kN`;
  const e = R.ext;
  const row = (name, v, x, unit, f = 1) => `<tr><td>${name}</td><td>${fmt(v * f)} ${unit}</td><td>at x = ${fmt(x, 3)} m</td></tr>`;
  let rows = "";
  rows += row("max M (sagging)", e.M.max, e.M.xMax, "kNm");
  rows += row("min M (hogging)", e.M.min, e.M.xMin, "kNm");
  rows += row("max V", e.V.max, e.V.xMax, "kN");
  rows += row("min V", e.V.min, e.V.xMin, "kN");
  if (!R.artificialH) { rows += row("max N (tension)", e.N.max, e.N.xMax, "kN"); rows += row("min N (compression)", e.N.min, e.N.xMin, "kN"); }
  rows += row("max w (down)", e.w.max, e.w.xMax, "mm", 1000);
  rows += row("min w (up)", e.w.min, e.w.xMin, "mm", 1000);
  if (!R.artificialH) rows += row("max |u|", Math.abs(e.u.max) >= Math.abs(e.u.min) ? e.u.max : e.u.min, Math.abs(e.u.max) >= Math.abs(e.u.min) ? e.u.xMax : e.u.xMin, "mm", 1000);
  const span = R.L / Math.max(Math.abs(e.w.max), Math.abs(e.w.min));
  if (Number.isFinite(span)) rows += `<tr><td>L / |w|max</td><td>L / ${fmt(span, 0)}</td><td class="muted">(whole beam length)</td></tr>`;
  $("extTable").innerHTML = `<table><tr><th>Value</th><th>Result</th><th>Location</th></tr>${rows}</table>`;
}

// ---------- drawing ----------
function setup(cv, H) {
  const dpr = window.devicePixelRatio || 1;
  const W = cv.parentNode.clientWidth;
  cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); cv.style.height = H + "px";
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  ctx.font = "11.5px system-ui, sans-serif";
  return { ctx, W, H };
}
function arrow(ctx, x1, y1, x2, y2, head = 7) {
  ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
  const a = Math.atan2(y2 - y1, x2 - x1);
  ctx.beginPath(); ctx.moveTo(x2, y2);
  ctx.lineTo(x2 - head * Math.cos(a - 0.4), y2 - head * Math.sin(a - 0.4));
  ctx.lineTo(x2 - head * Math.cos(a + 0.4), y2 - head * Math.sin(a + 0.4));
  ctx.closePath(); ctx.fill();
}
function hatch(ctx, x1, x2, y, down = true) {
  ctx.beginPath(); ctx.moveTo(x1, y); ctx.lineTo(x2, y); ctx.stroke();
  for (let x = x1 + 2; x <= x2; x += 6) { ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x - 5, y + (down ? 6 : -6)); ctx.stroke(); }
}
const ok = v => Number.isFinite(v);

function drawSketch(withHover) {
  const cv = $("cvSketch"), st = state, L = st.L;
  if (!(L > 0)) { setup(cv, 60); return; }
  const cl = x => Math.min(L, Math.max(0, x));
  const vl = st.loads.filter(l => (l.type === "uniform" && ok(l.q) || l.type === "triangle" && ok(l.q1) && ok(l.q2)) && ok(l.x1) && ok(l.x2) && l.x2 > l.x1)
    .map(l => ({ l, a: cl(l.x1), b: cl(l.x2), q1: l.type === "uniform" ? l.q : l.q1, q2: l.type === "uniform" ? l.q : l.q2 }))
    .sort((p, q) => p.a - q.a);
  const lvEnd = [];
  vl.forEach(it => { let k = 0; while (k < lvEnd.length && lvEnd[k] > it.a + 1e-9) k++; it.lv = k; lvEnd[k] = it.b; });
  const axl = st.loads.filter(l => l.type === "axial" && ok(l.p) && l.p !== 0 && ok(l.x1) && ok(l.x2) && l.x2 > l.x1);
  const axOff = axl.length ? 20 : 0; // band above the beam for axial loads
  const beamY = 40 + axOff + Math.max(58, lvEnd.length * 50);
  const { ctx, W, H } = setup(cv, beamY + 100);
  const X = x => ML + x / L * (W - ML - MR);
  ctx.lineWidth = 1.3;

  // distributed loads
  const qmax = Math.max(1e-12, ...vl.map(it => Math.max(Math.abs(it.q1), Math.abs(it.q2))));
  vl.forEach(it => {
    const yb = beamY - 8 - axOff - it.lv * 50, hq = q => Math.abs(q) / qmax * 32;
    const xa = X(it.a), xb = X(it.b);
    ctx.fillStyle = "rgba(37,99,235,.12)"; ctx.strokeStyle = "#2563eb";
    ctx.beginPath(); ctx.moveTo(xa, yb); ctx.lineTo(xa, yb - hq(it.q1)); ctx.lineTo(xb, yb - hq(it.q2)); ctx.lineTo(xb, yb); ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#2563eb";
    const n = Math.max(2, Math.round((xb - xa) / 18));
    for (let j = 0; j <= n; j++) {
      const q = it.q1 + (it.q2 - it.q1) * j / n, px = xa + (xb - xa) * j / n, len = hq(q);
      if (len < 4) continue;
      if (q > 0) arrow(ctx, px, yb - len, px, yb, 5); else arrow(ctx, px, yb, px, yb - len, 5);
    }
    ctx.textAlign = "center"; ctx.fillStyle = "#1e40af";
    const top = yb - Math.max(hq(it.q1), hq(it.q2)) - 4;
    if (it.l.type === "uniform") ctx.fillText("q = " + fmt(it.q1) + " kN/m", (xa + xb) / 2, top);
    else {
      ctx.textAlign = "left"; if (it.q1 !== 0) ctx.fillText(fmt(it.q1), xa + 2, yb - hq(it.q1) - 4);
      ctx.textAlign = "right"; if (it.q2 !== 0) ctx.fillText(fmt(it.q2) + " kN/m", xb - 2, yb - hq(it.q2) - 4);
    }
  });

  // beam
  ctx.strokeStyle = "#1d2330"; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(X(0), beamY); ctx.lineTo(X(L), beamY); ctx.stroke();
  ctx.lineWidth = 1.3;

  // axial distributed loads
  axl.forEach((l, k) => {
    const xa = X(cl(l.x1)), xb = X(cl(l.x2)), s = Math.sign(l.p), y = beamY - 11 - (k % 2) * 6;
    ctx.strokeStyle = ctx.fillStyle = "#0e9384";
    for (let px = xa + 8; px <= xb - 4; px += 22) arrow(ctx, px - 6 * s, y, px + 6 * s, y, 4);
    const txt = "p = " + fmt(l.p) + " kN/m", tw = ctx.measureText(txt).width, cx = (xa + xb) / 2;
    ctx.fillStyle = "#fff"; ctx.fillRect(cx - tw / 2 - 3, y - 10, tw + 6, 13);
    ctx.fillStyle = "#0e9384"; ctx.textAlign = "center"; ctx.fillText(txt, cx, y);
  });

  // point loads & moments
  st.loads.forEach(l => {
    if (l.type === "point" && ok(l.x)) {
      const px = X(cl(l.x));
      ctx.strokeStyle = ctx.fillStyle = "#d92d20"; ctx.lineWidth = 2; ctx.textAlign = "center";
      if (ok(l.Fv) && l.Fv !== 0) {
        const y1 = beamY - 52, y2 = beamY - 5;
        if (l.Fv > 0) arrow(ctx, px, y1, px, y2, 8); else arrow(ctx, px, y2, px, y1, 8);
        ctx.fillText("F = " + fmt(Math.abs(l.Fv)) + " kN", px, y1 - 5);
      }
      if (ok(l.Fh) && l.Fh !== 0) {
        const s = Math.sign(l.Fh), y = beamY - 14;
        arrow(ctx, px - 38 * s, y, px - 3 * s, y, 7);
        const txt = "H = " + fmt(Math.abs(l.Fh)), tw = ctx.measureText(txt).width, tx = px - 42 * s;
        ctx.fillStyle = "#fff"; ctx.fillRect(s > 0 ? tx - tw - 2 : tx - 2, y - 6, tw + 4, 13);
        ctx.fillStyle = "#d92d20"; ctx.textAlign = s > 0 ? "right" : "left";
        ctx.fillText(txt, tx, y + 4);
      }
      ctx.lineWidth = 1.3;
    }
    if (l.type === "moment" && ok(l.x) && ok(l.M) && l.M !== 0) {
      const px = X(cl(l.x)), r = 17, cw = l.M > 0;
      const a0 = 0.75 * Math.PI, a1 = 2.25 * Math.PI;
      ctx.strokeStyle = ctx.fillStyle = "#7a5af8"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(px, beamY, r, a0, a1); ctx.stroke();
      const ae = cw ? a1 : a0, s = cw ? 1 : -1;
      const ex = px + r * Math.cos(ae), ey = beamY + r * Math.sin(ae);
      const tx = -Math.sin(ae) * s, ty = Math.cos(ae) * s;
      arrow(ctx, ex - tx * 6, ey - ty * 6, ex + tx * 2, ey + ty * 2, 7);
      const txt = "M = " + fmt(Math.abs(l.M)) + " kNm " + (cw ? "↻" : "↺"), tw = ctx.measureText(txt).width;
      ctx.fillStyle = "rgba(255,255,255,.85)"; ctx.fillRect(px - tw / 2 - 3, beamY + r + 3, tw + 6, 14);
      ctx.fillStyle = "#7a5af8"; ctx.textAlign = "center"; ctx.fillText(txt, px, beamY + r + 14);
      ctx.lineWidth = 1.3;
    }
  });

  // supports
  st.supports.forEach((s, i) => {
    if (!ok(s.x)) return;
    const px = X(cl(s.x)), y = beamY;
    ctx.strokeStyle = "#1d2330"; ctx.fillStyle = "#fff"; ctx.lineWidth = 1.4;
    const tri = () => { ctx.beginPath(); ctx.moveTo(px, y + 3); ctx.lineTo(px - 11, y + 21); ctx.lineTo(px + 11, y + 21); ctx.closePath(); ctx.fill(); ctx.stroke(); };
    if (s.type === "pinned") { tri(); hatch(ctx, px - 16, px + 16, y + 21); }
    else if (s.type === "roller") { tri(); ctx.beginPath(); ctx.moveTo(px - 16, y + 25); ctx.lineTo(px + 16, y + 25); ctx.stroke(); hatch(ctx, px - 16, px + 16, y + 29); }
    else if (s.type === "fixed") {
      ctx.lineWidth = 2.5;
      const end = s.x <= 1e-6 * L ? -1 : s.x >= L * (1 - 1e-6) ? 1 : 0;
      if (end) {
        ctx.beginPath(); ctx.moveTo(px, y - 20); ctx.lineTo(px, y + 20); ctx.stroke(); ctx.lineWidth = 1;
        for (let yy = y - 18; yy <= y + 20; yy += 6) { ctx.beginPath(); ctx.moveTo(px, yy); ctx.lineTo(px + 7 * end, yy - 6); ctx.stroke(); }
      } else {
        ctx.fillStyle = "#98a2b3"; ctx.fillRect(px - 7, y - 18, 14, 40); ctx.strokeRect(px - 7, y - 18, 14, 40);
      }
    } else if (s.type === "spring") {
      const top = y + 3, bot = y + 30;
      ctx.beginPath(); ctx.moveTo(px, top); ctx.lineTo(px, top + 4);
      for (let k = 0; k < 6; k++) ctx.lineTo(px + (k % 2 ? -7 : 7), top + 6 + k * 3.4);
      ctx.lineTo(px, bot - 2); ctx.lineTo(px, bot); ctx.stroke();
      hatch(ctx, px - 13, px + 13, bot);
      const lab = [s.kv > 0 ? "kv" : "", s.kh > 0 ? "kh" : "", s.kr > 0 ? "kφ" : ""].filter(Boolean).join(",");
      ctx.fillStyle = "#475467"; ctx.textAlign = "left"; ctx.fillText(lab, px + 10, y + 18);
    }
    ctx.fillStyle = "#667085"; ctx.textAlign = "center"; ctx.fillText("S" + (i + 1), px, y + 48);
  });

  // hinges
  state.hinges.forEach(h => {
    if (!ok(h)) return;
    ctx.fillStyle = "#fff"; ctx.strokeStyle = "#1d2330"; ctx.lineWidth = 1.8;
    ctx.beginPath(); ctx.arc(X(cl(h)), beamY, 5.5, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  });

  // dimension line
  const dimY = beamY + 70;
  const xs = [0, L, ...st.supports.map(s => s.x), ...st.hinges].filter(ok).map(cl).sort((a, b) => a - b)
    .filter((v, i, a) => i === 0 || v - a[i - 1] > 1e-6 * L);
  ctx.strokeStyle = "#98a2b3"; ctx.lineWidth = 1; ctx.fillStyle = "#475467"; ctx.textAlign = "center";
  ctx.beginPath(); ctx.moveTo(X(0), dimY); ctx.lineTo(X(L), dimY); ctx.stroke();
  xs.forEach(x => { ctx.beginPath(); ctx.moveTo(X(x), dimY - 5); ctx.lineTo(X(x), dimY + 5); ctx.stroke(); });
  for (let i = 0; i < xs.length - 1; i++) if (X(xs[i + 1]) - X(xs[i]) > 26) ctx.fillText(fmt(xs[i + 1] - xs[i], 2), (X(xs[i]) + X(xs[i + 1])) / 2, dimY - 4);
  ctx.fillText("L = " + fmt(L, 2) + " m", (X(0) + X(L)) / 2, dimY + 18);

  if (withHover && hoverX !== null && R && R.ok) {
    ctx.strokeStyle = "rgba(29,35,48,.45)"; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(X(hoverX), 0); ctx.lineTo(X(hoverX), H); ctx.stroke(); ctx.setLineDash([]);
  }
}

const DIAGS = [
  { id: "cvN", key: "N", title: "Normal force N", unit: "kN", color: "#0e9384", f: 1 },
  { id: "cvV", key: "V", title: "Shear force V", unit: "kN", color: "#dc6803", f: 1 },
  { id: "cvM", key: "M", title: "Bending moment M", unit: "kNm", color: "#2563eb", f: 1 },
  { id: "cvw", key: "w", title: "Deflection w (↓ positive)", unit: "mm", color: "#7a5af8", f: 1000 },
];

function labelPoints(xs, ys) {
  let mx = 0; ys.forEach(y => mx = Math.max(mx, Math.abs(y)));
  const eps = 1e-7 * mx + 1e-15, sg = d => (d > eps ? 1 : d < -eps ? -1 : 0);
  // drop duplicates at element joints (same x, same y up to rounding)
  const P = [];
  for (let i = 0; i < xs.length; i++) {
    const p = P[P.length - 1];
    if (p && Math.abs(p.x - xs[i]) < 1e-9 && Math.abs(p.y - ys[i]) <= eps) continue;
    P.push({ x: xs[i], y: ys[i] });
  }
  const out = [];
  for (let i = 0; i < P.length; i++) {
    const dp = i > 0 ? sg(P[i].y - P[i - 1].y) : 0, dn = i < P.length - 1 ? sg(P[i + 1].y - P[i].y) : 0;
    const cand = (i === 0 || i === P.length - 1) || (dp !== dn && (dp !== 0 || dn !== 0));
    if (cand && Math.abs(P[i].y) > 2e-3 * mx) out.push(P[i]);
  }
  return out;
}

function drawDiagram(def) {
  const cv = $(def.id), H = 175;
  const { ctx, W } = setup(cv, H);
  if (!R || !R.ok) { ctx.fillStyle = "#98a2b3"; ctx.fillText(def.title + " – no result", 8, 18); return; }
  const L = R.L, X = x => ML + x / L * (W - ML - MR);
  const xs = R.samples.x, ys = R.samples[def.key].map(v => v * def.f);
  const flip = def.key === "w" || (def.key === "M" && $("mTension").checked);
  const s = flip ? -1 : 1;
  let maxAbs = 0; ys.forEach(v => maxAbs = Math.max(maxAbs, Math.abs(v)));
  const zero = maxAbs < 1e-6;
  let up = 0, dn = 0;
  if (!zero) ys.forEach(v => { up = Math.max(up, s * v); dn = Math.max(dn, -s * v); });
  if (up + dn <= 0) { up = dn = 1; }
  const top = 34, bottom = H - 18, ph = bottom - top;
  const axisY = top + ph * up / (up + dn), sc = ph / (up + dn);
  const Y = v => axisY - s * v * sc;

  ctx.fillStyle = "#1d2330"; ctx.textAlign = "left"; ctx.font = "600 12.5px system-ui, sans-serif";
  ctx.fillText(def.title + " [" + def.unit + "]", 8, 15);
  ctx.font = "11.5px system-ui, sans-serif";

  if (!zero) {
    ctx.beginPath(); ctx.moveTo(X(xs[0]), axisY);
    for (let i = 0; i < xs.length; i++) ctx.lineTo(X(xs[i]), Y(ys[i]));
    ctx.lineTo(X(xs[xs.length - 1]), axisY); ctx.closePath();
    ctx.fillStyle = def.color + "26"; ctx.fill();
    ctx.strokeStyle = def.color; ctx.lineWidth = 1.6; ctx.stroke();
  }
  ctx.strokeStyle = "#1d2330"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(X(0), axisY); ctx.lineTo(X(L), axisY); ctx.stroke();
  ctx.fillStyle = "#98a2b3"; ctx.textAlign = "right";
  if (!zero) {
    ctx.fillText(flip ? "−" : "+", ML - 8, top + 8);
    ctx.fillText(flip ? "+" : "−", ML - 8, bottom);
  } else { ctx.textAlign = "left"; ctx.fillText("0 everywhere", X(0) + 4, axisY - 6); }

  // labels at extremes / jumps
  if (!zero) {
    const cand = labelPoints(xs, ys).sort((a, b) => Math.abs(b.y) - Math.abs(a.y));
    const placed = [];
    ctx.font = "600 11.5px system-ui, sans-serif";
    for (const p of cand) {
      if (placed.length >= 12) break;
      const px = X(p.x), py = Y(p.y), above = s * p.y > 0;
      const ty = Math.min(H - 3, Math.max(28, above ? py - 5 : py + 14));
      if (placed.some(q => Math.abs(q.px - px) < 40 && Math.abs(q.ty - ty) < 14)) continue;
      placed.push({ px, ty });
      ctx.fillStyle = def.color; ctx.textAlign = "center";
      ctx.fillText(fmt(p.y), Math.min(W - 22, Math.max(ML - 20, px)), ty);
    }
    ctx.font = "11.5px system-ui, sans-serif";
  }

  // hover
  if (hoverX !== null) {
    const px = X(hoverX), r = R.evalAt(hoverX);
    ctx.strokeStyle = "rgba(29,35,48,.45)"; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(px, 22); ctx.lineTo(px, H); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = def.color;
    [r.left, r.right].forEach(v => { ctx.beginPath(); ctx.arc(px, Y(v[def.key] * def.f), 3.5, 0, 2 * Math.PI); ctx.fill(); });
  }
}

function updateReadout(setInput) {
  const box = $("roVals");
  if (!R || !R.ok || hoverX === null) { box.innerHTML = ""; return; }
  const r = R.evalAt(hoverX);
  if (setInput) $("xq").value = fmt(r.x, 3);
  const items = [["N", "N", "kN", 1], ["V", "V", "kN", 1], ["M", "M", "kNm", 1], ["w", "w", "mm", 1000], ["u", "u", "mm", 1000]];
  box.innerHTML = items.map(([k, lab, unit, f]) => {
    const a = r.left[k] * f, b = r.right[k] * f;
    const txt = Math.abs(a - b) > 1e-6 * (1 + Math.abs(a)) ? `${fmt(a)} | ${fmt(b)}` : fmt(b);
    return `<div><span>${lab} [${unit}]</span><b>${txt}</b></div>`;
  }).join("");
  if (r.left !== r.right && ["N", "V", "M"].some(k => Math.abs(r.left[k] - r.right[k]) > 1e-6)) {
    box.innerHTML += `<div style="grid-column:1/-1;background:none;padding:0" class="muted">At a jump: left value | right value</div>`;
  }
}

function drawAll(setInput = true) {
  drawSketch(true);
  DIAGS.forEach(drawDiagram);
  updateReadout(setInput);
}

function pointerX(ev) {
  if (!R || !R.ok) return;
  const cv = ev.currentTarget, rect = cv.getBoundingClientRect();
  const x = (ev.clientX - rect.left - ML) / (rect.width - ML - MR) * R.L;
  hoverX = Math.min(R.L, Math.max(0, x));
  drawAll(true);
}
["cvSketch", "cvN", "cvV", "cvM", "cvw"].forEach(id => {
  $(id).addEventListener("pointermove", pointerX);
  $(id).addEventListener("pointerdown", pointerX);
});
let rt = null;
window.addEventListener("resize", () => { clearTimeout(rt); rt = setTimeout(drawAll, 100); });

// ---------- phone: jump between inputs and results ----------
let resultsVisible = false;
if ("IntersectionObserver" in window) {
  new IntersectionObserver(es => {
    resultsVisible = es[0].isIntersecting;
    $("jump").textContent = resultsVisible ? "Inputs ↑" : "Results ↓";
  }, { rootMargin: "0px 0px -60% 0px" }).observe($("results"));
}
$("jump").addEventListener("click", () => {
  if (resultsVisible) window.scrollTo({ top: 0, behavior: "smooth" });
  else $("results").scrollIntoView({ behavior: "smooth" });
});
$("btnPrint").addEventListener("click", () => window.print());

renderAll();
calc();

// ---------- offline support (only works when served over https) ----------
if ("serviceWorker" in navigator && (location.protocol === "https:" || location.hostname === "localhost")) {
  window.addEventListener("load", () => navigator.serviceWorker.register("sw.js").catch(() => {}));
}
