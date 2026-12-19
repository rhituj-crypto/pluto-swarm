/**
 * Time alignment and error measures on the buffered streams. Every comparison interpolates one stream
 * at the other's ROS stamps; nothing is matched by arrival order.
 */
import type { Vec3 } from '../data/types';
import { lastAtOrBefore } from '../telemetry/scale';
import type { Series } from './store';

/** A command / estimate counts as "at t" only if a sample lies within this gap on both sides. */
export const ALIGN_MAX_GAP_S = 0.5;

/** Position of a 3-column series at t, linear between neighbours; null outside the data or across a gap. */
export function posAt(s: Series, t: number, maxGap = ALIGN_MAX_GAP_S, holdAfterS = 0): Vec3 | null {
  const n = s.n;
  if (!n) return null;
  const i = lastAtOrBefore(s.t, n, t);
  const [cx, cy, cz] = s.cols as [Float64Array, Float64Array, Float64Array];
  if (i < 0) return null;
  if (i === n - 1) {
    if (t - s.t[i]! > holdAfterS + 1e-9) return null;
    return { x: cx[i]!, y: cy[i]!, z: cz[i]! };
  }
  const t0 = s.t[i]!;
  const t1 = s.t[i + 1]!;
  if (t1 - t0 > maxGap) {
    return t - t0 <= maxGap / 2 ? { x: cx[i]!, y: cy[i]!, z: cz[i]! } : null;
  }
  const f = t1 > t0 ? (t - t0) / (t1 - t0) : 0;
  return {
    x: cx[i]! + (cx[i + 1]! - cx[i]!) * f,
    y: cy[i]! + (cy[i + 1]! - cy[i]!) * f,
    z: cz[i]! + (cz[i + 1]! - cz[i]!) * f,
  };
}

/** Value of column k at t (step: last sample at or before t), null before the first. */
export function stepAt(s: Series, k: number, t: number): number | null {
  const i = lastAtOrBefore(s.t, s.n, t);
  return i < 0 ? null : s.cols[k]![i]!;
}

/** Value of column k at t, linear; null outside the data or across a gap. */
export function valueAt(s: Series, k: number, t: number, maxGap = ALIGN_MAX_GAP_S): number | null {
  const i = lastAtOrBefore(s.t, s.n, t);
  if (i < 0) return null;
  const c = s.cols[k]!;
  if (i === s.n - 1) return t - s.t[i]! <= maxGap / 2 ? c[i]! : null;
  const t0 = s.t[i]!;
  const t1 = s.t[i + 1]!;
  if (t1 - t0 > maxGap) return t - t0 <= maxGap / 2 ? c[i]! : null;
  return c[i]! + (c[i + 1]! - c[i]!) * ((t - t0) / (t1 - t0 || 1));
}

export interface ErrorSeries {
  t: Float64Array;
  xy: Float64Array;
  z: Float64Array;
  d3: Float64Array;
}

/**
 * Error of `a` against `b`, evaluated at a's stamps with b interpolated there:
 * tracking = truth (a) vs command (b); estimation = estimate (a) vs truth (b).
 * Samples where b has no data within ALIGN_MAX_GAP_S are left out (NaN).
 */
export function errorSeries(a: Series, b: Series): ErrorSeries {
  const n = a.n;
  const t = a.times();
  const xy = new Float64Array(n);
  const z = new Float64Array(n);
  const d3 = new Float64Array(n);
  const [ax, ay, az] = a.cols as [Float64Array, Float64Array, Float64Array];
  for (let i = 0; i < n; i++) {
    const p = posAt(b, t[i]!);
    if (!p) {
      xy[i] = z[i] = d3[i] = NaN;
      continue;
    }
    const dx = ax[i]! - p.x;
    const dy = ay[i]! - p.y;
    const dz = az[i]! - p.z;
    xy[i] = Math.hypot(dx, dy);
    z[i] = Math.abs(dz);
    d3[i] = Math.hypot(dx, dy, dz);
  }
  return { t, xy, z, d3 };
}

export interface Rms {
  rms: number | null;
  max: number | null;
  n: number;
}

/** RMS and max of finite values with tFrom <= t <= tTo. */
export function rms(t: ArrayLike<number>, v: ArrayLike<number>, tFrom = -Infinity, tTo = Infinity): Rms {
  let s = 0;
  let m = 0;
  let n = 0;
  for (let i = 0; i < v.length; i++) {
    const ti = t[i]!;
    const vi = v[i]!;
    if (ti < tFrom || ti > tTo || !Number.isFinite(vi)) continue;
    s += vi * vi;
    m = Math.max(m, vi);
    n++;
  }
  return n ? { rms: Math.sqrt(s / n), max: m, n } : { rms: null, max: null, n: 0 };
}

/** Algebraic (Kasa) circle fit through xy points; null if degenerate. */
export function fitCircle(pts: { x: number; y: number }[]): { cx: number; cy: number; r: number } | null {
  const n = pts.length;
  if (n < 3) return null;
  let sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0;
  for (const p of pts) {
    const zz = p.x * p.x + p.y * p.y;
    sx += p.x; sy += p.y; sxx += p.x * p.x; syy += p.y * p.y; sxy += p.x * p.y;
    sxz += p.x * zz; syz += p.y * zz; sz += zz;
  }
  // [sxx sxy sx; sxy syy sy; sx sy n] [a b c]' = [sxz syz sz]'  with  x^2+y^2 = a x + b y + c
  const A = [
    [sxx, sxy, sx],
    [sxy, syy, sy],
    [sx, sy, n],
  ];
  const B = [sxz, syz, sz];
  const sol = solve3(A, B);
  if (!sol) return null;
  const [a, b, c] = sol;
  const cx = a / 2;
  const cy = b / 2;
  const r2 = c + cx * cx + cy * cy;
  if (!(r2 > 0)) return null;
  return { cx, cy, r: Math.sqrt(r2) };
}

export function solve3(A: number[][], B: number[]): [number, number, number] | null {
  const det = (m: number[][]) =>
    m[0]![0]! * (m[1]![1]! * m[2]![2]! - m[1]![2]! * m[2]![1]!) -
    m[0]![1]! * (m[1]![0]! * m[2]![2]! - m[1]![2]! * m[2]![0]!) +
    m[0]![2]! * (m[1]![0]! * m[2]![1]! - m[1]![1]! * m[2]![0]!);
  const D = det(A);
  if (Math.abs(D) < 1e-12) return null;
  const col = (k: number) => A.map((row, i) => row.map((v, j) => (j === k ? B[i]! : v)));
  return [det(col(0)) / D, det(col(1)) / D, det(col(2)) / D];
}

/**
 * Height around a ring through the drones' commanded heights:
 * z(θ) = h + a cos(wθ) + b sin(wθ), w = wavelengths around the formation (least squares, ≥ 3 drones),
 * else periodic linear interpolation between the drones.
 */
export function ringHeight(angles: number[], zs: number[], wavelengths: number): (theta: number) => number {
  const n = angles.length;
  if (n >= 3 && wavelengths > 0) {
    const rows = angles.map((a) => [1, Math.cos(wavelengths * a), Math.sin(wavelengths * a)]);
    const AtA = [0, 1, 2].map((i) => [0, 1, 2].map((j) => rows.reduce((s, r) => s + r[i]! * r[j]!, 0)));
    const AtB = [0, 1, 2].map((i) => rows.reduce((s, r, k) => s + r[i]! * zs[k]!, 0));
    const sol = solve3(AtA, AtB);
    if (sol) {
      const [h, a, b] = sol;
      const resid = Math.sqrt(rows.reduce((s, r, k) => s + (h + a * r[1]! + b * r[2]! - zs[k]!) ** 2, 0) / n);
      if (resid < 0.03) return (th) => h + a * Math.cos(wavelengths * th) + b * Math.sin(wavelengths * th);
    }
  }
  const order = angles.map((a, i) => ({ a: ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI), z: zs[i]! })).sort((p, q) => p.a - q.a);
  return (th) => {
    if (order.length === 1) return order[0]!.z;
    const t = ((th % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
    for (let k = 0; k < order.length; k++) {
      const p = order[k]!;
      const q = order[(k + 1) % order.length]!;
      const qa = k + 1 < order.length ? q.a : q.a + 2 * Math.PI;
      const tt = t < p.a ? t + 2 * Math.PI : t;
      if (tt >= p.a && tt <= qa) return p.z + (q.z - p.z) * ((tt - p.a) / (qa - p.a || 1));
    }
    return order[0]!.z;
  };
}
