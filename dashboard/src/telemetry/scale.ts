/** Small axis helpers shared by the model builders. */
export function niceMax(v: number, steps: number[]): number {
  return steps.find((s) => s >= v) ?? steps[steps.length - 1]!;
}

export function range(max: number, step: number): number[] {
  return Array.from({ length: Math.floor(max / step + 1e-9) + 1 }, (_, i) => +(i * step).toFixed(4));
}

/** Index of the last element of a sorted array <= t (-1 if t is before the first). */
export function lastAtOrBefore(ts: ArrayLike<number>, n: number, t: number): number {
  if (n === 0 || t < ts[0]!) return -1;
  let lo = 0;
  let hi = n - 1;
  if (t >= ts[hi]!) return hi;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (ts[mid]! <= t) lo = mid;
    else hi = mid;
  }
  return lo;
}

/** Time-axis tick step for a span [s]. */
export function timeTickStep(span: number): number {
  if (span <= 30) return 5;
  if (span <= 120) return 15;
  if (span <= 300) return 30;
  if (span <= 900) return 120;
  return 300;
}
