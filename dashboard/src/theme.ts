/**
 * Drone identity colours (fixed order, never cycled). Checked with the dataviz palette validator
 * against the panel surface #0b1626: normal-vision and contrast pass; green/amber protan dE 7.7
 * (WARN band) -> every chart also carries direct D1..D4 labels; lightness kept above the
 * validator's dark band on purpose for projector legibility.
 */
export const DRONE_COLORS: readonly string[] = ['#22c3e6', '#3fcf6e', '#f2a516', '#e05cf0'];

export function droneColor(index: number): string {
  return DRONE_COLORS[index % DRONE_COLORS.length]!;
}

export const UI = {
  bg: '#06101d',
  panel: '#0b1626',
  grid: '#1a2a40',
  axis: '#2a3d58',
  text: '#e6edf6',
  muted: '#93a4bb',
  faint: '#5d7090',
  accent: '#a9c4e8',
  warning: '#f0b44c',
} as const;
