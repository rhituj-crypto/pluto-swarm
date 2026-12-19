// Step 5: calibration preview (/hw/api/calibration) and Fleet Health (/hw/api/health). Offline, read-only.

export interface CalProfile {
  physical: string;
  markerId: number | null;
  hoverThrottle: number | null;
  refV: number | null;
  countsPerVolt: number | null;
  capCounts: number | null;
  lowPackBelowV: number | null;
  lowPackCounts: number | null;
}

export interface CalCandidateFlight {
  id: string;
  windows: number;
  runIds: string[];
  vMin: number | null;
  vMax: number | null;
  effRecorded: boolean;
  identity: string;
  identityCertain: boolean;
  excluded: string | null;
  default: boolean;
}

export interface CalSample {
  flight: string;
  runId: string;
  t: number;
  v: number;
  sent: number;
  need: number;
  eff: number | null;
  kept: boolean;
}

export interface CalFit {
  hoverAtRef: number;
  countsPerVolt: number;
  refV: number;
  capCounts: number | null;
  hoverAt413: number;
  slopeFixed: boolean;
  residualSd: number;
  samplesUsed: number;
  samplesTotal: number;
  flights: number;
  vMin: number;
  vMax: number;
  rmsCandidate: number;
  rmsCurrent: number | null;
  meanErrCurrent: number | null;
  capFromV: number | null;
  at: Record<string, { current: number | null; candidate: number }>;
  curveCurrent: [number, number | null][];
  curveCandidate: [number, number][];
  effMinusProfile: number | null;
}

export interface CalExport {
  available: boolean;
  reason?: string;
  file?: string;
  diff?: string;
  note?: string;
  filename?: string;
  apply?: string;
}

export interface Calibration {
  type: 'calibration';
  physical: string;
  markerId: number | null;
  profile: CalProfile;
  refFitter: number;
  countsPerMps2: number;
  logDir: string;
  candidates: CalCandidateFlight[];
  defaultFlights: string[];
  usedFlights: string[];
  rejectedSelection: string[];
  selection: string;
  limitations: string[];
  warnings: string[];
  samples: CalSample[];
  fit: CalFit | null;
  status: 'candidate' | 'insufficient';
  statusReason?: string | null;
  export: CalExport | null;
}

export type HealthStatus = 'typical' | 'watch' | 'insufficient';

export interface HealthTrigger {
  flight: string;
  runId: string;
  value: number;
  deviation: number;
  at: number | null;
  baselineMedian: number;
  band: number;
  baselineFlights: string[];
}

export interface HealthMetric {
  key: string;
  group: 'aircraft' | 'link' | 'tracking';
  label: string;
  unit: string;
  what: string;
  floor: number;
  status: HealthStatus;
  reason?: string;
  series: { flight: string; runId: string; value: number; at: number | null; identityCertain: boolean }[];
  triggers?: HealthTrigger[];
  baseline?: { median: number; band: number; flights: string[]; rule: string };
}

export interface HealthDrone {
  physical: string;
  markerId: number | null;
  flights: number;
  flightIds: string[];
  metrics: HealthMetric[];
  groups: Record<'aircraft' | 'link' | 'tracking', HealthStatus>;
  limitations: { kind: string; text: string; flights: string[] }[];
}

export interface FleetHealthData {
  type: 'fleetHealth';
  logDir: string;
  drones: HealthDrone[];
  skipped: string[];
  unmapped: { flight: string; marker: number; text: string }[];
  rules: { baselineMin: number; recent: number };
  excludedKinds: string;
}

/** #/flights/<run>?drone=D2&at=<epoch s>: open a replay on that drone at the evidence time. */
export function replayHref(flight: string, runId?: string, at?: number | null): string {
  const q = new URLSearchParams();
  if (runId) q.set('drone', runId);
  if (at !== null && at !== undefined) q.set('at', at.toFixed(2));
  const qs = q.toString();
  return `#/flights/${encodeURIComponent(flight)}${qs ? `?${qs}` : ''}`;
}

export const STATUS_LABEL: Record<HealthStatus, string> = { typical: 'Typical', watch: 'Watch', insufficient: 'Insufficient data' };
