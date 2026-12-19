/**
 * What the shared views (arena, charts, readout, timeline, scrubber) read. Two builders fill it:
 *   fromRecording.ts  - the Step 1 deterministic sample mission (Live Demo)
 *   sim/fromLiveStore - the ROS simulation stream from the dashboard adapter (Simulation tab)
 * Time t is seconds on the model's own axis (sample: mission time; ROS: simulated time since the run's first sample).
 */
import type { DataSourceInfo, MissionEvent, Vec3 } from '../data/types';

export type LineStyle = 'solid' | 'dashed' | 'dotted';

export interface SeriesLine {
  /** Drone this line belongs to (colour + selection); null = swarm-wide line drawn in a neutral colour. */
  droneId: string | null;
  t: ArrayLike<number>;
  v: ArrayLike<number>;
  style: LineStyle;
  /** Draw only for the selected drone (e.g. the estimate overlay). */
  selectedOnly?: boolean;
  /** Break the line where samples are further apart than this [s]. */
  maxGapS?: number;
}

export interface Band {
  t0: number;
  t1: number;
  droneId?: string | null;
  kind: 'warning' | 'fault' | 'info';
  label?: string;
}

export interface TooltipRow {
  key: string;
  label: string;
  droneId: string | null;
  value: string;
}

export interface PlotSpec {
  key: string;
  title: string;
  unit: string;
  /** Second title line, e.g. where the values come from. */
  note?: string;
  weight: number;
  domain: [number, number];
  ticks: number[];
  tickFormat: (v: number) => string;
  digits: number;
  lines: SeriesLine[];
  /** Value of a drone at t for the cursor dots and direct labels (null = no data there). */
  valueAt: (droneId: string, t: number) => number | null;
  /** Tooltip rows at t; default: valueAt for every drone. */
  tooltipAt?: (t: number) => TooltipRow[];
  limit?: { value: number; label: string };
  bands?: Band[];
  /** Show the D1..Dn direct labels at the cursor in this plot. */
  directLabels?: boolean;
}

export interface LegendItem {
  style: LineStyle | 'band';
  label: string;
}

export interface ReadoutRow {
  label: string;
  value: string;
  unit: string;
  warn?: string;
  testId?: string;
}

export interface RibbonShape {
  points: Vec3[];
  /** Continuous drone index (0..n) of each point, for the colour blend. */
  slot: number[];
  /** Optional explicit colour blend per point: [drone index a, drone index b, weight of b]. Overrides slot. */
  blend?: [number, number, number][];
  closed: boolean;
  /** 0..1 brightness (dim before the formation flies, or after landing starts). */
  level: number;
  /** Slow twist of the strand bundle [rad]. */
  twistPhase: number;
}

export interface ArenaSpec {
  arena: { halfXM: number; halfYM: number };
  geofence?: { halfXM: number; halfYM: number };
  /** Dashed planned path drawn on the floor. */
  floorPath: { points: [number, number][]; closed: boolean } | null;
}

export interface TimelinePhase {
  t0: number;
  t1: number;
  phase: string;
}

export interface TelemetryModel {
  /** Changes whenever the data changes (live models grow). */
  version: number;
  source: DataSourceInfo;
  droneIds: string[];
  tStart: number;
  tEnd: number;
  /** Axis title under the charts. */
  timeLabel: string;
  /** Width of the plot-title column [px] (default 132). */
  chartLeftPx?: number;
  plots: PlotSpec[];
  legend: LegendItem[];
  events: MissionEvent[];
  phases: TimelinePhase[];
  /** Vertical phase markers drawn across the charts. */
  phaseMarks: { t: number; label: string }[];
  arena: ArenaSpec;
  phaseAt: (t: number) => string;
  /** Where the drone model is drawn (sample: estimate; simulator: ground truth). */
  bodyAt: (droneId: string, t: number) => Vec3 | null;
  /** Optional second marker (simulator: the estimate overlay). */
  ghostAt?: (droneId: string, t: number) => Vec3 | null;
  ribbonAt: (t: number) => RibbonShape | null;
  readout: (droneId: string, t: number) => ReadoutRow[];
}
