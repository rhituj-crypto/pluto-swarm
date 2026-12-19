/**
 * Messages of the dashboard adapter (dashboard/adapter/pluto_dashboard_adapter/server.py).
 * Times in batches are ROS simulated time [s] (header stamps, /clock); the browser plots t - t0,
 * where t0 = the first simulated time the adapter saw in this run.
 */
export type ProcessState = 'idle' | 'starting' | 'running' | 'completed' | 'stopped' | 'failed';

export interface ProcessSnapshot {
  state: ProcessState;
  detail: string;
  runId: string | null;
  pid: number | null;
  startedWall: number | null;
  endedWall: number | null;
  exitCode: number | null;
  missionOutcome: string | null;
  command: string | null;
  consoleTail: string[];
}

export interface AdapterInfo {
  version: string;
  /** 'ros' = rclpy bridge on the simulation's domain; 'test' = synthetic test feed (no ROS). */
  feed: 'ros' | 'test';
  domainId: number;
  localhostOnly: boolean;
  rosAvailable: boolean;
  rosReason: string | null;
  launchAvailable: boolean;
  launchReason: string | null;
  repo: string;
}

export interface ScenarioOption {
  name: string;
  valid: boolean;
  problems: string[];
  category?: string;
  description?: string;
  drones?: number;
  task?: string;
  waveSeconds?: number;
  seed?: number;
  faults?: { kind: string; drone?: string; t0?: number; t1?: number }[];
  launchArgs?: Record<string, unknown>;
}

export interface LaunchOptions {
  defaults: { formation: string; drones: number; waveSeconds: number; seed: number; speed: string; scenario: string | null };
  formations: string[];
  drones: { min: number; max: number };
  waveSeconds: { min: number; max: number };
  speed: { min: number; max: number };
  seedMax: number;
  scenarios: ScenarioOption[];
}

export interface EffectiveConfig {
  paramsFile: string;
  physics: string;
  arena: { halfXM: number; halfYM: number; maxZM: number };
  geofence: { halfXM: number; halfYM: number };
  hoverHeightM: number;
  wave: { amplitudeM: number; periodS: number; wavelengths: number };
  rotation: { periodS: number | null };
  circle: { radiusM: number; centerXY: [number, number] };
  line: { axis: string; centerXY: [number, number]; spacingM: number };
  cameraHeightM: number;
}

export interface RunConfig {
  formation: string;
  tasks: string[];
  drones: number;
  droneIds: string[];
  waveSeconds: number;
  seed: number;
  speed: number;
  scenario: string | null;
  faults: { kind: string; drone?: string; t0?: number; t1?: number }[];
  launchArgs: Record<string, unknown>;
}

export interface RunInfo {
  type: 'run';
  runId: string;
  config: RunConfig;
  effective: EffectiveConfig;
  warnings: string[];
  runDir: string;
  command: string;
}

export interface PlantRow {
  achievedRtf: number | null;
  requestedRtf: number | null;
  rcTransportMeanMs: number | null;
  rcTransportMaxMs: number | null;
  rcPacketsSent: number | null;
  rcPacketsLost: number | null;
  model: string | null;
  hardLandings: number | null;
}

export interface MetricsRow {
  trackingRmseM: number | null;
  maxPositionErrorM: number | null;
  gcsRmseM: number | null;
  minSeparationM: number | null;
  trackedSamples: number | null;
  phase: string | null;
}

export interface MissionRow {
  phase: string | null;
  outcome: string | null;
  stopReason: string | null;
  task: string | null;
  missionT0: number | null;
  swarmMode: string | null;
}

export interface BatchEvent {
  t: number;
  code: string;
  severity: 'info' | 'warning' | 'fault';
  message: string;
  droneId?: string;
  phase?: string;
  durationS?: number;
  source?: string;
}

export interface Batch {
  type: 'batch';
  runId: string;
  t0: number | null;
  clock: number | null;
  missionT0: number | null;
  gt: Record<string, number[][]>;
  est: Record<string, number[][]>;
  cmd: Record<string, number[][]>;
  health: Record<string, (number | string | null)[][]>;
  link: Record<string, (number | boolean)[][]>;
  plant: [number, PlantRow][];
  metrics: [number, MetricsRow][];
  mission: [number, MissionRow][];
  events: BatchEvent[];
}

export interface Heartbeat {
  type: 'heartbeat';
  wall: number;
  clock: number | null;
  runId: string | null;
  /** Seconds since the adapter last received a ROS (or test-feed) message for this run. */
  rosAgeS: number | null;
  bridgeAlive: boolean;
  processState: ProcessState;
}

export interface Hello {
  type: 'hello';
  adapter: AdapterInfo;
  options: LaunchOptions;
  process: ProcessSnapshot;
  run: RunInfo | null;
}

export type ServerMessage = Hello | RunInfo | Batch | Heartbeat | ({ type: 'process' } & ProcessSnapshot);

export interface StartRequest {
  formation: string;
  drones: number;
  waveSeconds: number;
  seed: number;
  speed: string;
  scenario: string | null;
}
