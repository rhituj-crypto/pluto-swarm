/**
 * Data contract between a mission source and the dashboard UI.
 *
 * Step 1 fills it from a deterministic fixture (sampleMission.ts) for the Live Demo tab.
 * The Simulation tab (Step 2) streams ROS data through the dashboard adapter into
 * src/sim/store.ts; both end up in the shared view model src/telemetry/model.ts.
 * Topic mapping of the fields below, for a future recorded-flight source:
 *   DroneSample.cmd        <- /swarm/desired_trajectory (controller reference p)
 *   DroneSample.est        <- /swarm/Dn/estimated_state (p)
 *   DroneSample.linkRttMs  <- /swarm/Dn/telemetry (link round trip)
 *   DroneSample.obsAgeMs   <- age of the newest camera observation used by the estimator
 *   FormationSample        <- planner / executive wave + rotation state
 *   MissionEvent           <- /swarm/mission_status events
 * The UI only reads these types, so no component needs to change when the source does.
 *
 * Frame: the flight frame used by the swarm (metres, z up, origin = tape-square centre).
 */

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export type DroneId = string; // 'D1'..'Dn', as in hardware.yaml

export type MissionTask = 'circle' | 'line' | 'hover';

export type MissionPhase =
  | 'PREFLIGHT'
  | 'TAKEOFF'
  | 'SETTLE'
  | 'WAVE'
  | 'LAND'
  | 'MISSION_END'
  // the simulator executive has more phases (DISCOVER, PLAN, ACQUIRE, RECOVERY, DONE, ...)
  | (string & {});

export interface CircleFormation {
  kind: 'circle';
  centerXY: [number, number];
  radiusM: number;
  hoverHeightM: number;
  /** Whole waves around the ring (mission.yaml wave.wavelengths_across_formation). */
  wavelengths: number;
  /** Angle of drone index 0's slot at rotation 0 [rad, from +x]. */
  slotAngle0Rad: number;
  /** +1 = slots numbered counter-clockwise seen from above, -1 = clockwise. */
  slotDirection: 1 | -1;
}

export interface DataSourceInfo {
  kind: 'sample' | 'ros' | 'test' | 'log' | 'hardware' | 'dryrun' | 'fixture' | 'replay';
  /** Short label shown on the page, e.g. "Sample data". */
  label: string;
  /** Longer explanation for tooltips and landing views. */
  detail: string;
  live: boolean;
}

export interface MissionMeta {
  id: string;
  name: string;
  task: MissionTask;
  droneIds: DroneId[];
  durationS: number;
  sampleRateHz: number;
  perception: string; // e.g. 'RGB-D'
  camera: { model: string; heightM: number };
  arena: { halfXM: number; halfYM: number; maxZM: number };
  wave: { amplitudeM: number; periodS: number };
  rotation: { periodS: number };
  formation: CircleFormation;
  /** Operating limits drawn as reference lines on the charts. */
  limits: { maxLinkRttMs: number; maxObsAgeMs: number };
  source: DataSourceInfo;
}

/** One timestamped sample for one drone. */
export interface DroneSample {
  /** Seconds since mission start. */
  t: number;
  /** Commanded (reference) position. */
  cmd: Vec3;
  /** Estimated position. */
  est: Vec3;
  /** Link round-trip time [ms]. */
  linkRttMs: number;
  /** Age of the newest tracking observation [ms]. */
  obsAgeMs: number;
}

/** Planner state that shapes the planned wave ribbon at time t. */
export interface FormationSample {
  t: number;
  /** Ring rotation since the wave started [rad]. */
  rotationRad: number;
  /** Current wave amplitude after start/stop ramps [m]. */
  amplitudeM: number;
  /** Wave phase of drone index 0 [rad]. */
  wavePhaseRad: number;
}

export type EventSeverity = 'info' | 'warning' | 'fault';

export interface MissionEvent {
  t: number;
  code: string;
  severity: EventSeverity;
  message: string;
  droneId?: DroneId;
  /** Set on events that begin a phase. */
  phase?: MissionPhase;
  /** Optional length for events that last a while [s]. */
  durationS?: number;
  /** Where the event came from (executive, supervisor, estimator, link, scenario, ...). */
  source?: string;
}

export interface MissionRecording {
  meta: MissionMeta;
  /** Samples per drone, sorted by t. */
  samples: Record<DroneId, DroneSample[]>;
  formation: FormationSample[];
  events: MissionEvent[];
}

/** Anything that can supply a mission to the dashboard (fixture now, ROS in Step 2). */
export interface MissionSource {
  readonly info: DataSourceInfo;
  load(): Promise<MissionRecording>;
}
