/**
 * Messages of the READ-ONLY hardware adapter (dashboard/adapter/run_hw_adapter.py, port 8766, paths under /hw).
 * Shapes mirror pluto_dashboard_adapter/hw_ingest.py, hw_setup.py and flights.py.
 */
import type { BatchEvent } from '../sim/protocol';

export interface HwAdapterInfo {
  version: string;
  feed: 'ros' | 'fixture' | 'none';
  domainId: number;
  /** false when the adapter runs with --control (Run panel, tag hwrun) */
  readOnly: boolean;
  control?: boolean;
  rosAvailable: boolean;
  rosReason: string;
  bridgeAlive: boolean;
  camera: { webcamRelay: string; webcamUrl: string; trackerPreviewUrl: string; trackerStatusRelay: string };
  logDir: string;
  launchArgs: string | null;
}

/** est [t,x,y,z,sigma] · cmd [t,x,y,z] · tel [t,V,Vsmooth,throttleSent,rttMs,linkOk,armed,fwArmed,state,latch]
 *  · health [t,status,xyAgeMs,zAgeMs,sigma]; t = system time [s] (the hardware runs on the system clock). */
export interface HwBatch {
  type: 'hwbatch';
  source: 'ros' | 'fixture' | 'replay';
  t0: number | null;
  clock: number | null;
  est: Record<string, (number | null)[][]>;
  cmd: Record<string, (number | null)[][]>;
  tel: Record<string, unknown[][]>;
  health: Record<string, unknown[][]>;
  events: BatchEvent[];
}

export interface LinkStatus {
  state?: string;
  connected?: boolean;
  link_ok?: boolean;
  latch?: string | null;
  fw_armed?: boolean;
  rtt_ms?: number | null;
  voltage_v?: number | null;
  rc_age_s?: number | null;
  reconnects?: number;
  last_error?: string | null;
}

export interface HwStatusBlock {
  plant?: {
    dryRun?: boolean;
    model?: string;
    allLinksOk?: boolean;
    links: Record<string, LinkStatus>;
    heading: Record<string, { mode?: string; ready?: boolean; fixes?: number; residual_deg?: number }>;
    accCalibration: Record<string, { state?: string; ready?: boolean; reason?: string | null }>;
    wouldSendThrottle: Record<string, number | null>;
  };
  mission?: {
    phase?: string;
    controllerPhase?: string;
    outcome?: string | null;
    stopReason?: string | null;
    task?: string;
    tasks?: string[];
    swarmMode?: string;
    tRel?: number;
  };
  supervisor?: { swarmMode?: string; droneMode?: Record<string, string> };
  perception?: {
    ready?: boolean;
    reason?: string | null;
    error?: string | null;
    frames?: number;
    detections?: number;
    source?: string;
    calibration?: string;
    latencyMsMean?: number | null;
    latencyMsP95?: number | null;
  };
  camera?: { calibrated?: boolean; hz?: number; frames?: number; dropped?: number; source?: string };
  timeSync?: { synced?: boolean; reason?: string | null; drones?: Record<string, { offset_ms?: number; link_delay_ms?: number }> };
}

export interface Liftoff {
  kind: 'SLOW_LIFTOFF' | 'IDENTITY_MISMATCH';
  t: number;
  detail: string;
}

export interface HwStatus {
  type: 'hwstatus';
  wall: number;
  source: 'ros' | 'fixture' | 'replay';
  dryRun: boolean | null;
  t0: number | null;
  clock: number | null;
  /** Seconds since the newest message per topic key (tel/D1, est/D2, plant, mission, ...). Absent = never received. */
  ages: Record<string, number>;
  status: HwStatusBlock;
  markers: Record<string, number>;
  detectionHz: Record<string, number>;
  liftoff: Record<string, Liftoff>;
  atAltitude: number | null;
  messages: number;
  rosAvailable?: boolean;
  rosReason?: string;
  bridgeAlive?: boolean;
}

export interface HwHello {
  type: 'hello';
  adapter: HwAdapterInfo;
}

export type HwMessage = HwHello | HwBatch | HwStatus;

// ---------------------------------------------------------------- Mission Setup (/hw/api/setup)
export interface PhysicalDrone {
  physical: string;
  markerId: number;
  ip: string | null;
  port: number | null;
  profile: Record<string, number | null>;
  profileSet: string[];
}

export interface CameraMode {
  mode: 'webcam' | 'd455_local' | 'd455_tcp';
  label: string;
  tracksOn: string;
  tcpPort?: number;
}

export interface MissionSetupData {
  ok: true;
  files: { mission: string; hardware: string; launch: string };
  launchArgs: { given: Record<string, string>; source: string | null; defaults: Record<string, string> };
  effective: {
    task: string;
    waveSeconds: number | null;
    maxSeconds: number | null;
    wavePeriodS: number | null;
    waveAmplitudeM: number | null;
    rotationPeriodS: number | null;
    hoverHeightM: number | null;
    maxSpeedMps: number | null;
    staggerS: number | null;
    dryRun: boolean;
    camera: CameraMode;
    arena: {
      sizeX: number | null;
      sizeY: number | null;
      maxHeight: number | null;
      geofence: { halfX: number | null; halfY: number | null } | null;
      startArea: (number | null)[] | null;
      hardware: { sizeX: number | null; sizeY: number | null };
    };
    preflight: Record<string, number | null>;
    cameraMount: { heightM: number | null; yawDeg: number | null; calibrationFile: string | null };
    webcamPort: number;
  };
  drones: PhysicalDrone[];
  selection: { value: string; session: { runId: string; markerId: number; physical: string | null }[]; error: string | null };
  warnings: string[];
  incomplete: string[];
}

export type MissionSetupResponse = MissionSetupData | { ok: false; error: string };

// ---------------------------------------------------------------- Previous Flights (/hw/api/flights)
export interface FlightEntry {
  id: string;
  date: string | null;
  kind: string | null;
  dryRun: boolean | null;
  mission: string | null;
  waveSeconds: number | null;
  droneCount: number | null;
  runIds: string[];
  durationS: number | null;
  durationSource: string | null;
  outcome: string | null;
  outcomeSource: string | null;
  stopReason: string | null;
  complete: boolean;
  incomplete: string[];
  files: { record: boolean; report: string | null; manifest: boolean };
  has: { estimate: boolean; command: boolean; telemetry: boolean; health: boolean; detections: boolean; video: boolean };
  mappingRecorded: boolean;
  lines: number;
}

export interface FlightList {
  logDir: string;
  exists: boolean;
  flights: FlightEntry[];
  errors: string[];
}

export interface MappingRow {
  runId: string;
  markerId: number | null;
  physical: string | null;
  markerSource: string | null;
  physicalSource: string | null;
  certain: boolean;
}

export interface Manifest {
  schema?: string;
  fixture?: boolean;
  created?: number;
  createdLocal?: string;
  code?: { revision: string | null; dirty: boolean | null; note?: string };
  files?: Record<string, string>;
  launchArgs?: Record<string, string>;
  overrides?: Record<string, number>;
  effective?: Record<string, unknown>;
  camera?: { mode?: string; label?: string };
  selection?: string;
  drones?: { runId: string; markerId: number; physical: string | null }[];
  error?: string;
}

export interface FlightData {
  type: 'flight';
  entry: FlightEntry;
  batch: HwBatch;
  statusTimeline: [number, HwStatusBlock][];
  liftoff: Record<string, Liftoff>;
  atAltitude: number | null;
  runIds: string[];
  mapping: MappingRow[];
  settings: {
    manifest: Manifest | null;
    recorderConfig: Record<string, unknown>;
    report: { config?: Record<string, unknown>; outcome?: string; stop_reason?: string; mission_seconds?: number; phase_seconds?: Record<string, number> } | null;
  };
  summary: { battery: Record<string, [number, number]>; zMax: Record<string, number>; tiltMaxDeg: Record<string, number> } | null;
}
