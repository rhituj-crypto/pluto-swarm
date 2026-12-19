/**
 * Deterministic sample mission for the Step 1 preview. NOT flight data.
 *
 * Shape follows the repo's circle task (src/swarm_v4/config/mission.yaml): 4 drones on a 0.85 m
 * circle, hover 1.00 m, wave 0.20 m / 6 s with one wavelength around the ring, rotation 28 s,
 * 2 s take-off stagger, firmware-style landing at 0.5 m/s. Link stalls repeat on the 15.36 s
 * Wi-Fi AP cycle seen in real logs; one short camera occlusion on D3 shows a stale estimate.
 * Same seed -> same numbers on every load.
 */
import { plannedHeightAt, slotAngle } from './query';
import type {
  DroneSample,
  FormationSample,
  MissionEvent,
  MissionMeta,
  MissionRecording,
} from './types';

export const SAMPLE_SEED = 42;

// ---- timeline [s] ---------------------------------------------------------------------------
const DURATION_S = 78;
const RATE_HZ = 20;
const TAKEOFF_START_S = 1;
const STAGGER_S = 2;
const CLIMB_S = 6;
const WAVE_START_S = 16;
const WAVE_END_S = 70;
const WAVE_RAMP_S = 3;
const ROT_RAMP_S = 5;
const LAND_START_S = 70.5;
const MISSION_END_S = 74;
const LINK_STALLS_S = [16.4, 31.8, 47.1, 62.5]; // 15.36 s AP cycle
const ROTATION_SIGN = -1; // ring turns clockwise seen from above
const OCCLUSION = { droneIndex: 2, startS: 52.3, lengthS: 0.45 };

// Per-drone character (D3 = weakest airframe in the repo notes, so it tracks a little worse).
const DRONE_PROFILE = [
  { lagS: 0.14, sigmaXY: 0.011, sigmaZ: 0.016, rttBase: 10 },
  { lagS: 0.17, sigmaXY: 0.014, sigmaZ: 0.02, rttBase: 13 },
  { lagS: 0.21, sigmaXY: 0.02, sigmaZ: 0.027, rttBase: 12 },
  { lagS: 0.16, sigmaXY: 0.015, sigmaZ: 0.019, rttBase: 15 },
];

export const SAMPLE_META: MissionMeta = {
  id: 'sample-circle-wave-seed42',
  name: 'Circle wave (sample)',
  task: 'circle',
  droneIds: ['D1', 'D2', 'D3', 'D4'],
  durationS: DURATION_S,
  sampleRateHz: RATE_HZ,
  perception: 'RGB-D',
  camera: { model: 'RealSense D455F', heightM: 2.94 },
  arena: { halfXM: 1.5, halfYM: 1.5, maxZM: 2.0 },
  wave: { amplitudeM: 0.2, periodS: 6 },
  rotation: { periodS: 28 },
  formation: {
    kind: 'circle',
    centerXY: [0, 0],
    radiusM: 0.85,
    hoverHeightM: 1.0,
    wavelengths: 1,
    slotAngle0Rad: Math.PI / 2,
    slotDirection: -1,
  },
  limits: { maxLinkRttMs: 150, maxObsAgeMs: 350 },
  source: {
    kind: 'sample',
    label: 'Sample data',
    detail: `Deterministic sample mission (seed ${SAMPLE_SEED}), generated in the browser. Not a recorded flight.`,
    live: false,
  },
};

// ---- helpers --------------------------------------------------------------------------------
function mulberry32(seed: number) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function gaussian(rand: () => number) {
  const u = Math.max(rand(), 1e-12);
  const v = rand();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

/** Quintic smoothstep on [0, 1]. */
const smooth = (x: number) => {
  const c = Math.min(1, Math.max(0, x));
  return c * c * c * (c * (c * 6 - 15) + 10);
};

/** AR(1) noise generator with the given standard deviation and correlation per step. */
function ar1(rand: () => number, sigma: number, rho: number) {
  let v = 0;
  const k = sigma * Math.sqrt(1 - rho * rho);
  return () => (v = rho * v + k * gaussian(rand));
}

// ---- planner state --------------------------------------------------------------------------
function amplitudeAt(t: number, A: number) {
  if (t < WAVE_START_S || t > WAVE_END_S) return 0;
  return A * Math.min(smooth((t - WAVE_START_S) / WAVE_RAMP_S), smooth((WAVE_END_S - t) / WAVE_RAMP_S));
}

function angularRateAt(t: number, omega: number) {
  if (t < WAVE_START_S || t > WAVE_END_S) return 0;
  return omega * Math.min(smooth((t - WAVE_START_S) / ROT_RAMP_S), smooth((WAVE_END_S - t) / ROT_RAMP_S));
}

function buildFormation(meta: MissionMeta): FormationSample[] {
  const omega = ROTATION_SIGN * ((2 * Math.PI) / meta.rotation.periodS);
  const fine = 10; // integrate rotation at 10x the sample rate
  const dt = 1 / (meta.sampleRateHz * fine);
  const n = Math.round(meta.durationS * meta.sampleRateHz);
  const out: FormationSample[] = [];
  let rot = 0;
  for (let i = 0; i <= n; i++) {
    const t = i / meta.sampleRateHz;
    out.push({
      t,
      rotationRad: rot,
      amplitudeM: amplitudeAt(t, meta.wave.amplitudeM),
      wavePhaseRad: t < WAVE_START_S ? 0 : (2 * Math.PI * (t - WAVE_START_S)) / meta.wave.periodS,
    });
    for (let j = 0; j < fine; j++) rot += angularRateAt(t + j * dt, omega) * dt;
  }
  return out;
}

// ---- commanded trajectory -------------------------------------------------------------------
function landingDrop(tau: number) {
  // 0.5 m/s descent ramped in at 1.5 m/s^2 (mission.yaml landing.style: firmware)
  if (tau <= 0) return 0;
  const tRamp = 0.5 / 1.5;
  return tau < tRamp ? 0.75 * tau * tau : 0.5 * (tau - tRamp) + 0.75 * tRamp * tRamp;
}

function commandAt(meta: MissionMeta, formation: FormationSample[], k: number, t: number) {
  const f = meta.formation;
  const n = meta.droneIds.length;
  const idx = Math.min(formation.length - 1, Math.max(0, Math.round(t * meta.sampleRateHz)));
  const state = formation[idx]!;
  const angle = slotAngle(f, k, n, state.rotationRad);
  const x = f.centerXY[0] + f.radiusM * Math.cos(angle);
  const y = f.centerXY[1] + f.radiusM * Math.sin(angle);
  const armS = TAKEOFF_START_S + k * STAGGER_S;
  let z: number;
  if (t < armS) z = 0;
  else if (t < armS + CLIMB_S) z = f.hoverHeightM * smooth((t - armS) / CLIMB_S);
  else if (t < LAND_START_S) z = plannedHeightAt(f, state, angle);
  else z = Math.max(0, f.hoverHeightM - landingDrop(t - LAND_START_S));
  return { x, y, z, armed: t >= armS && t < LAND_START_S + 3 };
}

// ---- build ----------------------------------------------------------------------------------
export function buildSampleMission(seed = SAMPLE_SEED): MissionRecording {
  const meta: MissionMeta = SAMPLE_META;
  const formation = buildFormation(meta);
  const n = Math.round(meta.durationS * meta.sampleRateHz);
  const samples: Record<string, DroneSample[]> = {};

  meta.droneIds.forEach((id, k) => {
    const p = DRONE_PROFILE[k % DRONE_PROFILE.length]!;
    const rand = mulberry32(seed * 1000 + k * 7919);
    const nx = ar1(rand, p.sigmaXY, 0.93);
    const ny = ar1(rand, p.sigmaXY, 0.93);
    const nz = ar1(rand, p.sigmaZ, 0.9);
    const nr = ar1(rand, 2.2, 0.6);
    const stallPeak = LINK_STALLS_S.map(() => 70 + rand() * 60);
    const out: DroneSample[] = [];
    let drift = { x: 0, y: 0, z: 0 };

    for (let i = 0; i <= n; i++) {
      const t = i / meta.sampleRateHz;
      const c = commandAt(meta, formation, k, t);
      const lagged = commandAt(meta, formation, k, Math.max(0, t - p.lagS));
      const ex = nx();
      const ey = ny();
      const ez = nz();
      const flying = c.armed && lagged.z > 0.03;
      const noiseScale = flying ? 1 : 0.15;
      const est = {
        x: lagged.x + ex * noiseScale,
        y: lagged.y + ey * noiseScale,
        z: Math.max(0, lagged.z + ez * noiseScale),
      };

      // Camera observation age: processing time + time since the last 30 fps frame.
      let obsAgeMs = 18 + rand() * 33;
      if (k === OCCLUSION.droneIndex) {
        const since = t - OCCLUSION.startS;
        if (since >= 0 && since <= OCCLUSION.lengthS) {
          obsAgeMs += since * 1000;
          drift = { x: 0.11 * since, y: -0.07 * since, z: -0.05 * since }; // dead-reckoning drift
        } else if (since > OCCLUSION.lengthS && since < OCCLUSION.lengthS + 0.3) {
          const fade = 1 - (since - OCCLUSION.lengthS) / 0.3; // estimate snaps back on re-detection
          drift = { x: drift.x * fade, y: drift.y * fade, z: drift.z * fade };
        } else {
          drift = { x: 0, y: 0, z: 0 };
        }
        est.x += drift.x;
        est.y += drift.y;
        est.z = Math.max(0, est.z + drift.z);
      }

      // Link round trip: base + jitter, plus the shared AP-cycle stalls.
      let linkRttMs = Math.max(4, p.rttBase + nr());
      LINK_STALLS_S.forEach((s, j) => {
        const u = (t - s) / 0.35;
        if (u >= 0 && u <= 1) linkRttMs += stallPeak[j]! * Math.sin(Math.PI * u);
      });

      out.push({ t, cmd: { x: c.x, y: c.y, z: c.z }, est, linkRttMs, obsAgeMs });
    }
    samples[id] = out;
  });

  const events: MissionEvent[] = [
    { t: 0, code: 'PREFLIGHT_OK', severity: 'info', phase: 'PREFLIGHT', message: 'Preflight passed: 4 drones on the 0.85 m circle' },
    { t: TAKEOFF_START_S, code: 'TAKEOFF', severity: 'info', phase: 'TAKEOFF', message: 'Take-off, 2.0 s stagger' },
    ...meta.droneIds.map((id, k) => ({
      t: TAKEOFF_START_S + k * STAGGER_S,
      code: 'ARMED',
      severity: 'info' as const,
      droneId: id,
      message: `${id} armed and lifting off`,
    })),
    { t: TAKEOFF_START_S + 3 * STAGGER_S + CLIMB_S, code: 'SETTLE', severity: 'info', phase: 'SETTLE', message: 'All drones at hover height (1.00 m)' },
    { t: WAVE_START_S, code: 'WAVE_START', severity: 'info', phase: 'WAVE', message: 'Circle wave: 0.20 m, 6 s period, rotation 28 s' },
    ...LINK_STALLS_S.map((s) => ({
      t: s,
      code: 'LINK_STALL',
      severity: 'warning' as const,
      durationS: 0.35,
      message: 'Wi-Fi stall on all links (AP cycle)',
    })),
    {
      t: OCCLUSION.startS,
      code: 'VISION_OCCLUSION',
      severity: 'warning',
      droneId: meta.droneIds[OCCLUSION.droneIndex],
      durationS: OCCLUSION.lengthS,
      message: `${meta.droneIds[OCCLUSION.droneIndex]} marker not seen for ${OCCLUSION.lengthS.toFixed(2)} s`,
    },
    { t: LAND_START_S, code: 'LAND', severity: 'info', phase: 'LAND', message: 'Landing, 0.5 m/s' },
    { t: MISSION_END_S, code: 'MISSION_END', severity: 'info', phase: 'MISSION_END', message: 'Mission completed' },
  ];
  events.sort((a, b) => a.t - b.t);

  return { meta, samples, formation, events };
}
