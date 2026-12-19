import { buildSampleMission, SAMPLE_META } from './sampleMission';
import type { MissionSource } from './types';

/** Live Demo source: the deterministic fixture. (The Simulation tab streams ROS data via src/sim/, not through this.) */
export function createSampleSource(seed?: number): MissionSource {
  return {
    info: SAMPLE_META.source,
    load: () => Promise.resolve(buildSampleMission(seed)),
  };
}

/** The one place the app chooses its data source. */
export function getMissionSource(): MissionSource {
  return createSampleSource();
}
