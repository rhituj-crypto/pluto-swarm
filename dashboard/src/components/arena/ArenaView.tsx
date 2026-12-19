import { useCallback, useMemo, useRef } from 'react';
import { Canvas } from '@react-three/fiber';
import { OrbitControls } from '@react-three/drei';
import * as THREE from 'three';
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib';
import type { ArenaSpec, TelemetryModel } from '../../telemetry/model';
import { droneColor, UI } from '../../theme';
import { DroneNode, DRONE_VISUAL_SCALE } from './DroneNode';
import { WaveRibbon } from './WaveRibbon';

const CAMERA_POS: [number, number, number] = [0, 2.1, 3.1];
const TARGET: [number, number, number] = [0, 0.5, 0];

function outline(hx: number, hy: number, y: number, color: string, dashed: boolean) {
  const pts = [
    [-hx, -hy],
    [hx, -hy],
    [hx, hy],
    [-hx, hy],
    [-hx, -hy],
  ].map(([x, yy]) => new THREE.Vector3(x, y, -yy!));
  const geo = new THREE.BufferGeometry().setFromPoints(pts);
  if (!dashed) return new THREE.Line(geo, new THREE.LineBasicMaterial({ color }));
  const line = new THREE.Line(geo, new THREE.LineDashedMaterial({ color, dashSize: 0.08, gapSize: 0.06 }));
  line.computeLineDistances();
  return line;
}

function Floor({ spec }: { spec: ArenaSpec }) {
  const { arena, geofence, floorPath } = spec;
  const fence = useMemo(() => outline(arena.halfXM, arena.halfYM, 0.001, '#3a5578', false), [arena.halfXM, arena.halfYM]);
  const fenceDiffers =
    geofence !== undefined && (Math.abs(geofence.halfXM - arena.halfXM) > 0.01 || Math.abs(geofence.halfYM - arena.halfYM) > 0.01);
  const geo = useMemo(
    () => (fenceDiffers ? outline(geofence!.halfXM, geofence!.halfYM, 0.0015, '#55698a', true) : null),
    [fenceDiffers, geofence],
  );

  const path = useMemo(() => {
    if (!floorPath || floorPath.points.length < 2) return null;
    const pts = floorPath.points.map(([x, y]) => new THREE.Vector3(x, 0.002, -y));
    if (floorPath.closed) pts.push(pts[0]!.clone());
    const line = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineDashedMaterial({ color: '#8ea3bf', dashSize: 0.05, gapSize: 0.045, transparent: true, opacity: 0.7 }),
    );
    line.computeLineDistances();
    return line;
  }, [floorPath]);

  // Floor plane and grid sized to the arena (a 3 m arena keeps the Step 1 look; larger sim arenas grow).
  const size = Math.max(14, Math.ceil(Math.max(arena.halfXM, arena.halfYM) * 2 * 2.2));
  return (
    <group>
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.001, 0]}>
        <planeGeometry args={[size, size]} />
        <meshStandardMaterial color="#0a1626" roughness={0.95} metalness={0} />
      </mesh>
      <gridHelper args={[size, size * 4, '#16263b', '#122033']} position={[0, 0, 0]} />
      <primitive object={fence} />
      {geo && <primitive object={geo} />}
      {path && <primitive object={path} />}
    </group>
  );
}

interface Props {
  model: TelemetryModel;
  selectedId: string;
  onSelect: (id: string) => void;
  /** Legend text for the drone marker. */
  bodyLabel?: string;
  ghostLabel?: string;
  ribbonLabel?: string;
  /** Extra overlay content (e.g. a 'waiting for data' message). */
  children?: React.ReactNode;
}

/** Camera distance scaled to the arena: the Step 1 framing for a 3 m arena, farther for larger ones. */
function cameraFor(half: number) {
  const k = Math.max(1, half / 1.5);
  return {
    pos: [CAMERA_POS[0], CAMERA_POS[1] * k, CAMERA_POS[2] * k] as [number, number, number],
    max: 7 * k,
  };
}

export function ArenaView({ model, selectedId, onSelect, bodyLabel = 'Drone at estimated position', ghostLabel, ribbonLabel = 'Planned wave', children }: Props) {
  const half = Math.max(model.arena.arena.halfXM, model.arena.arena.halfYM);
  const cam = cameraFor(half);
  const controls = useRef<OrbitControlsImpl>(null);
  const labels = useRef<Record<string, HTMLElement | null>>({});
  const getLabel = useCallback((id: string) => labels.current[id] ?? null, []);
  const resetView = () => controls.current?.reset();

  return (
    <div className="arena">
      <Canvas
        dpr={[1, 2]}
        camera={{ position: cam.pos, fov: 34, near: 0.05, far: 60 * Math.max(1, half / 1.5) }}
        gl={{ antialias: true }}
        onCreated={({ scene }) => {
          scene.background = new THREE.Color(UI.bg);
          scene.fog = new THREE.Fog(UI.bg, 5.5 * Math.max(1, half / 1.5), 11 * Math.max(1, half / 1.5));
        }}
      >
        <hemisphereLight args={['#cfe0ff', '#0a1424', 1.4]} />
        <directionalLight position={[2, 4, 3]} intensity={2.2} />
        <directionalLight position={[-3, 2, -2]} intensity={0.8} color="#9fb8ff" />
        <Floor spec={model.arena} />
        <WaveRibbon model={model} />
        {model.droneIds.map((id, i) => (
          <DroneNode
            key={id}
            id={id}
            color={droneColor(i)}
            bodyAt={model.bodyAt}
            ghostAt={model.ghostAt}
            selected={id === selectedId}
            onSelect={onSelect}
            getLabel={getLabel}
          />
        ))}
        <OrbitControls
          ref={controls}
          target={TARGET}
          enablePan={false}
          enableDamping
          minDistance={1.6}
          maxDistance={cam.max}
          maxPolarAngle={Math.PI * 0.47}
        />
      </Canvas>

      <div className="label-layer">
        {model.droneIds.map((id, i) => (
          <button
            key={id}
            ref={(el) => {
              labels.current[id] = el;
            }}
            type="button"
            className={`drone-tag${id === selectedId ? ' is-selected' : ''}`}
            style={{ '--drone': droneColor(i) } as React.CSSProperties}
            onClick={() => onSelect(id)}
            aria-pressed={id === selectedId}
            aria-label={`Select ${id}`}
          >
            {id}
          </button>
        ))}
      </div>
      <div className="arena-legend" aria-label="Arena legend">
        <span className="legend-item">
          <span className="swatch-ribbon" aria-hidden /> {ribbonLabel}
        </span>
        <span className="legend-item">
          <span className="swatch-dot" aria-hidden /> {bodyLabel}
        </span>
        {ghostLabel && (
          <span className="legend-item">
            <span className="swatch-ring" aria-hidden /> {ghostLabel}
          </span>
        )}
        <span className="legend-item legend-note">Models drawn {DRONE_VISUAL_SCALE}× size · drag to orbit</span>
      </div>
      {children}
      <button type="button" className="ghost-btn arena-reset" onClick={resetView}>
        Reset view
      </button>
    </div>
  );
}
