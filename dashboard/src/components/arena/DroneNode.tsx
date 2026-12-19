import { Suspense, useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import type { Vec3 } from '../../data/types';
import { useClock } from '../../playback/hooks';
import { FallbackQuad, ModelErrorBoundary } from './PlutoModel';
import { usePlutoModel } from './usePlutoModel';

/** Pluto is 16 cm across; drawn larger so it reads in a 3 m arena. Shown in the arena legend. */
export const DRONE_VISUAL_SCALE = 2.5;
/** Half the body height at that scale, so a landed drone rests on the floor, not in it. */
const REST_HEIGHT = 0.024 * DRONE_VISUAL_SCALE;

function LoadedPluto({ rotorsRef }: { rotorsRef: React.RefObject<THREE.Object3D[] | null> }) {
  const model = usePlutoModel();
  useEffect(() => {
    rotorsRef.current = model.rotors;
  }, [model, rotorsRef]);
  return <primitive object={model.root} />;
}

interface Props {
  id: string;
  color: string;
  /** Where the model is drawn at time t (null = no data yet: hidden). */
  bodyAt: (id: string, t: number) => Vec3 | null;
  /** Optional second marker (the simulator's estimate), drawn as a hollow ring + tick. */
  ghostAt?: (id: string, t: number) => Vec3 | null;
  selected: boolean;
  onSelect: (id: string) => void;
  /** DOM labels live in an overlay outside the canvas; this node keeps its label on the drone. */
  getLabel: (id: string) => HTMLElement | null;
}

const LABEL_OFFSET_M = 0.16;

export function DroneNode({ id, color, bodyAt, ghostAt, selected, onSelect, getLabel }: Props) {
  const clock = useClock();
  const body = useRef<THREE.Group>(null);
  const marker = useRef<THREE.Group>(null);
  const rotors = useRef<THREE.Object3D[] | null>(null);
  const lineRef = useRef<THREE.Line>(null);
  const root = useRef<THREE.Group>(null);
  const ghost = useRef<THREE.Group>(null);

  const dropLine = useMemo(() => {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    const mat = new THREE.LineBasicMaterial({ color: '#dfe8f3', transparent: true });
    const line = new THREE.Line(geo, mat);
    line.frustumCulled = false;
    return line;
  }, []);

  const projected = useMemo(() => new THREE.Vector3(), []);

  useFrame((state, delta) => {
    const t = clock.getTime();
    const p = bodyAt(id, t);
    const el = getLabel(id);
    if (root.current) root.current.visible = p !== null;
    const g = ghostAt?.(id, t) ?? null;
    if (ghost.current) {
      ghost.current.visible = g !== null;
      if (g) ghost.current.position.set(g.x, Math.max(g.z, REST_HEIGHT), -g.y);
    }
    if (!p) {
      if (el) el.style.visibility = 'hidden';
      return;
    }
    const { x, y, z } = p;
    body.current?.position.set(x, Math.max(z, REST_HEIGHT), -y);
    marker.current?.position.set(x, 0.002, -y);
    const line = lineRef.current;
    if (line) {
      const pos = line.geometry.getAttribute('position') as THREE.BufferAttribute;
      pos.setXYZ(0, x, Math.max(z, REST_HEIGHT), -y);
      pos.setXYZ(1, x, 0, -y);
      pos.needsUpdate = true;
      (line.material as THREE.LineBasicMaterial).opacity = selected ? 0.95 : 0.55;
    }
    if (el) {
      const v = projected.set(x, Math.max(z, REST_HEIGHT) + LABEL_OFFSET_M, -y).project(state.camera);
      const px = (v.x * 0.5 + 0.5) * state.size.width;
      const py = (-v.y * 0.5 + 0.5) * state.size.height;
      el.style.transform = `translate(${px.toFixed(1)}px, ${py.toFixed(1)}px) translate(-50%, -100%)`;
      el.style.visibility = v.z < 1 ? 'visible' : 'hidden';
    }
    const cs = clock.getState();
    const spinning = z > 0.02 && (cs.playing || cs.live);
    if (spinning && rotors.current) {
      rotors.current.forEach((r, i) => (r.rotation.z += (i % 2 ? -1 : 1) * delta * 40));
    }
  });

  const select = (e: { stopPropagation: () => void }) => {
    e.stopPropagation();
    onSelect(id);
  };
  const setCursor = (c: string) => () => (document.body.style.cursor = c);

  return (
    <group>
      {ghostAt && (
        <group ref={ghost} visible={false}>
          {/* estimate overlay: hollow ring in the drone colour around the estimated position (models are drawn at ground truth) */}
          <mesh rotation={[-Math.PI / 2, 0, 0]}>
            <ringGeometry args={[0.2, 0.218, 48]} />
            <meshBasicMaterial color={color} transparent opacity={selected ? 0.95 : 0.6} side={THREE.DoubleSide} depthWrite={false} />
          </mesh>
          <mesh>
            <sphereGeometry args={[0.012, 12, 8]} />
            <meshBasicMaterial color="#dfe8f3" />
          </mesh>
        </group>
      )}
      <group ref={root}>
      <primitive ref={lineRef} object={dropLine} />
      <group ref={marker}>
        <mesh rotation={[-Math.PI / 2, 0, 0]}>
          <circleGeometry args={[0.022, 24]} />
          <meshBasicMaterial color="#dfe8f3" />
        </mesh>
        {selected && (
          <mesh rotation={[-Math.PI / 2, 0, 0]}>
            <ringGeometry args={[0.11, 0.13, 48]} />
            <meshBasicMaterial color={color} />
          </mesh>
        )}
      </group>
      <group ref={body} onClick={select} onPointerOver={setCursor('pointer')} onPointerOut={setCursor('')}>
        <group scale={DRONE_VISUAL_SCALE}>
          <ModelErrorBoundary fallback={<FallbackQuad color={color} />}>
            <Suspense fallback={<FallbackQuad color={color} />}>
              <LoadedPluto rotorsRef={rotors} />
            </Suspense>
          </ModelErrorBoundary>
          {/* status LED under the body: solid identity colour, no glow */}
          <mesh position={[0, -0.022, 0]} rotation={[Math.PI / 2, 0, 0]}>
            <circleGeometry args={[0.014, 20]} />
            <meshBasicMaterial color={color} side={THREE.DoubleSide} />
          </mesh>
        </group>
      </group>
      </group>
    </group>
  );
}
