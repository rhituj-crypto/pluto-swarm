import { Component, type ReactNode } from 'react';

/** Plain quad shape used while the meshes load or if they fail to load. */
export function FallbackQuad({ color }: { color: string }) {
  return (
    <group>
      <mesh>
        <boxGeometry args={[0.06, 0.03, 0.06]} />
        <meshStandardMaterial color="#20252d" />
      </mesh>
      {[45, 135, 225, 315].map((deg) => {
        const a = (deg * Math.PI) / 180;
        return (
          <group key={deg} rotation={[0, a, 0]}>
            <mesh position={[0.045, 0, 0]}>
              <boxGeometry args={[0.09, 0.01, 0.012]} />
              <meshStandardMaterial color="#2b313a" />
            </mesh>
            <mesh position={[0.09, 0.012, 0]}>
              <cylinderGeometry args={[0.036, 0.036, 0.004, 24]} />
              <meshStandardMaterial color="#9aa3ad" transparent opacity={0.55} />
            </mesh>
          </group>
        );
      })}
      <mesh position={[0, -0.018, 0]}>
        <cylinderGeometry args={[0.012, 0.012, 0.004, 16]} />
        <meshBasicMaterial color={color} />
      </mesh>
    </group>
  );
}

export class ModelErrorBoundary extends Component<
  { fallback: ReactNode; children: ReactNode },
  { failed: boolean }
> {
  state = { failed: false };
  static getDerivedStateFromError() {
    return { failed: true };
  }
  render() {
    return this.state.failed ? this.props.fallback : this.props.children;
  }
}
