import { useMemo } from 'react';
import { useLoader } from '@react-three/fiber';
import * as THREE from 'three';
import { ColladaLoader } from 'three/examples/jsm/loaders/ColladaLoader.js';

// Meshes come straight from the ROS package (Pluto 1.2 / Primus V5, generated from Fusion).
import baseUrl from '../../../../src/swarm_v4/models/pluto_1_2/meshes/base_link.dae?url';
import rotor0Url from '../../../../src/swarm_v4/models/pluto_1_2/meshes/rotor_0.dae?url';
import rotor1Url from '../../../../src/swarm_v4/models/pluto_1_2/meshes/rotor_1.dae?url';
import rotor2Url from '../../../../src/swarm_v4/models/pluto_1_2/meshes/rotor_2.dae?url';
import rotor3Url from '../../../../src/swarm_v4/models/pluto_1_2/meshes/rotor_3.dae?url';

/** Rotor joint positions from models/pluto_1_2/model.sdf [m, Z up]. */
const ROTOR_POSES: [number, number, number][] = [
  [0.0454771, -0.0463099, 0.0110283],
  [0.0454771, 0.0456233, 0.0110273],
  [-0.0463944, 0.0456233, 0.0112438],
  [-0.0463944, -0.0463099, 0.0102428],
];
const ROTOR_URLS = [rotor0Url, rotor1Url, rotor2Url, rotor3Url];

export interface PlutoModelHandle {
  root: THREE.Group;
  rotors: THREE.Object3D[];
}

/**
 * Builds one Pluto from the shared Collada scenes. Geometry is shared between clones.
 * The returned group is in the SDF frame turned to three.js Y-up.
 */
export function usePlutoModel(): PlutoModelHandle {
  const [base, r0, r1, r2, r3] = useLoader(ColladaLoader, [baseUrl, ...ROTOR_URLS]);
  return useMemo(() => {
    const root = new THREE.Group();
    const zUp = new THREE.Group();
    zUp.rotation.x = -Math.PI / 2; // SDF/Collada Z-up -> three.js Y-up
    root.add(zUp);
    const body = base!.scene.clone(true);
    body.rotation.set(0, 0, 0); // the loader's own up-axis turn is replaced by zUp
    zUp.add(body);
    const rotors = [r0, r1, r2, r3].map((r, i) => {
      const pivot = new THREE.Group();
      pivot.position.set(...ROTOR_POSES[i]!);
      const m = r!.scene.clone(true);
      m.rotation.set(0, 0, 0);
      pivot.add(m);
      zUp.add(pivot);
      return pivot;
    });
    root.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) o.castShadow = false;
    });
    return { root, rotors };
  }, [base, r0, r1, r2, r3]);
}
