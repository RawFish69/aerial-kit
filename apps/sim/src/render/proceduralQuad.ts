import * as THREE from 'three';
import type { MultirotorSpec } from '../airframes/specs';
import { toThreeCoords, type VehicleVisual } from './cadWings';

/**
 * Sleek procedural 5-inch FPV quadrotor built from `fpv_quad_5in.yaml` geometry.
 * Local Three.js convention matches `toThreeCoords(..., 'flu')`:
 *   +X = right, +Y = up, -Z = nose forward.
 */
export function buildProceduralQuadVisual(spec: MultirotorSpec): VehicleVisual {
  const group = new THREE.Group();

  const carbonMat = new THREE.MeshStandardMaterial({ color: 0x1a1e26, roughness: 0.48, metalness: 0.35 });
  const gunmetalMat = new THREE.MeshStandardMaterial({ color: 0x3b4454, roughness: 0.32, metalness: 0.78 });
  const copperMat = new THREE.MeshStandardMaterial({ color: 0xc96b34, roughness: 0.35, metalness: 0.8 });
  const accentMat = new THREE.MeshStandardMaterial({ color: 0xf0561a, roughness: 0.35, metalness: 0.15 });
  const lipoMat = new THREE.MeshStandardMaterial({ color: 0x223856, roughness: 0.45, metalness: 0.15 });
  const strapMat = new THREE.MeshStandardMaterial({ color: 0xd94816, roughness: 0.6, metalness: 0.05 });
  const lensMat = new THREE.MeshStandardMaterial({ color: 0x090e18, roughness: 0.08, metalness: 0.92 });
  const standOffMat = new THREE.MeshStandardMaterial({ color: 0x8e99a8, roughness: 0.25, metalness: 0.85 });

  // Bottom & top carbon plates
  const bottomPlate = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.004, 0.152), carbonMat);
  bottomPlate.position.set(0, -0.008, 0);
  bottomPlate.castShadow = true;
  group.add(bottomPlate);

  const topPlate = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.003, 0.118), carbonMat);
  topPlate.position.set(0, 0.024, 0.006);
  topPlate.castShadow = true;
  group.add(topPlate);

  // 4 aluminum standoffs
  for (const [sx, sz] of [[-0.018, -0.044], [0.018, -0.044], [-0.018, 0.052], [0.018, 0.052]] as const) {
    const post = new THREE.Mesh(new THREE.CylinderGeometry(0.0025, 0.0025, 0.031, 10), standOffMat);
    post.position.set(sx, 0.008, sz);
    group.add(post);
  }

  // FC/ESC stack inside body
  const stack = new THREE.Mesh(new THREE.BoxGeometry(0.034, 0.014, 0.034), gunmetalMat);
  stack.position.set(0, 0.004, 0.004);
  group.add(stack);

  // 6S LiPo pack + battery strap on top
  const lipo = new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.030, 0.074), lipoMat);
  lipo.position.set(0, 0.041, 0.010);
  lipo.castShadow = true;
  group.add(lipo);

  const strap = new THREE.Mesh(new THREE.BoxGeometry(0.039, 0.033, 0.014), strapMat);
  strap.position.set(0, 0.040, 0.010);
  group.add(strap);

  // FPV camera cage & lens (pitched up 25 deg at nose -Z)
  const camGroup = new THREE.Group();
  const camPos = toThreeCoords(spec.cameraPosM[0], spec.cameraPosM[1], spec.cameraPosM[2], 'flu');
  camGroup.position.set(camPos[0], camPos[1] - 0.008, camPos[2]);
  camGroup.rotation.x = (spec.cameraUptiltDeg * Math.PI) / 180;

  const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.022, 0.022), gunmetalMat);
  const lensBarrel = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.014, 16), gunmetalMat);
  lensBarrel.rotation.x = Math.PI / 2;
  lensBarrel.position.set(0, 0, -0.014);
  const lensGlass = new THREE.Mesh(new THREE.SphereGeometry(0.0065, 14, 10), lensMat);
  lensGlass.scale.set(1, 1, 0.35);
  lensGlass.position.set(0, 0, -0.021);
  camGroup.add(camBody, lensBarrel, lensGlass);
  group.add(camGroup);

  // Front orange bumper + rear tail antenna pod
  const bumper = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.012, 0.010), accentMat);
  bumper.position.set(0, 0.006, -0.078);
  group.add(bumper);

  const tailPod = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.018, 0.020), accentMat);
  tailPod.position.set(0, 0.012, 0.074);
  group.add(tailPod);

  // Front cyan & rear red LED markers for instant orientation clarity
  const frontLed = new THREE.Mesh(
    new THREE.SphereGeometry(0.005, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 }),
  );
  frontLed.position.set(0, 0.016, -0.080);
  const rearLed = new THREE.Mesh(
    new THREE.SphereGeometry(0.005, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0xff4d4f }),
  );
  rearLed.position.set(0, 0.018, 0.086);
  group.add(frontLed, rearLed);

  // Arms, motors, and spinning 3-blade propellers
  const rotors: THREE.Object3D[] = [];
  const rotorSpins: (1 | -1)[] = [];
  const rotorDiscs: (THREE.Mesh | null)[] = [];
  const propRadius = 0.5 * spec.propDiameterM;

  for (const r of spec.rotors) {
    const hub = toThreeCoords(r.positionM[0], r.positionM[1], r.positionM[2], 'flu');
    const isFront = r.positionM[0] > 0;

    // Carbon arm from center to motor mount
    const len = Math.hypot(hub[0], hub[2]);
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.005, len), carbonMat);
    arm.position.set(hub[0] * 0.5, -0.007, hub[2] * 0.5);
    arm.rotation.y = Math.atan2(hub[0], hub[2]);
    arm.castShadow = true;
    group.add(arm);

    // Motor stator + bell
    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.008, 16), copperMat);
    stator.position.set(hub[0], hub[1] - 0.008, hub[2]);
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.0135, 0.0135, 0.012, 18), gunmetalMat);
    bell.position.set(hub[0], hub[1] - 0.001, hub[2]);
    group.add(stator, bell);

    // Spinning rotor assembly (hub + 3 blades + translucent disc)
    const rotorGroup = new THREE.Group();
    rotorGroup.position.set(hub[0], hub[1] + 0.009, hub[2]);

    const propMat = new THREE.MeshStandardMaterial({
      color: isFront ? 0xf97316 : 0x2a303c,
      roughness: 0.35,
      metalness: 0.2,
    });
    const nut = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.005, 0.006, 12), standOffMat);
    rotorGroup.add(nut);

    for (let b = 0; b < 3; b++) {
      const bladePivot = new THREE.Group();
      bladePivot.rotation.y = (b * 2 * Math.PI) / 3;
      const blade = new THREE.Mesh(new THREE.BoxGeometry(propRadius * 0.92, 0.0018, 0.013), propMat);
      blade.position.set(propRadius * 0.48, 0, 0);
      blade.rotation.x = r.spin * 0.22;
      bladePivot.add(blade);
      rotorGroup.add(bladePivot);
    }

    const disc = new THREE.Mesh(
      new THREE.CircleGeometry(propRadius, 32),
      new THREE.MeshBasicMaterial({
        color: isFront ? 0xf97316 : 0x38bdf8,
        transparent: true,
        opacity: 0.14,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    disc.rotation.x = -Math.PI / 2;
    disc.position.y = 0.001;
    rotorGroup.add(disc);

    group.add(rotorGroup);
    rotors.push(rotorGroup);
    rotorSpins.push(r.spin);
    rotorDiscs.push(disc);
  }

  return {
    group,
    rotors,
    rotorSpins,
    rotorDiscs,
    dispose() {
      group.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          obj.geometry.dispose();
          if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
          else obj.material.dispose();
        }
      });
    },
  };
}
