import * as THREE from 'three';
import type { MultirotorSpec } from '../airframes/specs';
import { toThreeCoords, type VehicleVisual } from './cadWings';

function createCarbonTwillTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas');
  c.width = 64;
  c.height = 64;
  const ctx = c.getContext('2d');
  if (!ctx) return null;
  ctx.fillStyle = '#181c22';
  ctx.fillRect(0, 0, 64, 64);
  for (let y = 0; y < 64; y += 8) {
    for (let x = 0; x < 64; x += 8) {
      const shift = (y / 8) % 2 === 0 ? 0 : 4;
      ctx.fillStyle = '#272d38';
      ctx.fillRect((x + shift) % 64, y, 4, 4);
      ctx.fillStyle = '#111419';
      ctx.fillRect((x + shift + 4) % 64, y + 4, 4, 4);
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(3, 3);
  return tex;
}

/**
 * Detailed procedural 5-inch FPV quadrotor built from `fpv_quad_5in.yaml` geometry
 * (carbon-twill plates/arms, CNC camera cage, brushed bells, 3-blade props & LEDs).
 */
export function buildProceduralQuadVisual(spec: MultirotorSpec): VehicleVisual {
  const group = new THREE.Group();
  const carbonTex = createCarbonTwillTexture();

  const carbonMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: carbonTex ?? null,
    roughness: 0.42,
    metalness: 0.35,
  });
  const gunmetalMat = new THREE.MeshStandardMaterial({ color: 0x3b4454, roughness: 0.28, metalness: 0.82 });
  const copperMat = new THREE.MeshStandardMaterial({ color: 0xd47133, roughness: 0.32, metalness: 0.85 });
  const accentMat = new THREE.MeshStandardMaterial({ color: 0xf0561a, roughness: 0.34, metalness: 0.14 });
  const lipoMat = new THREE.MeshStandardMaterial({ color: 0x1e3552, roughness: 0.42, metalness: 0.18 });
  const strapMat = new THREE.MeshStandardMaterial({ color: 0xea580c, roughness: 0.58, metalness: 0.05 });
  const lensMat = new THREE.MeshStandardMaterial({ color: 0x070c14, roughness: 0.06, metalness: 0.94 });
  const standOffMat = new THREE.MeshStandardMaterial({ color: 0xa1acb8, roughness: 0.22, metalness: 0.88 });

  const bottomPlate = new THREE.Mesh(new THREE.BoxGeometry(0.054, 0.0045, 0.156), carbonMat);
  bottomPlate.position.set(0, -0.008, 0);
  bottomPlate.castShadow = true;
  group.add(bottomPlate);

  const topPlate = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.0032, 0.122), carbonMat);
  topPlate.position.set(0, 0.024, 0.006);
  topPlate.castShadow = true;
  group.add(topPlate);

  for (const [sx, sz] of [[-0.019, -0.044], [0.019, -0.044], [-0.019, 0.052], [0.019, 0.052]] as const) {
    const post = new THREE.Mesh(new THREE.CylinderGeometry(0.0028, 0.0028, 0.031, 10), standOffMat);
    post.position.set(sx, 0.008, sz);
    group.add(post);
  }

  const stack = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.015, 0.035), gunmetalMat);
  stack.position.set(0, 0.004, 0.004);
  group.add(stack);

  // 6S LiPo pack + dual orange straps
  const lipo = new THREE.Mesh(new THREE.BoxGeometry(0.038, 0.031, 0.076), lipoMat);
  lipo.position.set(0, 0.041, 0.010);
  lipo.castShadow = true;
  group.add(lipo);

  for (const sz of [-0.008, 0.024]) {
    const strap = new THREE.Mesh(new THREE.BoxGeometry(0.041, 0.034, 0.011), strapMat);
    strap.position.set(0, 0.040, sz);
    group.add(strap);
  }

  // FPV camera cage & lens
  const camGroup = new THREE.Group();
  const camPos = toThreeCoords(spec.cameraPosM[0], spec.cameraPosM[1], spec.cameraPosM[2], 'flu');
  camGroup.position.set(camPos[0], camPos[1] - 0.008, camPos[2]);
  camGroup.rotation.x = (spec.cameraUptiltDeg * Math.PI) / 180;

  const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.025, 0.023, 0.023), gunmetalMat);
  const lensBarrel = new THREE.Mesh(new THREE.CylinderGeometry(0.0085, 0.0085, 0.015, 16), gunmetalMat);
  lensBarrel.rotation.x = Math.PI / 2;
  lensBarrel.position.set(0, 0, -0.014);
  const lensGlass = new THREE.Mesh(new THREE.SphereGeometry(0.0068, 14, 10), lensMat);
  lensGlass.scale.set(1, 1, 0.35);
  lensGlass.position.set(0, 0, -0.022);
  camGroup.add(camBody, lensBarrel, lensGlass);
  group.add(camGroup);

  // Orange TPU nose bumper & twin-antenna tail pod
  const bumper = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.013, 0.011), accentMat);
  bumper.position.set(0, 0.006, -0.080);
  const tailPod = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.019, 0.022), accentMat);
  tailPod.position.set(0, 0.013, 0.075);
  const antL = new THREE.Mesh(new THREE.CylinderGeometry(0.0014, 0.0014, 0.046, 6), carbonMat);
  antL.position.set(-0.012, 0.036, 0.088);
  antL.rotation.set(0.45, 0, 0.28);
  const antR = new THREE.Mesh(new THREE.CylinderGeometry(0.0014, 0.0014, 0.046, 6), carbonMat);
  antR.position.set(0.012, 0.036, 0.088);
  antR.rotation.set(0.45, 0, -0.28);
  group.add(bumper, tailPod, antL, antR);

  // High-visibility orientation LEDs
  const frontLed = new THREE.Mesh(
    new THREE.SphereGeometry(0.0055, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 }),
  );
  frontLed.position.set(0, 0.016, -0.082);
  const rearLed = new THREE.Mesh(
    new THREE.SphereGeometry(0.0055, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0xff3b30 }),
  );
  rearLed.position.set(0, 0.019, 0.088);
  group.add(frontLed, rearLed);

  const rotors: THREE.Object3D[] = [];
  const rotorSpins: (1 | -1)[] = [];
  const rotorDiscs: (THREE.Mesh | null)[] = [];
  const propRadius = 0.5 * spec.propDiameterM;

  for (const r of spec.rotors) {
    const hub = toThreeCoords(r.positionM[0], r.positionM[1], r.positionM[2], 'flu');
    const isFront = r.positionM[0] > 0;

    const len = Math.hypot(hub[0], hub[2]);
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.0055, len), carbonMat);
    arm.position.set(hub[0] * 0.5, -0.007, hub[2] * 0.5);
    arm.rotation.y = Math.atan2(hub[0], hub[2]);
    arm.castShadow = true;
    group.add(arm);

    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.0125, 0.0125, 0.0085, 16), copperMat);
    stator.position.set(hub[0], hub[1] - 0.008, hub[2]);
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.0125, 18), gunmetalMat);
    bell.position.set(hub[0], hub[1] - 0.001, hub[2]);
    group.add(stator, bell);

    const rotorGroup = new THREE.Group();
    rotorGroup.position.set(hub[0], hub[1] + 0.009, hub[2]);

    const propMat = new THREE.MeshStandardMaterial({
      color: isFront ? 0xf97316 : 0x262d38,
      roughness: 0.32,
      metalness: 0.22,
    });
    const nut = new THREE.Mesh(new THREE.CylinderGeometry(0.0042, 0.0052, 0.0065, 12), standOffMat);
    rotorGroup.add(nut);

    for (let b = 0; b < 3; b++) {
      const bladePivot = new THREE.Group();
      bladePivot.rotation.y = (b * 2 * Math.PI) / 3;
      const blade = new THREE.Mesh(new THREE.BoxGeometry(propRadius * 0.94, 0.0018, 0.0135), propMat);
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
      carbonTex?.dispose();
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
