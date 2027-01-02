import type { VehicleId } from '../airframes/specs';
import type { ControllerId, GainValues } from '../controllers/types';
import type { MissionPlan } from '../planner/types';

export interface SharePayload {
  v: 1;
  vehicle: VehicleId;
  controller: ControllerId;
  gains: GainValues;
  scene: 'race_arena' | 'alpine_valley';
  closedLoop: boolean;
  useAStar: boolean;
  vMax: number;
  aMax: number;
  waypoints: [number, number, number][];
  obstacles: [number, number, number][]; // [x, y, radius]
}

function toBase64Url(text: string): string {
  const bytes = new TextEncoder().encode(text);
  let bin = '';
  for (let i = 0; i < bytes.length; i++) bin += String.fromCharCode(bytes[i]!);
  return btoa(bin).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/g, '');
}

function fromBase64Url(encoded: string): string {
  let b64 = encoded.replace(/-/g, '+').replace(/_/g, '/');
  while (b64.length % 4 !== 0) b64 += '=';
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  return new TextDecoder().decode(bytes);
}

export function encodeShareHash(
  vehicle: VehicleId,
  controller: ControllerId,
  gains: GainValues,
  mission: MissionPlan,
): string {
  const compactGains: GainValues = {};
  for (const [k, val] of Object.entries(gains)) {
    compactGains[k] = Number(val.toFixed(3));
  }
  const payload: SharePayload = {
    v: 1,
    vehicle,
    controller,
    gains: compactGains,
    scene: mission.scene,
    closedLoop: mission.closedLoop,
    useAStar: mission.useAStar,
    vMax: Number(mission.vMax.toFixed(1)),
    aMax: Number(mission.aMax.toFixed(1)),
    waypoints: mission.waypoints.map((w) => [
      Number(w.position[0].toFixed(1)),
      Number(w.position[1].toFixed(1)),
      Number(w.position[2].toFixed(1)),
    ]),
    obstacles: mission.obstacles.map((o) => [
      Number(o.centerXy[0].toFixed(1)),
      Number(o.centerXy[1].toFixed(1)),
      Number(o.radius.toFixed(2)),
    ]),
  };
  return `#ak=${toBase64Url(JSON.stringify(payload))}`;
}

export function decodeShareHash(hash: string): SharePayload | null {
  const prefix = '#ak=';
  if (!hash.startsWith(prefix)) return null;
  try {
    const raw = fromBase64Url(hash.slice(prefix.length));
    const parsed = JSON.parse(raw) as Partial<SharePayload>;
    if (parsed.v !== 1 || !parsed.vehicle || !parsed.controller || !Array.isArray(parsed.waypoints)) {
      return null;
    }
    return {
      v: 1,
      vehicle: parsed.vehicle,
      controller: parsed.controller,
      gains: parsed.gains ?? {},
      scene: parsed.scene === 'alpine_valley' ? 'alpine_valley' : 'race_arena',
      closedLoop: Boolean(parsed.closedLoop),
      useAStar: Boolean(parsed.useAStar),
      vMax: Number(parsed.vMax ?? 10),
      aMax: Number(parsed.aMax ?? 10),
      waypoints: parsed.waypoints.filter((p): p is [number, number, number] => Array.isArray(p) && p.length === 3),
      obstacles: Array.isArray(parsed.obstacles)
        ? parsed.obstacles.filter((o): o is [number, number, number] => Array.isArray(o) && o.length === 3)
        : [],
    };
  } catch {
    return null;
  }
}
