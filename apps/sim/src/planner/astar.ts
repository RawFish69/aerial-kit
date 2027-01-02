import type { Vec3 } from '../math/vec3';
import type { TerrainHeightFn } from '../physics/types';
import { obstacleSdf, type Obstacle } from './types';

function pointBlocked(
  x: number,
  y: number,
  z: number,
  obstacles: readonly Obstacle[],
  clearance: number,
): boolean {
  for (let i = 0; i < obstacles.length; i++) {
    if (obstacleSdf(x, y, z, obstacles[i]!) < clearance) return true;
  }
  return false;
}

function segmentClear(
  a: Vec3,
  b: Vec3,
  obstacles: readonly Obstacle[],
  clearance: number,
  terrainHeight?: TerrainHeightFn,
  minAgl = 2.0,
): boolean {
  const dist = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const steps = Math.max(5, Math.ceil(dist / 0.8));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const x = a[0] + (b[0] - a[0]) * t;
    const y = a[1] + (b[1] - a[1]) * t;
    const z = a[2] + (b[2] - a[2]) * t;
    if (terrainHeight && z < terrainHeight(x, y) + minAgl * 0.7) return false;
    if (pointBlocked(x, y, z, obstacles, clearance)) return false;
  }
  return true;
}

interface GridNode {
  ix: number;
  iy: number;
  g: number;
  f: number;
}

/**
 * 3D-aware A* obstacle & terrain planner with line-of-sight string pulling.
 * Handles both BoxObstacles (hangars, buildings, yard walls) and CylinderObstacles
 * (towers, silos, pylons), plus automatic terrain ridge clearance across the 600 m map.
 */
export function planSegmentAStar(
  start: Vec3,
  goal: Vec3,
  obstacles: readonly Obstacle[],
  clearance = 1.6,
  resolution?: number,
  terrainHeight?: TerrainHeightFn,
  minAgl = 2.5,
): Vec3[] {
  const directDist = Math.hypot(goal[0] - start[0], goal[1] - start[1], goal[2] - start[2]);
  if (
    directDist < 0.5 ||
    (obstacles.length === 0 && (!terrainHeight || segmentClear(start, goal, [], 0, terrainHeight, minAgl))) ||
    segmentClear(start, goal, obstacles, clearance, terrainHeight, minAgl)
  ) {
    return [start, goal];
  }

  // Adaptive grid resolution so both 15 m tight slaloms and 300 m cross-valley flights plan in <4 ms
  const res = resolution ?? Math.max(1.1, Math.min(3.5, directDist / 60));
  const pad = Math.max(18, Math.min(48, directDist * 0.25));
  const minX = Math.min(start[0], goal[0]) - pad;
  const maxX = Math.max(start[0], goal[0]) + pad;
  const minY = Math.min(start[1], goal[1]) - pad;
  const maxY = Math.max(start[1], goal[1]) + pad;

  const nx = Math.min(130, Math.max(14, Math.ceil((maxX - minX) / res) + 1));
  const ny = Math.min(130, Math.max(14, Math.ceil((maxY - minY) / res) + 1));
  const stepX = (maxX - minX) / (nx - 1);
  const stepY = (maxY - minY) / (ny - 1);

  const toIx = (x: number) => Math.max(0, Math.min(nx - 1, Math.round((x - minX) / stepX)));
  const toIy = (y: number) => Math.max(0, Math.min(ny - 1, Math.round((y - minY) / stepY)));
  const toX = (ix: number) => minX + ix * stepX;
  const toY = (iy: number) => minY + iy * stepY;

  const sx = toIx(start[0]);
  const sy = toIy(start[1]);
  const gx = toIx(goal[0]);
  const gy = toIy(goal[1]);

  const baseZ = Math.max(start[2], goal[2]);
  const evalZ = (wx: number, wy: number) => {
    const t =
      directDist > 1e-3
        ? Math.max(
            0,
            Math.min(
              1,
              ((wx - start[0]) * (goal[0] - start[0]) + (wy - start[1]) * (goal[1] - start[1])) /
                Math.max(1e-3, (goal[0] - start[0]) ** 2 + (goal[1] - start[1]) ** 2),
            ),
          )
        : 0.5;
    const linZ = start[2] + (goal[2] - start[2]) * t;
    const ground = terrainHeight ? terrainHeight(wx, wy) + minAgl : 0;
    return Math.max(linZ, ground);
  };

  const key = (ix: number, iy: number) => iy * nx + ix;
  const total = nx * ny;
  const gScore = new Float64Array(total).fill(Infinity);
  const parent = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);

  const startKey = key(sx, sy);
  gScore[startKey] = 0;

  const heap: GridNode[] = [{ ix: sx, iy: sy, g: 0, f: Math.hypot(gx - sx, gy - sy) * res }];
  const push = (node: GridNode) => {
    heap.push(node);
    let i = heap.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heap[p]!.f <= heap[i]!.f) break;
      const tmp = heap[p]!;
      heap[p] = heap[i]!;
      heap[i] = tmp;
      i = p;
    }
  };
  const pop = (): GridNode | undefined => {
    if (heap.length === 0) return undefined;
    const top = heap[0]!;
    const last = heap.pop()!;
    if (heap.length > 0) {
      heap[0] = last;
      let i = 0;
      while (true) {
        const l = i * 2 + 1;
        const r = l + 1;
        let smallest = i;
        if (l < heap.length && heap[l]!.f < heap[smallest]!.f) smallest = l;
        if (r < heap.length && heap[r]!.f < heap[smallest]!.f) smallest = r;
        if (smallest === i) break;
        const tmp = heap[i]!;
        heap[i] = heap[smallest]!;
        heap[smallest] = tmp;
        i = smallest;
      }
    }
    return top;
  };

  const dirs: readonly [number, number][] = [
    [1, 0], [-1, 0], [0, 1], [0, -1],
    [1, 1], [1, -1], [-1, 1], [-1, -1],
  ];

  let found = false;
  let expanded = 0;
  while (heap.length > 0 && expanded < 9000) {
    const cur = pop()!;
    const ck = key(cur.ix, cur.iy);
    if (closed[ck]) continue;
    closed[ck] = 1;
    expanded++;

    if (cur.ix === gx && cur.iy === gy) {
      found = true;
      break;
    }

    for (const [dx, dy] of dirs) {
      const nix = cur.ix + dx;
      const niy = cur.iy + dy;
      if (nix < 0 || nix >= nx || niy < 0 || niy >= ny) continue;
      const nk = key(nix, niy);
      if (closed[nk]) continue;
      const wx = toX(nix);
      const wy = toY(niy);
      const wz = evalZ(wx, wy);
      const isGoal = nix === gx && niy === gy;
      if (!isGoal && pointBlocked(wx, wy, wz, obstacles, clearance)) continue;

      // Mild climb penalty encourages routing through natural mountain passes when shorter
      const climbPen = Math.max(0, wz - baseZ) * 0.35;
      const moveCost = Math.hypot(dx * stepX, dy * stepY) + climbPen;
      const tentG = cur.g + moveCost;
      if (tentG < gScore[nk]!) {
        gScore[nk] = tentG;
        parent[nk] = ck;
        const h = Math.hypot((gx - nix) * stepX, (gy - niy) * stepY);
        push({ ix: nix, iy: niy, g: tentG, f: tentG + h });
      }
    }
  }

  if (!found) {
    // Safe elevated fallback above terrain/obstacles if target was completely enclosed
    const mid: Vec3 = [
      0.5 * (start[0] + goal[0]),
      0.5 * (start[1] + goal[1]),
      Math.max(start[2], goal[2]) + 14,
    ];
    return [start, mid, goal];
  }

  const raw: Vec3[] = [];
  let k = key(gx, gy);
  while (k !== -1 && k !== startKey) {
    const iy = Math.floor(k / nx);
    const ix = k % nx;
    const wx = toX(ix);
    const wy = toY(iy);
    raw.push([wx, wy, evalZ(wx, wy)]);
    k = parent[k]!;
  }
  raw.push(start);
  raw.reverse();
  raw[raw.length - 1] = goal;

  // Greedy line-of-sight string pulling (respecting both obstacles AND terrain height)
  const pulled: Vec3[] = [raw[0]!];
  let anchor = 0;
  while (anchor < raw.length - 1) {
    let farthest = anchor + 1;
    for (let probe = raw.length - 1; probe > anchor + 1; probe--) {
      if (segmentClear(raw[anchor]!, raw[probe]!, obstacles, clearance, terrainHeight, minAgl)) {
        farthest = probe;
        break;
      }
    }
    pulled.push(raw[farthest]!);
    anchor = farthest;
  }

  return pulled;
}

/** Plan through a list of waypoints, optionally closing the loop back to waypoint 0. */
export function routeWaypointsAStar(
  waypoints: readonly Vec3[],
  obstacles: readonly Obstacle[],
  closedLoop: boolean,
  useAStar: boolean,
  clearance = 1.6,
  terrainHeight?: TerrainHeightFn,
  minAgl = 2.5,
): Vec3[] {
  if (waypoints.length < 2) return [...waypoints];
  if (!useAStar) {
    return closedLoop ? [...waypoints, waypoints[0]!] : [...waypoints];
  }

  const out: Vec3[] = [waypoints[0]!];
  const nSeg = closedLoop ? waypoints.length : waypoints.length - 1;
  for (let i = 0; i < nSeg; i++) {
    const a = waypoints[i]!;
    const b = waypoints[(i + 1) % waypoints.length]!;
    const seg = planSegmentAStar(a, b, obstacles, clearance, undefined, terrainHeight, minAgl);
    for (let j = 1; j < seg.length; j++) {
      const prev = out[out.length - 1]!;
      const cur = seg[j]!;
      if (Math.hypot(cur[0] - prev[0], cur[1] - prev[1], cur[2] - prev[2]) > 0.45) {
        out.push(cur);
      }
    }
  }
  if (closedLoop && out.length >= 2) {
    const first = out[0]!;
    const last = out[out.length - 1]!;
    if (Math.hypot(last[0] - first[0], last[1] - first[1], last[2] - first[2]) > 0.1) {
      out.push(first);
    }
  }
  return out;
}
