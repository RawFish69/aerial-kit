import type { Vec3 } from '../math/vec3';
import type { Obstacle } from './types';

function pointBlocked(x: number, y: number, z: number, obstacles: readonly Obstacle[], clearance: number): boolean {
  for (let i = 0; i < obstacles.length; i++) {
    const o = obstacles[i]!;
    if (z < o.zMin - clearance || z > o.zMax + clearance) continue;
    const d = Math.hypot(x - o.centerXy[0], y - o.centerXy[1]);
    if (d < o.radius + clearance) return true;
  }
  return false;
}

function segmentClear(
  a: Vec3,
  b: Vec3,
  obstacles: readonly Obstacle[],
  clearance: number,
): boolean {
  const dist = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const steps = Math.max(4, Math.ceil(dist / 0.45));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const x = a[0] + (b[0] - a[0]) * t;
    const y = a[1] + (b[1] - a[1]) * t;
    const z = a[2] + (b[2] - a[2]) * t;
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
 * 2.5D A* obstacle-aware segment planner with line-of-sight string pulling.
 * Runs in <2 ms in browser JS for typical arena/valley segments.
 */
export function planSegmentAStar(
  start: Vec3,
  goal: Vec3,
  obstacles: readonly Obstacle[],
  clearance = 1.15,
  resolution = 1.0,
): Vec3[] {
  if (obstacles.length === 0 || segmentClear(start, goal, obstacles, clearance)) {
    return [start, goal];
  }

  const avgZ = 0.5 * (start[2] + goal[2]);
  const pad = 12;
  const minX = Math.min(start[0], goal[0]) - pad;
  const maxX = Math.max(start[0], goal[0]) + pad;
  const minY = Math.min(start[1], goal[1]) - pad;
  const maxY = Math.max(start[1], goal[1]) + pad;

  const nx = Math.min(120, Math.max(10, Math.ceil((maxX - minX) / resolution) + 1));
  const ny = Math.min(120, Math.max(10, Math.ceil((maxY - minY) / resolution) + 1));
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

  const key = (ix: number, iy: number) => iy * nx + ix;
  const total = nx * ny;
  const gScore = new Float64Array(total).fill(Infinity);
  const parent = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);

  const startKey = key(sx, sy);
  gScore[startKey] = 0;

  // Binary min-heap
  const heap: GridNode[] = [
    { ix: sx, iy: sy, g: 0, f: Math.hypot(gx - sx, gy - sy) * resolution },
  ];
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
  while (heap.length > 0 && expanded < 6000) {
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
      const isGoal = nix === gx && niy === gy;
      if (!isGoal && pointBlocked(wx, wy, avgZ, obstacles, clearance)) continue;

      const moveCost = Math.hypot(dx * stepX, dy * stepY);
      const tentG = cur.g + moveCost;
      if (tentG < gScore[nk]!) {
        gScore[nk] = tentG;
        parent[nk] = ck;
        const h = Math.hypot((gx - nix) * stepX, (gy - niy) * stepY);
        push({ ix: nix, iy: niy, g: tentG, f: tentG + h });
      }
    }
  }

  if (!found) return [start, goal];

  // Reconstruct grid path
  const raw: Vec3[] = [];
  let k = key(gx, gy);
  while (k !== -1 && k !== startKey) {
    const iy = Math.floor(k / nx);
    const ix = k % nx;
    raw.push([toX(ix), toY(iy), avgZ]);
    k = parent[k]!;
  }
  raw.push(start);
  raw.reverse();
  raw[raw.length - 1] = goal;

  // Interpolate Z linearly along arc length
  let totalLen = 0;
  const cumLen = [0];
  for (let i = 1; i < raw.length; i++) {
    totalLen += Math.hypot(raw[i]![0] - raw[i - 1]![0], raw[i]![1] - raw[i - 1]![1]);
    cumLen.push(totalLen);
  }
  if (totalLen > 1e-6) {
    for (let i = 1; i < raw.length - 1; i++) {
      const f = cumLen[i]! / totalLen;
      raw[i]![2] = start[2] + (goal[2] - start[2]) * f;
    }
  }

  // Greedy line-of-sight string pulling to keep waypoints minimal for MinSnap
  const pulled: Vec3[] = [raw[0]!];
  let anchor = 0;
  while (anchor < raw.length - 1) {
    let farthest = anchor + 1;
    for (let probe = raw.length - 1; probe > anchor + 1; probe--) {
      if (segmentClear(raw[anchor]!, raw[probe]!, obstacles, clearance)) {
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
  clearance = 1.15,
): Vec3[] {
  if (waypoints.length < 2) return [...waypoints];
  if (!useAStar || obstacles.length === 0) {
    return closedLoop ? [...waypoints, waypoints[0]!] : [...waypoints];
  }

  const out: Vec3[] = [waypoints[0]!];
  const nSeg = closedLoop ? waypoints.length : waypoints.length - 1;
  for (let i = 0; i < nSeg; i++) {
    const a = waypoints[i]!;
    const b = waypoints[(i + 1) % waypoints.length]!;
    const seg = planSegmentAStar(a, b, obstacles, clearance);
    for (let j = 1; j < seg.length; j++) {
      const prev = out[out.length - 1]!;
      const cur = seg[j]!;
      if (Math.hypot(cur[0] - prev[0], cur[1] - prev[1], cur[2] - prev[2]) > 0.35) {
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
