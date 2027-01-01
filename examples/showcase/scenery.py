"""Procedural outdoor scenery for the showcase renders: terrain, trees, rocks.

Everything is generated from a seed, so a render is repeatable and there are no
third-party art files. World frame is MuJoCo's ENU, metres.
"""

from __future__ import annotations

import io
import math
from dataclasses import dataclass, field

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


def _noise(rng, size: int, cells: int) -> np.ndarray:
    """Smooth value noise in [0, 1], ``cells`` blobs across."""
    low = rng.random((cells + 1, cells + 1))
    img = Image.fromarray((low * 255).astype(np.uint8)).resize((size, size), Image.BICUBIC)
    return np.asarray(img, float) / 255.0


@dataclass
class Terrain:
    """A square heightfield centred on the origin, and its painted ground."""

    half_m: float
    height_m: float
    heights: np.ndarray                  # [row (y), col (x)] in 0..1
    texture_png: bytes = field(repr=False, default=b"")

    def height_at(self, x: float, y: float) -> float:
        n = self.heights.shape[0]
        u = np.clip((x + self.half_m) / (2 * self.half_m) * (n - 1), 0, n - 1.001)
        v = np.clip((y + self.half_m) / (2 * self.half_m) * (n - 1), 0, n - 1.001)
        i, j = int(v), int(u)
        a, b = v - i, u - j
        h = self.heights
        return float(self.height_m * ((h[i, j] * (1 - b) + h[i, j + 1] * b) * (1 - a)
                                      + (h[i + 1, j] * (1 - b) + h[i + 1, j + 1] * b) * a))


def make_terrain(seed: int, half_m: float = 220.0, hill_m: float = 22.0, flat_radius_m: float = 90.0,
                 runway: bool = True, texture_px: int = 3072) -> Terrain:
    """Gentle ground: flat where the flying happens, hills around the horizon."""
    rng = np.random.default_rng(seed)
    n = 257
    axis = np.linspace(-half_m, half_m, n)
    xx, yy = np.meshgrid(axis, axis)
    r = np.hypot(xx, yy)
    rise = np.clip((r - flat_radius_m) / (half_m - flat_radius_m), 0.0, 1.0) ** 1.3
    shape = 0.6 * _noise(rng, n, 7) + 0.3 * _noise(rng, n, 17) + 0.1 * _noise(rng, n, 41)
    heights = rise * np.clip(shape * 1.5 - 0.25, 0.0, 1.0) + 0.012 * (_noise(rng, n, 30) - 0.5) + 0.006
    heights = np.clip(heights, 0.0, 1.0)

    px = texture_px
    scale = px / (2 * half_m)
    # Meadow: two greens and dry patches at several sizes, then grain.
    a = _noise(rng, px, 14)[..., None]
    b = _noise(rng, px, 60)[..., None]
    c = _noise(rng, px, 260)[..., None]
    grass = np.array([74, 104, 48]) * (1 - a) + np.array([108, 128, 58]) * a
    dry = np.array([150, 138, 84])
    k = np.clip((b - 0.56) * 4.0, 0, 1)
    grass = grass * (1 - 0.7 * k) + dry * 0.7 * k
    grass *= 0.84 + 0.32 * c
    grass += rng.normal(0.0, 5.0, (px, px, 1))
    img = Image.fromarray(np.clip(grass, 0, 255).astype(np.uint8))

    def to_px(x, y):
        # Row 0 of the image is the +y edge of the heightfield.
        return ((x + half_m) * scale, (half_m - y) * scale)

    # Field parcels, tinted, around the flying area.
    tint = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(tint)
    for _ in range(46):
        cx, cy = rng.uniform(-half_m, half_m, 2)
        w, h = rng.uniform(18, 60, 2)
        ang = rng.choice([0.0, 0.35]) + rng.normal(0, 0.03)
        colour = [(176, 154, 84), (92, 120, 46), (128, 102, 70), (60, 92, 44)][int(rng.integers(4))]
        corners = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            x, y = sx * w / 2, sy * h / 2
            corners.append(to_px(cx + x * math.cos(ang) - y * math.sin(ang),
                                 cy + x * math.sin(ang) + y * math.cos(ang)))
        if math.hypot(cx, cy) > 45:
            d.polygon(corners, fill=colour + (135,))
            for t in np.arange(-h / 2 + 1.5, h / 2, 2.6):      # furrows
                p = [to_px(cx + sx * w / 2 * math.cos(ang) - t * math.sin(ang),
                           cy + sx * w / 2 * math.sin(ang) + t * math.cos(ang)) for sx in (-1, 1)]
                d.line(p, fill=(60, 48, 30, 60), width=max(1, int(0.5 * scale)))
    img = Image.alpha_composite(img.convert("RGBA"), tint.filter(ImageFilter.GaussianBlur(1.2)))

    # Dirt tracks and a mown strip give the eye something to judge motion by.
    d = ImageDraw.Draw(img)

    def track(points, width_m, colour):
        curve = []
        for t in np.linspace(0, 1, 400):          # a Bezier through the control points
            q = np.array(points, float)
            while len(q) > 1:
                q = (1 - t) * q[:-1] + t * q[1:]
            curve.append(to_px(*q[0]))
        d.line(curve, fill=colour, width=max(1, int(width_m * scale)), joint="curve")

    track([(-half_m, -34), (-60, 10), (10, -70), (half_m, -28)], 3.2, (140, 118, 86, 235))
    track([(-30, -half_m), (46, -40), (20, 60), (70, half_m)], 2.4, (132, 112, 82, 235))
    if runway:
        d.polygon([to_px(-38, -6), to_px(34, -6), to_px(34, 4), to_px(-38, 4)], fill=(114, 136, 62, 215))
        for x in np.arange(-34, 32, 8.0):
            d.polygon([to_px(x, -1.3), to_px(x + 3.5, -1.3), to_px(x + 3.5, -0.7), to_px(x, -0.7)],
                      fill=(226, 226, 214, 255))
        for x in (-38, 34):
            for y in (-6, 4):
                d.ellipse([to_px(x - 0.5, y + 0.5), to_px(x + 0.5, y - 0.5)], fill=(236, 112, 36, 255))
    # One grain over everything, so tracks and strip do not look painted on.
    ground = np.asarray(img.convert("RGB"), float)
    ground *= 0.82 + 0.36 * _noise(rng, px, 420)[..., None]
    ground += rng.normal(0.0, 6.0, (px, px, 1))
    out = io.BytesIO()
    Image.fromarray(np.clip(ground, 0, 255).astype(np.uint8)).save(out, format="PNG")
    return Terrain(half_m, hill_m, heights, out.getvalue())


# --------------------------------------------------------------------- sky
def _value3(points: np.ndarray, lattice: np.ndarray) -> np.ndarray:
    """Trilinear value noise at 3-D points."""
    n = lattice.shape[0]
    base = np.floor(points).astype(int)
    t = points - base
    t = t * t * (3 - 2 * t)
    out = 0.0
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                w = ((t[..., 0] if dx else 1 - t[..., 0]) * (t[..., 1] if dy else 1 - t[..., 1])
                     * (t[..., 2] if dz else 1 - t[..., 2]))
                out = out + w * lattice[(base[..., 0] + dx) % n, (base[..., 1] + dy) % n,
                                        (base[..., 2] + dz) % n]
    return out


def make_sky(seed: int = 5, size: int = 768, to_sun=(0.45, -0.35, 0.62)) -> dict[str, bytes]:
    """Skybox faces with a graded blue, broken cloud and a soft glow round the sun.

    The face layout (which way each image runs) is the one MuJoCo's Filament
    renderer draws.
    """
    lattice = np.random.default_rng(seed).random((64, 64, 64))
    sun = np.asarray(to_sun, float) / np.linalg.norm(to_sun)
    u, v = np.meshgrid((np.arange(size) + 0.5) / size, (np.arange(size) + 0.5) / size)
    s, t, one = 1 - 2 * u, 1 - 2 * v, np.ones_like(u)
    faces = {
        "fileright": (one, -s, t), "filefront": (-s, -one, t), "fileleft": (-one, s, t),
        "fileback": (s, one, t), "fileup": (2 * u - 1, 1 - 2 * v, one),
        "filedown": (1 - 2 * v, 2 * u - 1, -one),
    }
    out = {}
    for name, comps in faces.items():
        d = np.stack(comps, axis=-1)
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
        # The cameras look along or below the horizon, so the gradient starts under it.
        lifted = d[..., 2] + 0.14
        height = np.clip(lifted, 0.0, 1.0)[..., None]
        horizon, zenith = np.array([212, 232, 255]), np.array([72, 132, 228])
        colour = horizon + (zenith - horizon) * height ** 0.8
        flat = d[..., :2] / (np.clip(lifted[..., None], 0.0, 1.0) + 0.16)
        q = np.concatenate([flat * 1.15, d[..., 2:3] * 0.7], axis=-1)
        cloud = sum(_value3(q * f + 7.3 * k, lattice) * w
                    for k, (f, w) in enumerate(((1.0, 0.52), (2.3, 0.27), (5.2, 0.14), (11.0, 0.07))))
        cover = np.clip((cloud - 0.485) * 3.6, 0.0, 1.0) * np.clip(lifted * 6.0, 0.0, 1.0)
        shade = np.clip((cloud - 0.62) * 2.5, 0.0, 1.0)[..., None]
        white = np.array([255, 255, 255]) - shade * np.array([52, 46, 36])
        colour = colour * (1 - 0.9 * cover[..., None]) + white * 0.9 * cover[..., None]
        glow = np.clip(d @ sun, 0.0, 1.0)[..., None]
        colour = colour + np.array([60, 48, 22]) * glow ** 12 + np.array([50, 45, 30]) * glow ** 200
        buffer = io.BytesIO()
        Image.fromarray(np.clip(colour, 0, 255).astype(np.uint8)).save(buffer, format="PNG")
        out[name] = buffer.getvalue()
    return out


# ------------------------------------------------------------------ plants
def _icosphere(levels: int):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t),
         (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, float) / np.linalg.norm(p) for p in v]
    for _ in range(levels):
        mid, out = {}, []

        def middle(a, b):
            key = (min(a, b), max(a, b))
            if key not in mid:
                p = v[a] + v[b]
                mid[key] = len(v)
                v.append(p / np.linalg.norm(p))
            return mid[key]

        for a, b, c in f:
            ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
            out += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = out
    return np.array(v), np.array(f)


def blob(rng, radius: float, squash: float, roughness: float, levels: int = 2):
    v, f = _icosphere(levels)
    v = v * (1.0 + roughness * (rng.random(len(v)) - 0.5))[:, None] * radius
    v[:, 2] *= squash
    return v, f


def tuft(rng, height: float = 0.16, blades: int = 7):
    """(vertices, faces) of a clump of grass blades, two-sided."""
    verts, faces = [], []
    for k in range(blades):
        a = rng.uniform(0, 2 * math.pi)
        root = rng.uniform(-0.05, 0.05, 2)
        lean = rng.uniform(0.25, 0.8) * height
        h = height * rng.uniform(0.6, 1.25)
        side = 0.009 * np.array([-math.sin(a), math.cos(a)])
        base = len(verts)
        verts += [(*(root - side), 0.0), (*(root + side), 0.0),
                  (root[0] + lean * math.cos(a), root[1] + lean * math.sin(a), h)]
        faces += [(base, base + 1, base + 2), (base + 1, base, base + 2)]
    return np.array(verts), np.array(faces)


def pine(rng, height: float, tiers: int = 6, sides: int = 11):
    """(vertices, faces) of a conifer crown: jagged cones stacked up the trunk."""
    verts, faces = [], []
    for k in range(tiers):
        f = 6.0 * k / tiers                      # the crown's shape does not depend on the tier count
        z0 = height * (0.20 + 0.11 * f)
        z1 = min(height, z0 + height * (0.34 - 0.02 * f))
        radius = height * (0.25 - 0.031 * f)
        base = len(verts)
        for s in range(sides):
            a = 2 * math.pi * (s + 0.5 * (k % 2)) / sides
            r = radius * (1.0 if s % 2 else 0.68) * rng.uniform(0.85, 1.12)
            verts.append((r * math.cos(a), r * math.sin(a), z0 - height * 0.02 * (s % 2)))
        verts.append((0, 0, z1))
        verts.append((0, 0, z0 + height * 0.05))
        for s in range(sides):
            t = (s + 1) % sides
            faces.append((base + s, base + t, base + sides))
            faces.append((base + t, base + s, base + sides + 1))
    return np.array(verts), np.array(faces)


def mesh_asset(name: str, verts, faces) -> str:
    """Flat-shaded inline mesh (vertices split per face)."""
    tri = np.asarray(verts, float)[np.asarray(faces)]
    v = " ".join(f"{x:.4f}" for x in tri.reshape(-1))
    f = " ".join(str(i) for i in range(3 * len(tri)))
    return f'<mesh name="{name}" vertex="{v}" face="{f}" inertia="shell"/>'


def forest_assets(seed: int = 3):
    """Mesh assets and materials shared by every tree and rock in a scene."""
    rng = np.random.default_rng(seed)
    assets = [
        '<material name="bark" rgba="0.20 0.13 0.08 1" specular="0.05" shininess="0.05"/>',
        '<material name="pine_a" rgba="0.07 0.19 0.08 1" specular="0.05" shininess="0.05"/>',
        '<material name="pine_b" rgba="0.11 0.24 0.09 1" specular="0.05" shininess="0.05"/>',
        '<material name="leaf_a" rgba="0.17 0.30 0.07 1" specular="0.05" shininess="0.05"/>',
        '<material name="leaf_b" rgba="0.30 0.33 0.08 1" specular="0.05" shininess="0.05"/>',
        '<material name="rock" rgba="0.56 0.55 0.50 1" specular="0.1" shininess="0.1"/>',
    ]
    for i, h in enumerate((5.0, 6.5, 4.0)):
        assets.append(mesh_asset(f"pine{i}", *pine(rng, h)))
    for i in range(3):
        assets.append(mesh_asset(f"crown{i}", *blob(rng, 1.0, 0.85, 0.45)))
    # A mesh geom cannot be resized, so each rock size is its own mesh.
    for i, radius in enumerate((0.16, 0.28, 0.5)):
        assets.append(mesh_asset(f"rock{i}", *blob(rng, radius, 0.55, 0.6, 1)))
    for i in range(3):
        assets.append(mesh_asset(f"pebble{i}", *blob(rng, 0.09, 0.6, 0.6, 1)))
    return assets


def _visual(attrs: str) -> str:
    return f'<geom {attrs} contype="0" conaffinity="0" group="1"/>'


def tree(rng, x: float, y: float, z: float, kind: str | None = None) -> list[str]:
    kind = kind or ("pine" if rng.random() < 0.6 else "leaf")
    q = rng.uniform(0, math.pi)
    quat = f'quat="{math.cos(q):.4f} 0 0 {math.sin(q):.4f}"'
    if kind == "pine":
        i = int(rng.integers(3))
        h = (5.0, 6.5, 4.0)[i]
        mat = "pine_a" if rng.random() < 0.5 else "pine_b"
        return [_visual(f'type="cylinder" size="{0.028 * h:.3f} {0.16 * h:.3f}" '
                        f'pos="{x:.2f} {y:.2f} {z + 0.14 * h:.2f}" material="bark"'),
                _visual(f'type="mesh" mesh="pine{i}" pos="{x:.2f} {y:.2f} {z:.2f}" {quat} material="{mat}"')]
    h = rng.uniform(3.0, 5.0)
    mat = "leaf_a" if rng.random() < 0.7 else "leaf_b"
    out = [_visual(f'type="cylinder" size="{0.035 * h:.3f} {0.3 * h:.3f}" '
                   f'pos="{x:.2f} {y:.2f} {z + 0.3 * h:.2f}" material="bark"')]
    for k in range(3):
        dx, dy = rng.normal(0, 0.16 * h, 2) if k else (0.0, 0.0)
        dz = h * (0.72 if k == 0 else rng.uniform(0.55, 0.8))
        out.append(_visual(f'type="mesh" mesh="crown{(int(rng.integers(3)))}" '
                           f'pos="{x + dx:.2f} {y + dy:.2f} {z + dz:.2f}" {quat} material="{mat}"'))
    return out


def rock(rng, x: float, y: float, z: float, kind: str = "rock") -> str:
    q = rng.uniform(0, math.pi)
    return _visual(f'type="mesh" mesh="{kind}{int(rng.integers(3))}" pos="{x:.2f} {y:.2f} {z:.2f}" '
                   f'quat="{math.cos(q):.4f} 0 0 {math.sin(q):.4f}" material="rock"')


def scatter(terrain: Terrain, seed: int, keep_clear, count: int = 420, rocks: int = 90,
            inner_m: float = 20.0, outer_m: float = 200.0) -> list[str]:
    """Trees in clumps and some rocks, skipping places ``keep_clear(x, y)`` wants open."""
    rng = np.random.default_rng(seed)
    geoms: list[str] = []
    placed = 0
    while placed < count:
        r = math.sqrt(rng.uniform(inner_m ** 2, outer_m ** 2))
        a = rng.uniform(0, 2 * math.pi)
        kind = "pine" if rng.random() < 0.6 else "leaf"
        cx, cy = r * math.cos(a), r * math.sin(a)
        for _ in range(int(rng.integers(3, 11))):
            x, y = cx + rng.normal(0, 4.0), cy + rng.normal(0, 4.0)
            if keep_clear(x, y) or max(abs(x), abs(y)) > terrain.half_m - 3:
                continue
            geoms += tree(rng, x, y, terrain.height_at(x, y) - 0.15, kind)
            placed += 1
    for _ in range(rocks):
        r = math.sqrt(rng.uniform(4.0, 80.0 ** 2))
        a = rng.uniform(0, 2 * math.pi)
        x, y = r * math.cos(a), r * math.sin(a)
        if keep_clear(x, y):
            continue
        geoms.append(rock(rng, x, y, terrain.height_at(x, y)))
    return geoms
