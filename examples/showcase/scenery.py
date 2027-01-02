"""Outdoor scenery for the showcase renders: CC0 PBR-splatted terrain, trees, rocks, water.

Uses downloaded Poly Haven CC0 terrain textures (``.local/assets/showcase/``) when
present, and falls back deterministically to procedural synthesis when offline.
World frame is MuJoCo's ENU, metres.
"""

from __future__ import annotations

import io
import math
from dataclasses import dataclass, field

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from scipy.ndimage import gaussian_filter

from fetch_assets import load_texture_array


def _noise(rng, size: int, cells: int) -> np.ndarray:
    """Smooth value noise in [0, 1], ``cells`` blobs across."""
    low = rng.random((cells + 1, cells + 1))
    img = Image.fromarray((low * 255).astype(np.uint8)).resize((size, size), Image.BICUBIC)
    return np.asarray(img, float) / 255.0


def _tile_cc0_or_fallback(rng, tex_id: str, px: int, tiles_fine: int, tiles_coarse: int,
                          fallback_a: tuple[float, float, float],
                          fallback_b: tuple[float, float, float],
                          tint: tuple[float, float, float] = (1.0, 1.0, 1.0)) -> np.ndarray:
    """Multi-scale anti-repetitive tiling of a CC0 texture across a ``(px, px, 3)`` canvas."""
    src = load_texture_array(tex_id, size=None if px > 3584 else 1024)
    if src is None:
        n1 = _noise(rng, px, max(8, tiles_coarse * 4))[..., None]
        n2 = _noise(rng, px, min(512, tiles_fine * 14))[..., None]
        base = np.array(fallback_a, np.float32) * (1.0 - n1) + np.array(fallback_b, np.float32) * n1
        base *= (0.82 + 0.36 * n2).astype(np.float32)
        return base * np.array(tint, np.float32)

    if px > 3584:
        # High-resolution smooth Lanczos tile resampling avoids point-sampling aliasing at 1080p.
        src_img = Image.fromarray(np.clip(src, 0, 255).astype(np.uint8))
        fine_w = max(32, int(round(px / tiles_fine)))
        fine_tile = np.asarray(src_img.resize((fine_w, fine_w), Image.LANCZOS), dtype=np.float32)
        reps_f = (px + fine_w - 1) // fine_w
        fine = np.tile(fine_tile, (reps_f, reps_f, 1))[:px, :px]
        del fine_tile

        med_w = max(64, int(round(px / tiles_coarse)))
        med_tile = np.asarray(
            src_img.transpose(Image.Transpose.ROTATE_90).resize((med_w, med_w), Image.LANCZOS),
            dtype=np.float32,
        )
        reps_m = (px + med_w - 1) // med_w
        med = np.tile(med_tile, (reps_m, reps_m, 1))[:px, :px]
        med = np.roll(med, (med_w // 2, med_w // 3), axis=(0, 1))
        del med_tile, src_img, src

        blend = _noise(rng, px, max(10, tiles_coarse * 2)).astype(np.float32)
        w_fine = (0.62 + 0.26 * (blend - 0.5))[..., None]
        fine *= w_fine
        fine += med * (1.0 - w_fine)
        del med, blend, w_fine
        macro = (0.86 + 0.28 * _noise(rng, px, 18)).astype(np.float32)[..., None]
        fine *= macro
        del macro
        fine *= np.array(tint, np.float32)
        return fine

    sh, sw, _ = src.shape
    idx = np.arange(px, dtype=np.int32)
    # Fine detail pass
    fine_step_x = (idx * tiles_fine * sw // px) % sw
    fine_step_y = (idx * tiles_fine * sh // px) % sh
    fine = src[fine_step_y[:, None], fine_step_x[None, :]]
    # Rotated/offset medium pass breaks any visible grid periodicity
    med_step_x = ((idx * tiles_coarse * sw // px) + sw // 3) % sw
    med_step_y = ((idx * tiles_coarse * sh // px) + sh // 2) % sh
    med = np.rot90(src, 1)[med_step_y[:, None], med_step_x[None, :]]
    blend = _noise(rng, px, max(10, tiles_coarse * 2))[..., None].astype(np.float32)
    mixed = fine * (0.62 + 0.26 * (blend - 0.5)) + med * (0.38 - 0.26 * (blend - 0.5))
    macro = (0.86 + 0.28 * _noise(rng, px, 18))[..., None].astype(np.float32)
    return mixed * macro * np.array(tint, np.float32)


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


def _slope_map(heights: np.ndarray, half_m: float, height_m: float, px: int) -> np.ndarray:
    """Surface slope ``tan(theta)`` upsampled smoothly to ``(px, px)``, row 0 = +y."""
    n = heights.shape[0]
    cell = (2.0 * half_m) / (n - 1)
    gy, gx = np.gradient(heights * height_m, cell)
    slope = np.hypot(gx, gy)
    # Row 0 of texture PNG corresponds to +y (last row of heights).
    flipped = slope[::-1, :]
    pil = Image.fromarray(np.clip(flipped / 2.5 * 255.0, 0, 255).astype(np.uint8)).resize((px, px), Image.BICUBIC)
    return np.asarray(pil, np.float32) / 255.0 * 2.5


def _height_image(heights: np.ndarray, height_m: float, px: int) -> np.ndarray:
    """Height in metres upsampled to ``(px, px)`` matching PNG orientation (row 0 = +y)."""
    flipped = np.clip(heights[::-1, :], 0.0, 1.0)
    pil = Image.fromarray((flipped * 65535.0).astype(np.uint16)).resize((px, px), Image.BICUBIC)
    return (np.asarray(pil, np.float32) / 65535.0) * float(height_m)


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
    grass = _tile_cc0_or_fallback(rng, "aerial_grass_rock", px, 26, 7,
                                  (74, 104, 48), (112, 132, 60), tint=(0.94, 1.02, 0.88))
    rock_tex = _tile_cc0_or_fallback(rng, "aerial_rocks_02", px, 22, 6,
                                     (118, 114, 104), (146, 140, 128))
    slope = _slope_map(heights, half_m, hill_m, px)[..., None]
    rock_w = np.clip((slope - 0.28) * 2.4, 0.0, 0.85)
    base = grass * (1.0 - rock_w) + rock_tex * rock_w
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))

    def to_px(x, y):
        return ((x + half_m) * scale, (half_m - y) * scale)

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
            d.polygon(corners, fill=colour + (95,))
    img = Image.alpha_composite(img.convert("RGBA"), tint.filter(ImageFilter.GaussianBlur(1.4)))

    d = ImageDraw.Draw(img)

    def track(points, width_m, colour):
        curve = []
        for t in np.linspace(0, 1, 400):
            q = np.array(points, float)
            while len(q) > 1:
                q = (1 - t) * q[:-1] + t * q[1:]
            curve.append(to_px(*q[0]))
        d.line(curve, fill=colour, width=max(1, int(width_m * scale)), joint="curve")

    track([(-half_m, -34), (-60, 10), (10, -70), (half_m, -28)], 3.2, (140, 118, 86, 215))
    track([(-30, -half_m), (46, -40), (20, 60), (70, half_m)], 2.4, (132, 112, 82, 215))
    if runway:
        d.polygon([to_px(-38, -6), to_px(34, -6), to_px(34, 4), to_px(-38, 4)], fill=(114, 136, 62, 200))
        for x in np.arange(-34, 32, 8.0):
            d.polygon([to_px(x, -1.3), to_px(x + 3.5, -1.3), to_px(x + 3.5, -0.7), to_px(x, -0.7)],
                      fill=(226, 226, 214, 255))
    ground = np.asarray(img.convert("RGB"), float)
    out = io.BytesIO()
    Image.fromarray(np.clip(ground, 0, 255).astype(np.uint8)).save(out, format="PNG")
    return Terrain(half_m, hill_m, heights, out.getvalue())


def make_airfield_terrain(seed: int = 19, half_m: float = 190.0, hill_m: float = 24.0,
                          arena_rx: float = 34.0, arena_ry: float = 26.0,
                          berm_xy: tuple[float, float] = (14.5, 5.2),
                          berm_height_m: float = 1.05,
                          texture_px: int = 3584) -> Terrain:
    """FPV racing airfield: mowed grass stadium infield, tabletop berm, rolling CC0 hills."""
    rng = np.random.default_rng(seed)
    n = 257
    axis = np.linspace(-half_m, half_m, n)
    xx, yy = np.meshgrid(axis, axis)
    ell_r = np.hypot(xx / arena_rx, yy / arena_ry)
    rise = np.clip((ell_r - 1.35) / ((half_m / arena_rx) - 1.35), 0.0, 1.0) ** 1.45
    hills = 0.58 * _noise(rng, n, 6) + 0.28 * _noise(rng, n, 15) + 0.14 * _noise(rng, n, 33)
    h_m = hill_m * rise * np.clip(hills * 1.45 - 0.20, 0.0, 1.0)
    # Smooth tabletop berm under the elevated racing gate
    d_berm = np.hypot((xx - berm_xy[0]) / 5.2, (yy - berm_xy[1]) / 4.4)
    h_m += berm_height_m * np.exp(-(d_berm ** 2.4))
    # Gentle natural micro-undulation outside the tarmac
    h_m += 0.10 * (_noise(rng, n, 26) - 0.5) * np.clip((ell_r - 0.85) * 1.5, 0.0, 1.0)
    h_m = gaussian_filter(np.maximum(h_m, 0.0), sigma=0.85) + 0.05
    heights = np.clip(h_m / hill_m, 0.0, 1.0)

    px = texture_px
    canvas = _tile_cc0_or_fallback(rng, "aerial_grass_rock", px, 34, 9,
                                   (60, 98, 44), (96, 124, 54), tint=(0.78, 0.98, 0.76))

    # Mowed motorsport / airfield diagonal stripes inside the stadium arena
    ax_px = np.linspace(-half_m, half_m, px, dtype=np.float32)
    x_img, y_img = np.meshgrid(ax_px, ax_px[::-1])
    in_arena = np.clip(1.30 - np.hypot(x_img / arena_rx, y_img / arena_ry), 0.0, 1.0)
    stripe_phase = np.sin((x_img * 0.78 + y_img * 0.62) * (math.pi / 4.2))
    mow = 1.0 + 0.075 * np.tanh(3.2 * stripe_phase) * in_arena
    canvas *= mow[..., None]
    del in_arena, stripe_phase, mow

    # Blend rocky outcrops onto steeper outer hills
    slope = _slope_map(heights, half_m, hill_m, px)[..., None]
    w_rock = np.clip((slope - 0.30) * 2.2, 0.0, 0.88)
    del slope
    rock_tex = _tile_cc0_or_fallback(rng, "aerial_rocks_02", px, 24, 6,
                                     (118, 114, 106), (146, 140, 130), tint=(0.94, 0.94, 0.96))
    canvas *= (1.0 - w_rock)
    canvas += rock_tex * w_rock
    del rock_tex, w_rock

    # Gravel/dirt service shoulder near the paddock (-5..-22, -16..-28)
    d_pad = np.maximum(np.abs(x_img - 0.0) - 16.0, np.abs(y_img - (-18.5)) - 4.2)
    w_dirt = np.clip(1.0 - d_pad / 3.0, 0.0, 0.65)[..., None]
    del x_img, y_img, d_pad
    dirt_tex = _tile_cc0_or_fallback(rng, "coast_sand_rocks_02", px, 28, 7,
                                     (142, 122, 94), (164, 144, 112), tint=(0.92, 0.88, 0.80))
    canvas *= (1.0 - w_dirt)
    canvas += dirt_tex * w_dirt
    del dirt_tex, w_dirt

    out = io.BytesIO()
    Image.fromarray(np.clip(canvas, 0, 255).astype(np.uint8)).save(out, format="PNG", compress_level=1)
    return Terrain(half_m, hill_m, heights, out.getvalue())


def make_coastal_valley_terrain(seed: int = 23, half_m: float = 260.0, hill_m: float = 48.0,
                                sea_level_m: float = 3.2, texture_px: int = 3584) -> Terrain:
    """Smooth coastal headland ridge sweeping down to a sandy cove and turquoise bay.

    No vertical spires and no horizontal elevation stripes: all material transitions
    are driven by smooth 3D surface slope, curvature, and multi-scale CC0 textures.
    """
    rng = np.random.default_rng(seed)
    n = 321
    axis = np.linspace(-half_m, half_m, n)
    xx, yy = np.meshgrid(axis, axis)

    # Curved coastal bluff running along the (+x, +y) arc, opening onto a turquoise bay in (-x, -y).
    coast_curve = 0.44 * xx + 0.72 * yy + 14.0 * np.sin(xx / 58.0) - 9.0 * np.cos(yy / 50.0) + 10.0
    land_ramp = 6.2 * np.tanh(coast_curve / 34.0) + 7.2

    # Sculpted coastal headland bench (~11..15 m) near the flight corridor, backed by
    # sweeping 30..44 m coastal mountains beyond r > 75 m.
    ridge_crest = 5.4 * np.exp(-(((xx - 26.0) / 38.0) ** 2 + ((yy - 18.0) / 30.0) ** 2))
    west_bluff = 8.5 * np.exp(-(((xx + 66.0) / 46.0) ** 2 + ((yy - 56.0) / 40.0) ** 2))
    east_peak = 18.0 * np.exp(-(((xx - 92.0) / 58.0) ** 2 + ((yy - 68.0) / 54.0) ** 2))
    far_range = 26.0 * np.clip((np.hypot(xx, yy) - 82.0) / (half_m - 82.0), 0.0, 1.0) ** 1.30
    far_range *= (0.45 + 0.55 * _noise(rng, n, 7)) * np.clip((coast_curve + 45.0) / 80.0, 0.08, 1.0)

    organic = (3.4 * (_noise(rng, n, 9) - 0.46)
               + 1.6 * (_noise(rng, n, 21) - 0.5)
               + 0.6 * (_noise(rng, n, 47) - 0.5)) * np.clip((coast_curve + 18.0) / 55.0, 0.12, 1.0)

    h_m = land_ramp + ridge_crest + west_bluff + east_peak + far_range + organic
    # Sheltered sandy cove in (-26, -20) so sparkling coastal water sits directly under the low carve.
    cove_bowl = 5.8 * np.exp(-(((xx + 26.0) / 42.0) ** 2 + ((yy + 20.0) / 36.0) ** 2))
    h_m -= cove_bowl
    h_m = gaussian_filter(np.clip(h_m, 0.40, hill_m - 0.5), sigma=1.6)
    heights = np.clip(h_m / hill_m, 0.0, 1.0)

    px = texture_px
    grass = _tile_cc0_or_fallback(rng, "aerial_grass_rock", px, 30, 8,
                                  (58, 96, 44), (96, 122, 54), tint=(0.78, 0.97, 0.76))
    rock_tex = _tile_cc0_or_fallback(rng, "aerial_rocks_02", px, 26, 7,
                                     (112, 109, 104), (144, 139, 132), tint=(0.92, 0.93, 0.96))
    sand_tex = _tile_cc0_or_fallback(rng, "coast_sand_rocks_02", px, 28, 8,
                                     (182, 166, 134), (204, 190, 158), tint=(1.02, 0.98, 0.92))

    elev = _height_image(heights, hill_m, px)[..., None]
    slope = _slope_map(heights, half_m, hill_m, px)[..., None]
    patch_noise = (_noise(rng, px, 32)[..., None] - 0.5) * 0.18

    # Natural slope-driven rock outcrops (no horizontal contour stripes!)
    w_rock = np.clip((slope + patch_noise - 0.19) * 3.1, 0.0, 0.94)
    land_rgb = grass * (1.0 - w_rock) + rock_tex * w_rock

    # Sandy/pebbly shoreline transition within ~2.0 m above sea level on gentle slopes
    shore_band = np.clip(1.0 - (elev - sea_level_m) / (2.1 + 1.4 * patch_noise), 0.0, 1.0)
    shore_gentle = np.clip(1.35 - slope * 1.6, 0.15, 1.0)
    w_sand = shore_band * shore_gentle
    land_rgb = land_rgb * (1.0 - w_sand) + sand_tex * w_sand

    # Shallow-to-deep coastal bathymetry below sea_level_m (seen through translucent water plane)
    depth = np.clip(sea_level_m - elev, 0.0, 10.0)
    shallow_rgb = sand_tex * 0.52 + np.array([26.0, 118.0, 128.0], np.float32) * 0.48
    deep_rgb = np.array([12.0, 52.0, 82.0], np.float32)
    sea_bed = shallow_rgb * np.exp(-depth * 0.42) + deep_rgb * (1.0 - np.exp(-depth * 0.42))
    # Subtle white foam line right at the water's edge
    foam = np.exp(-(((elev - (sea_level_m + 0.05)) / 0.22) ** 2)) * (0.55 + 0.45 * _noise(rng, px, 90)[..., None])
    w_under = np.clip((sea_level_m + 0.12 - elev) / 0.35, 0.0, 1.0)
    canvas = land_rgb * (1.0 - w_under) + sea_bed * w_under
    canvas = canvas * (1.0 - 0.55 * foam) + np.array([238.0, 244.0, 248.0], np.float32) * (0.55 * foam)

    # Subtle ridge hiking trail winding up the headland
    img = Image.fromarray(np.clip(canvas, 0, 255).astype(np.uint8)).convert("RGBA")
    scale = px / (2.0 * half_m)

    def to_px(x, y):
        return ((x + half_m) * scale, (half_m - y) * scale)

    trail_layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(trail_layer)
    pts = [(-15.0, 38.0), (12.0, 26.0), (36.0, 24.0), (68.0, 34.0), (118.0, 62.0)]
    curve = []
    for t in np.linspace(0.0, 1.0, 300):
        q = np.array(pts, float)
        while len(q) > 1:
            q = (1.0 - t) * q[:-1] + t * q[1:]
        curve.append(to_px(*q[0]))
    d.line(curve, fill=(154, 134, 104, 170), width=max(2, int(1.9 * scale)), joint="curve")
    img = Image.alpha_composite(img, trail_layer.filter(ImageFilter.GaussianBlur(1.1)))

    out = io.BytesIO()
    img.convert("RGB").save(out, format="PNG")
    return Terrain(half_m, hill_m, heights, out.getvalue())


def make_alpine_mountain_terrain(seed: int = 41, half_m: float = 300.0, hill_m: float = 92.0,
                                 water_level_m: float = 5.0, texture_px: int = 3584) -> Terrain:
    """Alpine mountain valley and conifer forest amphitheater with glacial canyon lake.

    Broad glacial ridges rise to 55..88 m around the perimeter, opening onto a
    low pine-forested canyon lake basin in the west (-x) and an elevated rocky
    mountain shoulder in the east (+x) to frame a 3D alpine figure-8 flight.
    """
    rng = np.random.default_rng(seed)
    n = 321
    axis = np.linspace(-half_m, half_m, n)
    xx, yy = np.meshgrid(axis, axis)
    rr = np.hypot(xx, yy)

    # Valley floor gently slopes from an elevated eastern mountain shoulder (~18 m at +44, 0)
    # down into a low western glacial canyon lake basin (~3 m at -44, 0).
    base_floor = 9.2 + 5.2 * np.tanh((xx - 4.0) / 38.0)

    # Eastern forested mountain shoulder under the high figure-8 lobe (peaks ~19 m, clear of 28..34 m flight)
    east_shoulder = 6.2 * np.exp(-(((xx - 48.0) / 34.0) ** 2 + ((yy - 4.0) / 32.0) ** 2))
    # Western canyon lake depression under the low diving lobe (dips below water_level_m = 5.0 m)
    west_lake = 3.2 * np.exp(-(((xx + 44.0) / 34.0) ** 2 + ((yy + 2.0) / 26.0) ** 2))
    # Central river channel meandering through the gorge crossing
    river_y = 9.0 * np.sin(xx / 45.0) - 4.0
    river_cut = 2.0 * np.exp(-(((yy - river_y) / 14.0) ** 2)) * np.clip((30.0 - xx) / 60.0, 0.0, 1.0)

    # Broad surrounding alpine mountain range (r > 78 m): sculpted natural peaks & ridges, no spires
    north_range = 52.0 * np.exp(-(((xx + 22.0) / 115.0) ** 2 + ((yy - 168.0) / 72.0) ** 2))
    ne_peak = 68.0 * np.exp(-(((xx - 148.0) / 86.0) ** 2 + ((yy - 128.0) / 78.0) ** 2))
    nw_peak = 64.0 * np.exp(-(((xx + 158.0) / 88.0) ** 2 + ((yy - 118.0) / 74.0) ** 2))
    south_range = 56.0 * np.exp(-(((xx - 18.0) / 120.0) ** 2 + ((yy + 165.0) / 74.0) ** 2))
    se_peak = 62.0 * np.exp(-(((xx - 162.0) / 82.0) ** 2 + ((yy + 112.0) / 72.0) ** 2))
    sw_peak = 54.0 * np.exp(-(((xx + 166.0) / 84.0) ** 2 + ((yy + 116.0) / 74.0) ** 2))
    rim = 24.0 * np.clip((rr - 108.0) / (half_m - 108.0), 0.0, 1.0) ** 1.35

    ridge_noise = (0.62 + 0.58 * _noise(rng, n, 6) + 0.25 * _noise(rng, n, 15))
    mountains = (north_range + ne_peak + nw_peak + south_range + se_peak + sw_peak + rim) * ridge_noise

    # Gentle organic undulations in the valley floor, stronger crags higher on mountain flanks
    valley_relief = (2.8 * (_noise(rng, n, 10) - 0.48)
                     + 1.4 * (_noise(rng, n, 24) - 0.5)
                     + 0.6 * (_noise(rng, n, 52) - 0.5))
    h_m = base_floor + east_shoulder - west_lake - river_cut + mountains + valley_relief
    h_m = gaussian_filter(np.clip(h_m, 1.2, hill_m - 0.5), sigma=1.4)
    heights = np.clip(h_m / hill_m, 0.0, 1.0)

    px = texture_px
    land_rgb = _tile_cc0_or_fallback(rng, "aerial_grass_rock", px, 34, 8,
                                     (44, 78, 38), (78, 104, 48), tint=(0.74, 0.94, 0.72))

    elev = _height_image(heights, hill_m, px)[..., None]
    slope = _slope_map(heights, half_m, hill_m, px)[..., None]
    patch = (_noise(rng, px, 28)[..., None] - 0.5).astype(np.float32) * 0.20

    # Steep slopes and high ridges expose natural granite rock faces
    w_rock = np.clip((slope + patch - 0.16) * 2.9 + np.clip((elev - 34.0) / 36.0, 0.0, 0.65), 0.0, 0.94)
    granite = _tile_cc0_or_fallback(rng, "aerial_rocks_02", px, 28, 7,
                                    (102, 104, 108), (138, 140, 144), tint=(0.90, 0.92, 0.97))
    land_rgb *= (1.0 - w_rock)
    land_rgb += granite * w_rock
    del granite, w_rock

    # High-altitude alpine snow / scree dusting above 48 m on flatter shelves (patchy, never striped)
    snow_noise = (_noise(rng, px, 18)[..., None] - 0.45).astype(np.float32) * 14.0
    w_snow = np.clip((elev + snow_noise - 48.0) / 18.0, 0.0, 0.82) * np.clip(1.28 - slope * 1.4, 0.15, 1.0)
    del snow_noise, slope
    snow_rgb = np.array([232.0, 238.0, 246.0], np.float32)
    land_rgb *= (1.0 - w_snow)
    land_rgb += snow_rgb * w_snow
    del w_snow

    # Rocky gravel riverbank around the glacial lake
    shore = np.clip(1.0 - (elev - water_level_m) / (2.0 + 1.2 * patch), 0.0, 1.0)
    del patch
    gravel = _tile_cc0_or_fallback(rng, "coast_sand_rocks_02", px, 30, 8,
                                   (142, 134, 118), (168, 158, 142), tint=(0.86, 0.85, 0.84))
    land_rgb *= (1.0 - shore * 0.85)
    land_rgb += gravel * (shore * 0.85)
    del gravel, shore

    # Glacial teal-blue lakebed bathymetry
    depth = np.clip(water_level_m - elev, 0.0, 8.0)
    lake_rgb = (np.array([24.0, 96.0, 118.0], np.float32) * np.exp(-depth * 0.45)
                + np.array([10.0, 42.0, 68.0], np.float32) * (1.0 - np.exp(-depth * 0.45)))
    w_under = np.clip((water_level_m + 0.15 - elev) / 0.35, 0.0, 1.0)
    del depth, elev
    land_rgb *= (1.0 - w_under)
    land_rgb += lake_rgb * w_under
    del lake_rgb, w_under

    out = io.BytesIO()
    Image.fromarray(np.clip(land_rgb, 0, 255).astype(np.uint8)).save(out, format="PNG", compress_level=1)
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
    """Procedural fallback skybox faces with graded blue, broken cloud, and sun glow."""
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
    for _ in range(blades):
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
        f = 6.0 * k / tiers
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
        '<material name="bark" rgba="0.22 0.15 0.09 1" specular="0.04" shininess="0.05" roughness="0.92"/>',
        '<material name="pine_a" rgba="0.09 0.22 0.10 1" specular="0.06" shininess="0.06" roughness="0.86"/>',
        '<material name="pine_b" rgba="0.13 0.27 0.11 1" specular="0.06" shininess="0.06" roughness="0.86"/>',
        '<material name="leaf_a" rgba="0.18 0.32 0.09 1" specular="0.06" shininess="0.06" roughness="0.85"/>',
        '<material name="leaf_b" rgba="0.29 0.35 0.10 1" specular="0.06" shininess="0.06" roughness="0.85"/>',
        '<material name="rock" rgba="0.54 0.52 0.48 1" specular="0.10" shininess="0.10" roughness="0.88"/>',
    ]
    for i, h in enumerate((5.0, 6.5, 4.0)):
        assets.append(mesh_asset(f"pine{i}", *pine(rng, h)))
    for i in range(3):
        assets.append(mesh_asset(f"crown{i}", *blob(rng, 1.0, 0.85, 0.45)))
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
            inner_m: float = 20.0, outer_m: float = 200.0,
            min_elev_m: float | None = None, max_elev_m: float | None = None) -> list[str]:
    """Trees in clumps and some rocks, skipping places ``keep_clear(x, y)`` wants open."""
    rng = np.random.default_rng(seed)
    geoms: list[str] = []
    placed = 0
    attempts = 0
    while placed < count and attempts < count * 30:
        attempts += 1
        r = math.sqrt(rng.uniform(inner_m ** 2, outer_m ** 2))
        a = rng.uniform(0, 2 * math.pi)
        kind = "pine" if rng.random() < 0.6 else "leaf"
        cx, cy = r * math.cos(a), r * math.sin(a)
        for _ in range(int(rng.integers(3, 10))):
            x, y = cx + rng.normal(0, 4.2), cy + rng.normal(0, 4.2)
            if keep_clear(x, y) or max(abs(x), abs(y)) > terrain.half_m - 4:
                continue
            z = terrain.height_at(x, y)
            if (min_elev_m is not None and z < min_elev_m) or (max_elev_m is not None and z > max_elev_m):
                continue
            geoms += tree(rng, x, y, z - 0.15, kind)
            placed += 1
            if placed >= count:
                break
    for _ in range(rocks):
        r = math.sqrt(rng.uniform(4.0, min(110.0, outer_m) ** 2))
        a = rng.uniform(0, 2 * math.pi)
        x, y = r * math.cos(a), r * math.sin(a)
        if keep_clear(x, y) or max(abs(x), abs(y)) > terrain.half_m - 4:
            continue
        z = terrain.height_at(x, y)
        if min_elev_m is not None and z < min_elev_m - 0.8:
            continue
        geoms.append(rock(rng, x, y, z))
    return geoms
