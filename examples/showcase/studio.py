"""Off-screen rendering for the showcase demos.

A *render model* holds the scenery and a copy of the vehicle for drawing. The
flight itself is simulated elsewhere; each frame copies the simulated joint
positions into the render model and draws it. Nothing here moves a vehicle
along a path.

The default renderer is MuJoCo's Filament renderer (MuJoCo 4.2, Vulkan, no
window needed). Setting ``SHOWCASE_RENDERER=classic`` (with ``MUJOCO_GL=egl``
on a machine with no display) uses the OpenGL renderer instead.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from scenery import Terrain, forest_assets, make_sky

REPO = Path(__file__).resolve().parents[2]
MEDIA = REPO / "docs" / "showcase"


def renderer_name() -> str:
    return os.environ.get("SHOWCASE_RENDERER", "filament")


@dataclass
class Shot:
    """A free camera: MuJoCo's orbit convention, angles in degrees."""

    lookat: np.ndarray
    distance: float
    azimuth: float
    elevation: float
    fovy: float = 40.0


def shot_from(eye, target, fovy: float = 40.0) -> Shot:
    """The camera at ``eye`` looking at ``target``."""
    d = np.asarray(target, float) - np.asarray(eye, float)
    dist = float(np.linalg.norm(d))
    return Shot(np.asarray(target, float), dist, math.degrees(math.atan2(d[1], d[0])),
                math.degrees(math.asin(d[2] / dist)), fovy)


def world_xml(terrain: Terrain, static_geoms, vehicle_bodies, assets, width: int, height: int,
              sun=(-0.45, 0.35, -0.62), gain: float = 1.0) -> tuple[str, dict]:
    """(MJCF, in-memory asset files) for a scene. ``gain`` scales every light."""
    n = terrain.heights.shape[0]
    # Filament averages the three directional lights where OpenGL adds them.
    if renderer_name() != "filament":
        gain /= 3.0
    sky = make_sky(to_sun=tuple(-v for v in sun))
    sun_rgb, fill_rgb, bounce_rgb = (" ".join(f"{gain * v:.3f}" for v in rgb) for rgb in
                                     ((3.2, 2.95, 2.55), (0.72, 0.86, 1.15), (0.80, 0.80, 0.70)))
    faces = " ".join(f'{face}="{face}.png"' for face in sky)
    xml = f"""\
<mujoco model="showcase">
  <compiler angle="radian" meshdir="/"/>
  <visual>
    <global offwidth="{width}" offheight="{height}"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight active="0"/>
    <map znear="0.0004" zfar="60" haze="0" shadowclip="1"/>
    <rgba haze="0.72 0.80 0.90 0" fog="0.72 0.80 0.90 0"/>
  </visual>
  <statistic extent="25" center="0 0 0"/>
  <asset>
    <texture name="sky" type="skybox" {faces}/>
    <texture name="ground" type="2d" file="ground.png"/>
    <material name="ground" texture="ground" texrepeat="1 1" texuniform="false" specular="0.02"
              rgba="0.80 0.80 0.80 1"
              shininess="0.02" roughness="0.95"/>
    <hfield name="land" nrow="{n}" ncol="{n}"
            size="{terrain.half_m} {terrain.half_m} {terrain.height_m} 0.5"/>
    {chr(10).join('    ' + a for a in forest_assets())}
    {chr(10).join('    ' + a for a in assets)}
  </asset>
  <worldbody>
    <light name="sun" type="directional" pos="0 0 60" dir="{sun[0]} {sun[1]} {sun[2]}"
           diffuse="{sun_rgb}" specular="0.5 0.5 0.5" castshadow="true"/>
    <light name="sky_fill" type="directional" pos="0 0 60" dir="0.55 -0.25 -0.55"
           diffuse="{fill_rgb}" specular="0.05 0.05 0.05" castshadow="false"/>
    <light name="ground_bounce" type="directional" pos="0 0 -60" dir="-0.15 0.30 0.90"
           diffuse="{bounce_rgb}" specular="0 0 0" castshadow="false"/>
    <geom name="land" type="hfield" hfield="land" material="ground" contype="0" conaffinity="0"/>
{chr(10).join('    ' + g for g in static_geoms)}
{vehicle_bodies}
  </worldbody>
</mujoco>
"""
    return xml, {"ground.png": terrain.texture_png, **{f"{k}.png": v for k, v in sky.items()}}


class Studio:
    """Compile a scene once, then draw it from any camera."""

    def __init__(self, xml: str, files: dict, terrain: Terrain, width: int, height: int,
                 supersample: float = 2.0) -> None:
        self.width, self.height = width, height
        self.size = (int(round(width * supersample / 2)) * 2, int(round(height * supersample / 2)) * 2)
        self.renderer = renderer_name()
        self.model = mujoco.MjModel.from_xml_string(xml, files)
        adr = self.model.hfield_adr[0]
        self.model.hfield_data[adr:adr + terrain.heights.size] = terrain.heights.ravel()
        self.model.vis.global_.offwidth = max(self.model.vis.global_.offwidth, self.size[0])
        self.model.vis.global_.offheight = max(self.model.vis.global_.offheight, self.size[1])
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self._cam = mujoco.MjvCamera()
        self._cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self._opt = mujoco.MjvOption()
        self._opt.geomgroup[:] = (1, 1, 1, 0, 0, 0)
        self._opt.sitegroup[:] = 0
        self._scn = mujoco.MjvScene(self.model, maxgeom=20000)
        if self.renderer == "filament":
            self._init_filament()
        else:
            self._classic = mujoco.Renderer(self.model, self.size[1], self.size[0], max_geom=20000)

    def _init_filament(self) -> None:
        from mujoco import mjrf
        from mujoco.rendering.filament.model_scene import ModelScene
        from mujoco.rendering.filament.renderer import Renderer

        self._ctx = mjrf.Context(mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_DEFAULT))
        self._fil = Renderer(self._ctx)
        self._scene = ModelScene(self._ctx, self.model, self._fil.scene("world"))
        self._buffer = np.zeros((self.size[1], self.size[0], 3), np.uint8)
        self._fil.target("frame", self._buffer)

    def render(self, shot: Shot, settle: int = 0) -> Image.Image:
        cam = self._cam
        cam.lookat[:] = shot.lookat
        cam.distance, cam.azimuth, cam.elevation = shot.distance, shot.azimuth, shot.elevation
        self.model.vis.global_.fovy = shot.fovy
        mujoco.mj_forward(self.model, self.data)
        if self.renderer == "filament":
            from mujoco.rendering.filament.renderer import View

            mujoco.mjv_updateScene(self.model, self.data, self._opt, None, cam,
                                   mujoco.mjtCatBit.mjCAT_ALL, self._scn)
            gl = mujoco.mjv_averageCamera(self._scn.camera[0], self._scn.camera[1])
            aspect = self.size[0] / self.size[1]
            gl.frustum_width = 0.5 * aspect * (gl.frustum_top - gl.frustum_bottom)
            self._scene.update(self.data)
            for _ in range(1 + settle):
                self._fil.render([View("world", "frame", camera=gl)])
            image = Image.fromarray(self._buffer.copy())
        else:
            self._classic.update_scene(self.data, camera=cam, scene_option=self._opt)
            image = Image.fromarray(self._classic.render())
        if image.size != (self.width, self.height):
            image = image.resize((self.width, self.height), Image.LANCZOS)
        return image


def trail(points, radius: float, rgb, alpha=(0.0, 0.85), name: str = "trail",
          dash: tuple[int, int] | None = None) -> list[str]:
    """A thin line through ``points``, fading from ``alpha[0]`` at the first to ``alpha[1]``.

    ``dash=(on, off)`` draws ``on`` segments and leaves out the next ``off``.
    """
    points = np.asarray(points, float)
    geoms = []
    for k, (a, b) in enumerate(zip(points[:-1], points[1:])):
        if np.linalg.norm(b - a) < 1e-4 or (dash and k % sum(dash) >= dash[0]):
            continue
        w = (k + 1) / (len(points) - 1)
        opacity = alpha[0] + (alpha[1] - alpha[0]) * w
        geoms.append(f'<geom name="{name}{k}" type="cylinder" size="{radius:.4f}" '
                     f'fromto="{" ".join(f"{v:.4f}" for v in (*a, *b))}" '
                     f'rgba="{rgb[0]} {rgb[1]} {rgb[2]} {opacity:.3f}" contype="0" conaffinity="0" group="1"/>')
    return geoms


def seamless(frames: list[Image.Image], overlap: int) -> list[Image.Image]:
    """Make a loop of ``len(frames) - overlap`` frames by dissolving the tail into the head."""
    n = len(frames) - overlap
    out = list(frames[:n])
    for i in range(overlap):
        out[i] = Image.blend(frames[n + i], frames[i], (i + 0.5) / overlap)
    return out


def save_still(image: Image.Image, name: str, out: Path = MEDIA) -> Path:
    """A high-quality WebP; GitHub shows it inline and it is a tenth of a PNG."""
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{name}.webp"
    image.save(path, "WEBP", quality=90, method=6)
    print(f"wrote {path.relative_to(REPO) if path.is_relative_to(REPO) else path}"
          f"  {image.size[0]}x{image.size[1]}  {path.stat().st_size / 1e3:.0f} kB")
    return path


def save_clip(frames: list[Image.Image], name: str, fps: float, out: Path = MEDIA,
              limit_mb: float = 4.8) -> Path:
    """A looping animated WebP, re-encoded at lower quality until it fits."""
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{name}.webp"
    for quality in (78, 68, 58, 48, 40, 32):
        frames[0].save(path, "WEBP", save_all=True, append_images=frames[1:], loop=0,
                       duration=round(1000.0 / fps), quality=quality, method=4)
        if path.stat().st_size <= limit_mb * 1e6:
            break
    print(f"wrote {path.relative_to(REPO) if path.is_relative_to(REPO) else path}"
          f"  {frames[0].size[0]}x{frames[0].size[1]}  {len(frames)} frames at {fps:g} fps  "
          f"q{quality}  {path.stat().st_size / 1e6:.2f} MB")
    return path
