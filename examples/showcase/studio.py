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
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from fetch_assets import build_skybox_cubemap, has_cc0_sky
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


def resolve_sky(sky_id: str | None = None, sky_yaw_deg: float = 0.0,
                sun: tuple[float, float, float] | None = None,
                sky_kwargs: dict | None = None) -> tuple[dict[str, bytes], tuple[float, float, float]]:
    """Return ``(cubemap_pngs, sun_light_dir)`` using CC0 HDRI when available or procedural fallback."""
    if sky_id and has_cc0_sky(sky_id):
        faces_png, to_sun = build_skybox_cubemap(sky_id, size=1024, yaw_deg=sky_yaw_deg)
        light_dir = sun if sun is not None else (-to_sun[0], -to_sun[1], -to_sun[2])
        return faces_png, light_dir
    light_dir = sun if sun is not None else (-0.45, 0.35, -0.62)
    faces_png = make_sky(to_sun=tuple(-v for v in light_dir), **(sky_kwargs or {}))
    return faces_png, light_dir


def world_xml(terrain: Terrain, static_geoms, vehicle_bodies, assets, width: int, height: int,
              sun: tuple[float, float, float] | None = (-0.45, 0.35, -0.62), gain: float = 1.0,
              sky_id: str | None = None, sky_yaw_deg: float = 0.0,
              sun_rgb_base: tuple[float, float, float] = (3.25, 3.00, 2.62),
              fill_rgb_base: tuple[float, float, float] = (0.78, 0.92, 1.20),
              bounce_rgb_base: tuple[float, float, float] = (0.75, 0.76, 0.68),
              extent: float = 30.0, zfar: float = 80.0, shadowclip: float = 2.4,
              haze: float = 0.0, haze_rgb: tuple[float, float, float] = (0.76, 0.84, 0.93)) -> tuple[str, dict]:
    """(MJCF, in-memory asset files) for a scene. ``gain`` scales every light."""
    n = terrain.heights.shape[0]
    if renderer_name() != "filament":
        gain /= 3.0
    # When sky_id is requested and sun is left at default None, align light with HDRI sun.
    sky, sun_dir = resolve_sky(sky_id=sky_id, sky_yaw_deg=sky_yaw_deg, sun=sun)
    sun_dir_arr = np.asarray(sun_dir, float)
    sun_dir_arr /= max(float(np.linalg.norm(sun_dir_arr)), 1e-9)
    sun_rgb, fill_rgb, bounce_rgb = (
        " ".join(f"{gain * v:.3f}" for v in rgb)
        for rgb in (sun_rgb_base, fill_rgb_base, bounce_rgb_base)
    )
    faces = " ".join(f'{face}="{face}.png"' for face in sky)
    haze_alpha = 1.0 if haze > 0.0 else 0.0
    haze_s = f"{haze_rgb[0]:.3f} {haze_rgb[1]:.3f} {haze_rgb[2]:.3f} {haze_alpha:.3f}"
    xml = f"""\
<mujoco model="showcase">
  <compiler angle="radian" meshdir="/"/>
  <visual>
    <global offwidth="{width}" offheight="{height}"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight active="0"/>
    <map znear="0.0004" zfar="{zfar:g}" haze="{haze:g}" shadowclip="{shadowclip:g}"/>
    <rgba haze="{haze_s}" fog="{haze_s}"/>
  </visual>
  <statistic extent="{extent:g}" center="0 0 0"/>
  <asset>
    <texture name="sky" type="skybox" {faces}/>
    <texture name="ground" type="2d" file="ground.png"/>
    <material name="ground" texture="ground" texrepeat="1 1" texuniform="false" specular="0.04"
              rgba="0.88 0.88 0.88 1"
              shininess="0.04" roughness="0.92"/>
    <hfield name="land" nrow="{n}" ncol="{n}"
            size="{terrain.half_m} {terrain.half_m} {terrain.height_m} 0.5"/>
    {chr(10).join('    ' + a for a in forest_assets())}
    {chr(10).join('    ' + a for a in assets)}
  </asset>
  <worldbody>
    <light name="sun" type="directional" pos="0 0 80"
           dir="{sun_dir_arr[0]:.4f} {sun_dir_arr[1]:.4f} {sun_dir_arr[2]:.4f}"
           diffuse="{sun_rgb}" specular="0.55 0.55 0.52" castshadow="true"/>
    <light name="sky_fill" type="directional" pos="0 0 80"
           dir="{-0.6 * sun_dir_arr[0]:.4f} {-0.6 * sun_dir_arr[1]:.4f} -0.6500"
           diffuse="{fill_rgb}" specular="0.08 0.09 0.11" castshadow="false"/>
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
        self._scn = mujoco.MjvScene(self.model, maxgeom=24000)
        if self.renderer == "filament":
            self._init_filament()
        else:
            self._classic = mujoco.Renderer(self.model, self.size[1], self.size[0], max_geom=24000)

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
    if len(points) < 2:
        return []
    geoms = []
    for k, (a, b) in enumerate(zip(points[:-1], points[1:])):
        if np.linalg.norm(b - a) < 1e-4 or (dash and k % sum(dash) >= dash[0]):
            continue
        w = (k + 1) / max(1, len(points) - 1)
        opacity = alpha[0] + (alpha[1] - alpha[0]) * w
        geoms.append(f'<geom name="{name}{k}" type="cylinder" size="{radius:.4f}" '
                     f'fromto="{" ".join(f"{v:.4f}" for v in (*a, *b))}" '
                     f'rgba="{rgb[0]} {rgb[1]} {rgb[2]} {opacity:.3f}" contype="0" conaffinity="0" group="1"/>')
    return geoms


def mocap_trail_xml(count: int, seg_half_len: float, radius: float,
                    rgb: tuple[float, float, float],
                    alpha: tuple[float, float] = (0.04, 0.78),
                    prefix: str = "comet") -> str:
    """Pre-allocated mocap capsule segments for a dynamic comet-tail flown path."""
    bodies = []
    for k in range(count):
        w = (k + 1) / max(1, count)
        op = alpha[0] + (alpha[1] - alpha[0]) * (w ** 1.25)
        bodies.append(
            f'    <body name="{prefix}_{k}" mocap="true" pos="0 0 -50">\n'
            f'      <geom type="capsule" size="{radius:.4f} {seg_half_len:.4f}" '
            f'rgba="{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} {op:.3f}" '
            f'contype="0" conaffinity="0" group="1"/>\n'
            f'    </body>'
        )
    return "\n".join(bodies)


def _z_align_quat(direction: np.ndarray) -> np.ndarray:
    """Unit quaternion rotating ``+Z`` onto unit vector ``direction``."""
    d = direction / max(float(np.linalg.norm(direction)), 1e-12)
    if d[2] > 0.999999:
        return np.array([1.0, 0.0, 0.0, 0.0])
    if d[2] < -0.999999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    axis = np.array([-d[1], d[0], 0.0])
    axis /= np.linalg.norm(axis)
    half = 0.5 * math.acos(float(np.clip(d[2], -1.0, 1.0)))
    return np.array([math.cos(half), *(math.sin(half) * axis)])


def update_mocap_trail(studio: Studio, points: np.ndarray, count: int,
                       prefix: str = "comet") -> None:
    """Pose ``count`` mocap segments uniformly along ``points`` (oldest -> newest)."""
    pts = np.asarray(points, float)
    if len(pts) < 2:
        return
    diffs = np.diff(pts, axis=0)
    ds = np.linalg.norm(diffs, axis=1)
    cum = np.concatenate([[0.0], np.cumsum(ds)])
    total = float(cum[-1])
    if total < 1e-4:
        return
    samples = np.linspace(0.0, total, count + 1)
    interp = np.column_stack([np.interp(samples, cum, pts[:, ax]) for ax in range(3)])
    for k in range(count):
        bid = mujoco.mj_name2id(studio.model, mujoco.mjtObj.mjOBJ_BODY, f"{prefix}_{k}")
        mid = int(studio.model.body_mocapid[bid])
        a, b = interp[k], interp[k + 1]
        studio.data.mocap_pos[mid] = 0.5 * (a + b)
        studio.data.mocap_quat[mid] = _z_align_quat(b - a)


def seamless(frames: list[Image.Image], overlap: int) -> list[Image.Image]:
    """Make a loop of ``len(frames) - overlap`` frames by dissolving the tail into the head."""
    if overlap <= 0:
        return list(frames)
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
              limit_mb: float = 4.6) -> Path:
    """A looping animated WebP, re-encoded at lower quality until it fits."""
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{name}.webp"
    for quality in (80, 72, 64, 56, 48, 40, 32):
        frames[0].save(path, "WEBP", save_all=True, append_images=frames[1:], loop=0,
                       duration=round(1000.0 / fps), quality=quality, method=4)
        if path.stat().st_size <= limit_mb * 1e6:
            break
    print(f"wrote {path.relative_to(REPO) if path.is_relative_to(REPO) else path}"
          f"  {frames[0].size[0]}x{frames[0].size[1]}  {len(frames)} frames at {fps:g} fps  "
          f"q{quality}  {path.stat().st_size / 1e6:.2f} MB")
    return path


def parse_size(spec: str) -> tuple[int, int]:
    """Parse ``WIDTHxHEIGHT`` into a validated even ``(width, height)`` tuple."""
    parts = spec.lower().split("x")
    if len(parts) != 2:
        raise ValueError(f"invalid --size {spec!r}; expected WIDTHxHEIGHT (e.g. 1920x1080)")
    w, h = int(parts[0]), int(parts[1])
    if w <= 0 or h <= 0 or (w % 2) != 0 or (h % 2) != 0:
        raise ValueError(f"size must be positive even integers, got {w}x{h}")
    return w, h


def ffmpeg_exe() -> str:
    """Return the ffmpeg binary from ``imageio-ffmpeg`` (or system PATH fallback)."""
    try:
        import imageio_ffmpeg

        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        exe = shutil.which("ffmpeg")
        if exe:
            return exe
        raise RuntimeError("ffmpeg not found; install imageio-ffmpeg in the virtual environment")


def save_poster(image: Image.Image, path: Path, limit_kb: float = 250.0) -> Path:
    """Save a single WebP poster frame strictly under ``limit_kb`` kilobytes."""
    path.parent.mkdir(parents=True, exist_ok=True)
    quality = 92
    for quality in (92, 88, 84, 80, 75, 70, 65, 60, 52, 44):
        image.save(path, "WEBP", quality=quality, method=6)
        if path.stat().st_size <= limit_kb * 1000.0:
            break
    print(f"wrote {path}  {image.size[0]}x{image.size[1]}  q{quality}  {path.stat().st_size / 1e3:.1f} kB")
    return path


class FFmpegStreamWriter:
    """Stream RGB frames straight into ffmpeg without holding all frames in RAM.

    When ``crf`` is set, encodes single-pass H.264 directly from the pipe.
    Otherwise, streams raw frames into a temporary lossless intermediate on disk
    and runs two-pass ``libx264`` (High, ``yuv420p``, ``bt709``, ``veryslow``,
    ``+faststart``, no audio) sized cleanly within ``max_mb``.
    """

    def __init__(self, out_mp4: Path, width: int, height: int, fps: float, *,
                 crf: float | None = None, preset: str = "veryslow",
                 max_mb: float = 7.8, keep_lossless: Path | None = None) -> None:
        self.out_mp4 = out_mp4
        self.width = width
        self.height = height
        self.fps = float(fps)
        self.crf = crf
        self.preset = preset
        self.max_mb = float(max_mb)
        self.keep_lossless = keep_lossless
        self.ffmpeg = ffmpeg_exe()
        self.frame_count = 0
        self._tmpdir: tempfile.TemporaryDirectory[str] | None = None
        self._lossless: Path | None = None
        self._proc: subprocess.Popen[bytes] | None = None

    def __enter__(self) -> "FFmpegStreamWriter":
        self.out_mp4.parent.mkdir(parents=True, exist_ok=True)
        in_args = [
            self.ffmpeg, "-y", "-hide_banner", "-loglevel", "warning",
            "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{self.width}x{self.height}", "-r", f"{self.fps:g}",
            "-i", "pipe:0",
        ]
        if self.crf is not None:
            cmd = [
                *in_args,
                "-an",
                "-vf", (
                    "scale=out_color_matrix=bt709:out_range=tv,"
                    "format=yuv420p,"
                    "setparams=colorspace=bt709:color_primaries=bt709:color_trc=bt709:range=tv"
                ),
                "-c:v", "libx264", "-profile:v", "high", "-preset", self.preset,
                "-crf", f"{self.crf:g}", "-pix_fmt", "yuv420p",
                "-colorspace", "bt709", "-color_primaries", "bt709",
                "-color_trc", "bt709", "-color_range", "tv",
                "-x264-params", "colorprim=bt709:transfer=bt709:colormatrix=bt709",
                "-movflags", "+faststart",
                str(self.out_mp4),
            ]
        else:
            self._tmpdir = tempfile.TemporaryDirectory(prefix="ak_showcase_")
            if self.keep_lossless is not None:
                self.keep_lossless.parent.mkdir(parents=True, exist_ok=True)
                self._lossless = self.keep_lossless
            else:
                self._lossless = Path(self._tmpdir.name) / "lossless.mkv"
            cmd = [
                *in_args,
                "-an",
                "-c:v", "libx264rgb", "-crf", "0", "-preset", "ultrafast",
                str(self._lossless),
            ]
        self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        return self

    def write(self, image: Image.Image) -> None:
        if self._proc is None or self._proc.stdin is None:
            raise RuntimeError("FFmpegStreamWriter is not open")
        if image.size != (self.width, self.height):
            image = image.resize((self.width, self.height), Image.LANCZOS)
        if image.mode != "RGB":
            image = image.convert("RGB")
        self._proc.stdin.write(image.tobytes())
        self.frame_count += 1

    def _run_two_pass(self, target_kbps: int) -> int:
        assert self._lossless is not None and self._tmpdir is not None
        passlog = str(Path(self._tmpdir.name) / "x264_2pass")
        common = [
            self.ffmpeg, "-y", "-hide_banner", "-loglevel", "warning",
            "-i", str(self._lossless),
            "-an",
            "-vf", (
                "scale=out_color_matrix=bt709:out_range=tv,"
                "format=yuv420p,"
                "setparams=colorspace=bt709:color_primaries=bt709:color_trc=bt709:range=tv"
            ),
            "-c:v", "libx264", "-profile:v", "high", "-preset", self.preset,
            "-b:v", f"{target_kbps}k", "-pix_fmt", "yuv420p",
            "-colorspace", "bt709", "-color_primaries", "bt709",
            "-color_trc", "bt709", "-color_range", "tv",
            "-x264-params", "colorprim=bt709:transfer=bt709:colormatrix=bt709",
        ]
        subprocess.run([*common, "-pass", "1", "-passlogfile", passlog, "-f", "mp4", os.devnull], check=True)
        subprocess.run(
            [*common, "-pass", "2", "-passlogfile", passlog, "-movflags", "+faststart", str(self.out_mp4)],
            check=True,
        )
        return self.out_mp4.stat().st_size

    def __exit__(self, exc_type, exc, tb) -> None:
        try:
            if self._proc is not None:
                if self._proc.stdin is not None:
                    self._proc.stdin.close()
                rc = self._proc.wait()
                if exc_type is None and rc != 0:
                    raise RuntimeError(f"ffmpeg pipe exited with code {rc}")
            if exc_type is None and self.crf is None and self._lossless is not None:
                duration_s = max(self.frame_count / self.fps, 1e-3)
                budget_bytes = int(self.max_mb * 1_000_000)
                # Leave 3% headroom for MP4 muxer overhead so the output lands right under max_mb.
                target_kbps = max(250, int((budget_bytes * 0.97 * 8.0) / duration_s / 1000.0))
                size = self._run_two_pass(target_kbps)
                if size > budget_bytes:
                    adjusted_kbps = max(250, int(target_kbps * (budget_bytes * 0.97 / size)))
                    size = self._run_two_pass(adjusted_kbps)
                    target_kbps = adjusted_kbps
                print(
                    f"wrote {self.out_mp4}  {self.width}x{self.height}  "
                    f"{self.frame_count} frames at {self.fps:g} fps  ({duration_s:.2f} s, "
                    f"2-pass {target_kbps} kbps, {size / 1e6:.2f} MB)"
                )
            elif exc_type is None and self.out_mp4.is_file():
                duration_s = max(self.frame_count / self.fps, 1e-3)
                size = self.out_mp4.stat().st_size
                print(
                    f"wrote {self.out_mp4}  {self.width}x{self.height}  "
                    f"{self.frame_count} frames at {self.fps:g} fps  ({duration_s:.2f} s, "
                    f"crf {self.crf:g}, {size / 1e6:.2f} MB)"
                )
        finally:
            if self._tmpdir is not None:
                self._tmpdir.cleanup()
