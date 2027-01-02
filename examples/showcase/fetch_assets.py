#!/usr/bin/env python3
"""Download and prepare CC0 assets (Poly Haven) for the MuJoCo showcase scenes.

    python examples/showcase/fetch_assets.py

All downloaded and post-processed files live under ``.local/assets/showcase/``
(gitignored so the repository stays lean). Every showcase scene also provides a
deterministic procedural fallback when ``.local/assets/showcase/`` is absent or
``SHOWCASE_OFFLINE=1`` is set, so tests and offline runs always succeed.

License: every external asset in ``MANIFEST`` is dedicated to the public domain
under **CC0 1.0 Universal** via Poly Haven (https://polyhaven.com/license).
See ``examples/showcase/README.md`` for full source and author attribution.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import sys
import urllib.request

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
_DEFAULT_ASSETS = REPO / ".local" / "assets" / "showcase"
if not _DEFAULT_ASSETS.exists() and REPO.parent.name == "worktrees" and REPO.parents[1].name == ".local":
    _SHARED_ASSETS = REPO.parents[2] / ".local" / "assets" / "showcase"
    if _SHARED_ASSETS.exists():
        _DEFAULT_ASSETS = _SHARED_ASSETS
ASSET_ROOT = Path(os.environ.get("SHOWCASE_ASSET_DIR", _DEFAULT_ASSETS))
RAW_DIR = ASSET_ROOT / "raw"
PROC_DIR = ASSET_ROOT / "processed"
USER_AGENT = "aerial-kit-showcase/1.0 (+https://github.com/RawFish69/aerial-kit)"


# Curated CC0 1.0 assets from Poly Haven with pinned URLs and MD5 checksums.
MANIFEST: dict[str, dict] = {
    "hdris": {
        "kloofendal_48d_partly_cloudy_puresky": {
            "authors": ["Greg Zaal", "Jarod Guest"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky",
            "files": {
                "sky_2k.hdr": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/2k/kloofendal_48d_partly_cloudy_puresky_2k.hdr",
                    "md5": "2eba3a4d7eeb23cbfbeca364c97e7980",
                    "exposure": 1.05,
                }
            },
        },
        "qwantani_afternoon_puresky": {
            "authors": ["Greg Zaal", "Jarod Guest"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/qwantani_afternoon_puresky",
            "files": {
                "sky_2k.hdr": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/2k/qwantani_afternoon_puresky_2k.hdr",
                    "md5": "e6e21b36c07538bc73ae0ce56f0ecfea",
                    "exposure": 1.10,
                }
            },
        },
        "kloppenheim_06_puresky": {
            "authors": ["Greg Zaal", "Jarod Guest"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/kloppenheim_06_puresky",
            "files": {
                "sky_2k.hdr": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/2k/kloppenheim_06_puresky_2k.hdr",
                    "md5": "590a829b3cf71216451655e601d542c6",
                    "exposure": 0.48,
                }
            },
        },
    },
    "textures": {
        "asphalt_track": {
            "authors": ["Dimitrios Savva"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/asphalt_track",
            "files": {
                "diff.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/asphalt_track/asphalt_track_diff_2k.jpg",
                    "md5": "faec159f1f29d231581c32bd256b5ede",
                },
                "nor_gl.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/asphalt_track/asphalt_track_nor_gl_2k.jpg",
                    "md5": "5381e78d5deda41e9ff5dd9c317bfa62",
                },
                "arm.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/asphalt_track/asphalt_track_arm_2k.jpg",
                    "md5": "a528253bac67e8570553c4eac14d97e8",
                },
            },
        },
        "concrete_floor_worn_001": {
            "authors": ["Dimitrios Savva", "Rico Cilliers"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/concrete_floor_worn_001",
            "files": {
                "diff.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/concrete_floor_worn_001/concrete_floor_worn_001_diff_2k.jpg",
                    "md5": "6a3645f19f2ac4b7f60f43419c5d09ec",
                },
                "nor_gl.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/concrete_floor_worn_001/concrete_floor_worn_001_nor_gl_2k.jpg",
                    "md5": "210fbc9fe40492177e79fdb4afda268e",
                },
                "arm.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/concrete_floor_worn_001/concrete_floor_worn_001_arm_2k.jpg",
                    "md5": "ed519bf68bcf8581447a9d3fbc1e8c45",
                },
            },
        },
        "aerial_grass_rock": {
            "authors": ["Rob Tuytel"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/aerial_grass_rock",
            "files": {
                "diff.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_diff_2k.jpg",
                    "md5": "024018554c0002620127749d1f585f3d",
                },
                "nor_gl.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_nor_gl_2k.jpg",
                    "md5": "0c5423ce365169df7c242933b5137696",
                },
                "arm.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_arm_2k.jpg",
                    "md5": "1491ee517b5cf713639f3add1b91c933",
                },
            },
        },
        "aerial_rocks_02": {
            "authors": ["Rob Tuytel"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/aerial_rocks_02",
            "files": {
                "diff.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_rocks_02/aerial_rocks_02_diff_2k.jpg",
                    "md5": "f493fa9b31911f8a30ecd1d41cbc6f3d",
                },
                "nor_gl.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_rocks_02/aerial_rocks_02_nor_gl_2k.jpg",
                    "md5": "7c405cfd3308a2672c99b44e102c328e",
                },
                "arm.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/aerial_rocks_02/aerial_rocks_02_arm_2k.jpg",
                    "md5": "bfc2989858efc9bb32ca82a707741d35",
                },
            },
        },
        "coast_sand_rocks_02": {
            "authors": ["Rob Tuytel"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/coast_sand_rocks_02",
            "files": {
                "diff.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/coast_sand_rocks_02/coast_sand_rocks_02_diff_2k.jpg",
                    "md5": "5c6d2fe8e40a733b078212cd6286bcb3",
                },
                "nor_gl.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/coast_sand_rocks_02/coast_sand_rocks_02_nor_gl_2k.jpg",
                    "md5": "20c06634ac6d350c7baa0f18a24fb272",
                },
                "arm.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/coast_sand_rocks_02/coast_sand_rocks_02_arm_2k.jpg",
                    "md5": "be8efe2a4d9fb0a0725fb815ce9c6ddf",
                },
            },
        },
    },
    "models": {
        "concrete_road_barrier": {
            "authors": ["Amal Kumar"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/concrete_road_barrier",
            "files": {
                "model.gltf": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/gltf/1k/concrete_road_barrier/concrete_road_barrier_1k.gltf",
                    "md5": "6d6feaf068f434e8dc163a1a9d983f4a",
                },
                "concrete_road_barrier.bin": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/gltf/8k/concrete_road_barrier/concrete_road_barrier.bin",
                    "md5": "f256cb4d2bd9e5623b062502605dfcf2",
                },
                "textures/concrete_road_barrier_diff_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/concrete_road_barrier/concrete_road_barrier_diff_1k.jpg",
                    "md5": "0fc11541996e1ddbdb1875dff35bc1c9",
                },
                "textures/concrete_road_barrier_nor_gl_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/concrete_road_barrier/concrete_road_barrier_nor_gl_1k.jpg",
                    "md5": "5cc77a0a52de7f3e6c7405b5bfedfc6f",
                },
                "textures/concrete_road_barrier_arm_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/concrete_road_barrier/concrete_road_barrier_arm_1k.jpg",
                    "md5": "a289412cc7fe2c265f0975b31d8edda1",
                },
            },
        },
        "boulder_01": {
            "authors": ["Rico Cilliers"],
            "license": "CC0-1.0",
            "page": "https://polyhaven.com/a/boulder_01",
            "files": {
                "model.gltf": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/gltf/1k/boulder_01/boulder_01_1k.gltf",
                    "md5": "26e2eef4a1f68c9557c65cd375b21d6c",
                },
                "boulder_01.bin": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/gltf/8k/boulder_01/boulder_01.bin",
                    "md5": "27a19fa031d8b4c3a09261f19c444dc5",
                },
                "textures/boulder_01_diff_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/boulder_01/boulder_01_diff_1k.jpg",
                    "md5": "25f8a843f13369d56d37f49db05ea8c3",
                },
                "textures/boulder_01_nor_gl_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/boulder_01/boulder_01_nor_gl_1k.jpg",
                    "md5": "0c4da644d901144b53e4fe2446f3c389",
                },
                "textures/boulder_01_arm_1k.jpg": {
                    "url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/boulder_01/boulder_01_arm_1k.jpg",
                    "md5": "d632159982cc3121ed3d69b89a122146",
                },
            },
        },
    },
}


def offline_enabled() -> bool:
    return os.environ.get("SHOWCASE_OFFLINE", "").strip().lower() in {"1", "true", "yes"}


def _md5(path: Path) -> str:
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def _download_one(url: str, dest: Path, expected_md5: str) -> tuple[Path, bool]:
    """Download ``url`` to ``dest`` if missing or mismatched; returns (dest, downloaded)."""
    if dest.is_file() and _md5(dest) == expected_md5:
        return dest, False
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_suffix(dest.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=45) as resp, open(part, "wb") as out:
        while True:
            chunk = resp.read(1 << 16)
            if not chunk:
                break
            out.write(chunk)
    actual = _md5(part)
    if actual != expected_md5:
        part.unlink(missing_ok=True)
        raise RuntimeError(f"MD5 mismatch for {url}: expected {expected_md5}, got {actual}")
    part.replace(dest)
    return dest, True


# ------------------------------------------------------------ Radiance .hdr
def read_radiance_hdr(path: Path) -> np.ndarray:
    """Decode a Radiance RGBE ``.hdr`` file into float32 linear RGB ``(H, W, 3)``."""
    raw = path.read_bytes()
    pos = 0
    while True:
        nl = raw.index(b"\n", pos)
        line = raw[pos:nl].decode("ascii", errors="replace").strip()
        pos = nl + 1
        if line == "":
            break
    nl = raw.index(b"\n", pos)
    res_line = raw[pos:nl].decode("ascii").strip().split()
    pos = nl + 1
    # Standard orientation: -Y <height> +X <width>
    height = int(res_line[1])
    width = int(res_line[3])

    rgbe = np.empty((height, width, 4), dtype=np.uint8)
    mv = memoryview(raw)
    for y in range(height):
        if pos + 4 <= len(raw) and raw[pos] == 2 and raw[pos + 1] == 2 and (raw[pos + 2] & 0x80) == 0:
            scan_w = (raw[pos + 2] << 8) | raw[pos + 3]
            if scan_w != width:
                raise ValueError(f"HDR scanline width mismatch: {scan_w} != {width}")
            pos += 4
            for ch in range(4):
                col = 0
                out_ch = rgbe[y, :, ch]
                while col < width:
                    count = raw[pos]
                    pos += 1
                    if count > 128:
                        run = count - 128
                        out_ch[col:col + run] = raw[pos]
                        pos += 1
                        col += run
                    else:
                        out_ch[col:col + count] = mv[pos:pos + count]
                        pos += count
                        col += count
        else:
            nbytes = width * 4
            rgbe[y] = np.frombuffer(mv[pos:pos + nbytes], dtype=np.uint8).reshape(width, 4)
            pos += nbytes

    exp = rgbe[..., 3].astype(np.int32)
    nonzero = exp > 0
    scale = np.zeros_like(exp, dtype=np.float32)
    scale[nonzero] = np.ldexp(1.0, exp[nonzero] - (128 + 8)).astype(np.float32)
    return (rgbe[..., :3].astype(np.float32) + 0.5) * scale[..., None]


def _aces_tonemap(linear_rgb: np.ndarray, exposure: float = 1.0) -> np.ndarray:
    """ACES filmic curve followed by sRGB gamma, returning uint8 RGB."""
    x = np.maximum(linear_rgb * float(exposure), 0.0)
    a, b, c, d, e = 2.51, 0.03, 2.43, 0.59, 0.14
    mapped = np.clip((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0)
    # Slight highlight desaturation keeps sun discs natural white instead of clipped yellow.
    srgb = np.where(mapped <= 0.0031308, 12.92 * mapped, 1.055 * np.power(mapped, 1.0 / 2.4) - 0.055)
    return np.clip(srgb * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)


def _sample_equirect(hdr: np.ndarray, dirs: np.ndarray, yaw_offset_rad: float = 0.0) -> np.ndarray:
    """Bilinearly sample an equirectangular ``(H, W, 3)`` map at unit ENU vectors ``(..., 3)``."""
    h, w, _ = hdr.shape
    dx, dy = dirs[..., 0], dirs[..., 1]
    # Clamp rays below the horizon to the atmospheric horizon band (dz >= 0.015) so distant
    # sea/terrain edges blend into sky mist instead of the HDRI's dark ground hemisphere.
    dz = np.clip(np.maximum(dirs[..., 2], 0.015), -1.0, 1.0)
    az = np.arctan2(dy, dx) + yaw_offset_rad
    # Equirectangular u in [0, W): az = pi -> u = 0, wrapping horizontally.
    u = ((np.pi - az) / (2.0 * np.pi)) % 1.0 * w - 0.5
    v = (np.arccos(dz) / np.pi) * h - 0.5

    u0 = np.floor(u).astype(np.int32)
    v0 = np.floor(v).astype(np.int32)
    fu = (u - u0)[..., None]
    fv = (v - v0)[..., None]
    u1 = (u0 + 1) % w
    u0 = u0 % w
    v1 = np.clip(v0 + 1, 0, h - 1)
    v0 = np.clip(v0, 0, h - 1)

    c00 = hdr[v0, u0]
    c10 = hdr[v0, u1]
    c01 = hdr[v1, u0]
    c11 = hdr[v1, u1]
    return (c00 * (1.0 - fu) + c10 * fu) * (1.0 - fv) + (c01 * (1.0 - fu) + c11 * fu) * fv


def _extract_sun_direction(hdr: np.ndarray, yaw_offset_rad: float = 0.0) -> tuple[float, float, float]:
    """Find the unit ENU vector pointing TOWARDS the sun peak in the HDRI."""
    h, w, _ = hdr.shape
    lum = 0.2126 * hdr[..., 0] + 0.7152 * hdr[..., 1] + 0.0722 * hdr[..., 2]
    # Weight by solid angle sin(theta) and keep upper hemisphere above horizon.
    uu = (np.arange(w, dtype=np.float64) + 0.5) / w
    vv = (np.arange(h, dtype=np.float64) + 0.5) / h
    theta = vv[:, None] * np.pi
    az = np.pi - 2.0 * np.pi * uu[None, :] - yaw_offset_rad
    sin_t = np.sin(theta)
    weights = lum.astype(np.float64) * sin_t
    weights[vv >= 0.48, :] = 0.0
    thresh = np.quantile(weights[weights > 0], 0.9992) if np.any(weights > 0) else 0.0
    mask = weights >= thresh
    w_top = weights[mask]
    dx = (sin_t * np.cos(az))[mask]
    dy = (sin_t * np.sin(az))[mask]
    dz = np.broadcast_to(np.cos(theta), (h, w))[mask]
    vec = np.array([np.sum(w_top * dx), np.sum(w_top * dy), np.sum(w_top * dz)], dtype=float)
    n = float(np.linalg.norm(vec))
    if n < 1e-9:
        return (0.45, -0.35, 0.62)
    vec /= n
    # Clamp minimum sun elevation to ~24 deg so shadows stay crisp and bounded on the terrain.
    if vec[2] < 0.42:
        xy = vec[:2] / max(float(np.linalg.norm(vec[:2])), 1e-9) * math.sqrt(1.0 - 0.42 ** 2)
        vec = np.array([xy[0], xy[1], 0.42], dtype=float)
    return (float(vec[0]), float(vec[1]), float(vec[2]))


def build_skybox_cubemap(sky_id: str, size: int = 1024, yaw_deg: float = 0.0,
                         exposure_scale: float = 1.0) -> tuple[dict[str, bytes], tuple[float, float, float]]:
    """Convert a downloaded Poly Haven ``.hdr`` into 6 MuJoCo Filament skybox face PNGs."""
    base_exp = float(MANIFEST["hdris"][sky_id]["files"]["sky_2k.hdr"].get("exposure", 1.0))
    exposure = base_exp * float(exposure_scale)
    tag = f"{sky_id}_s{size}_y{int(round(yaw_deg))}_e{int(round(exposure * 100))}_h2"
    out_dir = PROC_DIR / "cubemaps" / tag
    meta_path = out_dir / "meta.json"
    face_names = ("fileright", "filefront", "fileleft", "fileback", "fileup", "filedown")
    if meta_path.is_file() and all((out_dir / f"{f}.png").is_file() for f in face_names):
        meta = json.loads(meta_path.read_text())
        return {f: (out_dir / f"{f}.png").read_bytes() for f in face_names}, tuple(meta["to_sun"])

    hdr_path = RAW_DIR / "hdris" / sky_id / "sky_2k.hdr"
    if not hdr_path.is_file():
        raise FileNotFoundError(f"HDRI not downloaded: {hdr_path}")

    hdr = read_radiance_hdr(hdr_path)
    yaw_rad = math.radians(yaw_deg)
    to_sun = _extract_sun_direction(hdr, yaw_offset_rad=yaw_rad)

    u, v = np.meshgrid((np.arange(size, dtype=np.float32) + 0.5) / size,
                       (np.arange(size, dtype=np.float32) + 0.5) / size)
    s, t, one = 1.0 - 2.0 * u, 1.0 - 2.0 * v, np.ones_like(u)
    faces = {
        "fileright": (one, -s, t),
        "filefront": (-s, -one, t),
        "fileleft": (-one, s, t),
        "fileback": (s, one, t),
        "fileup": (2.0 * u - 1.0, 1.0 - 2.0 * v, one),
        "filedown": (1.0 - 2.0 * v, 2.0 * u - 1.0, -one),
    }

    out_dir.mkdir(parents=True, exist_ok=True)
    pngs: dict[str, bytes] = {}
    for name, comps in faces.items():
        d = np.stack(comps, axis=-1)
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
        sampled = _sample_equirect(hdr, d, yaw_offset_rad=yaw_rad)
        rgb8 = _aces_tonemap(sampled, exposure=exposure)
        buf = io.BytesIO()
        Image.fromarray(rgb8).save(buf, format="PNG", compress_level=4)
        data = buf.getvalue()
        (out_dir / f"{name}.png").write_bytes(data)
        pngs[name] = data

    meta_path.write_text(json.dumps({"sky_id": sky_id, "size": size, "yaw_deg": yaw_deg, "to_sun": list(to_sun)}, indent=2))
    return pngs, to_sun


# ------------------------------------------------------------ glTF -> .msh
def _gltf_accessor_array(gltf: dict, blob: bytes, acc_idx: int) -> np.ndarray:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    comp_map = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
    count_map = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}
    dtype = comp_map[acc["componentType"]]
    width = count_map[acc["type"]]
    offset = int(bv.get("byteOffset", 0)) + int(acc.get("byteOffset", 0))
    stride = int(bv.get("byteStride", 0))
    count = int(acc["count"])
    elem_bytes = np.dtype(dtype).itemsize * width
    if stride and stride != elem_bytes:
        raw = np.frombuffer(blob, dtype=np.uint8, count=stride * count, offset=offset).reshape(count, stride)
        return np.frombuffer(raw[:, :elem_bytes].tobytes(), dtype=dtype).reshape(count, width)
    arr = np.frombuffer(blob, dtype=dtype, count=count * width, offset=offset)
    return arr.reshape(count, width) if width > 1 else arr


def build_gltf_msh(model_id: str) -> Path:
    """Convert a downloaded Poly Haven 1K glTF into a Z-up grounded MuJoCo ``.msh``."""
    out_dir = PROC_DIR / "models" / model_id
    msh_path = out_dir / f"{model_id}.msh"
    meta_path = out_dir / "meta.json"
    if msh_path.is_file() and meta_path.is_file():
        return msh_path

    raw_model = RAW_DIR / "models" / model_id
    gltf = json.loads((raw_model / "model.gltf").read_text())
    bin_uri = gltf["buffers"][0]["uri"]
    blob = (raw_model / bin_uri).read_bytes()

    prim = gltf["meshes"][0]["primitives"][0]
    attrs = prim["attributes"]
    pos_yup = _gltf_accessor_array(gltf, blob, attrs["POSITION"]).astype(np.float32)
    nor_yup = _gltf_accessor_array(gltf, blob, attrs["NORMAL"]).astype(np.float32)
    uv = _gltf_accessor_array(gltf, blob, attrs["TEXCOORD_0"]).astype(np.float32)
    faces = _gltf_accessor_array(gltf, blob, prim["indices"]).astype(np.int32).reshape(-1, 3)

    # Rotate glTF Y-up (x, y_up, z) -> MuJoCo Z-up (x, -z, y_up), preserving right-handed winding.
    v = np.column_stack([pos_yup[:, 0], -pos_yup[:, 2], pos_yup[:, 1]]).astype(np.float32)
    n = np.column_stack([nor_yup[:, 0], -nor_yup[:, 2], nor_yup[:, 1]]).astype(np.float32)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)

    # Centre in XY and place base at Z = 0.
    xy_mid = 0.5 * (v[:, :2].min(axis=0) + v[:, :2].max(axis=0))
    v[:, 0] -= xy_mid[0]
    v[:, 1] -= xy_mid[1]
    v[:, 2] -= float(v[:, 2].min())

    out_dir.mkdir(parents=True, exist_ok=True)
    with open(msh_path, "wb") as f:
        f.write(struct.pack("<4i", len(v), len(n), len(uv), len(faces)))
        f.write(v.astype("<f4").tobytes())
        f.write(n.astype("<f4").tobytes())
        f.write(uv.astype("<f4").tobytes())
        f.write(faces.astype("<i4").tobytes())

    bounds = (v.max(axis=0) - v.min(axis=0)).tolist()
    meta_path.write_text(json.dumps({
        "model_id": model_id,
        "vertices": int(len(v)),
        "faces": int(len(faces)),
        "size_xyz_m": [round(float(x), 4) for x in bounds],
    }, indent=2))
    return msh_path


# ------------------------------------------------------------ Scene Loaders
def has_cc0_sky(sky_id: str) -> bool:
    return not offline_enabled() and (RAW_DIR / "hdris" / sky_id / "sky_2k.hdr").is_file()


def has_cc0_texture(tex_id: str) -> bool:
    return not offline_enabled() and (RAW_DIR / "textures" / tex_id / "diff.jpg").is_file()


def has_cc0_model(model_id: str) -> bool:
    return not offline_enabled() and (RAW_DIR / "models" / model_id / "model.gltf").is_file()


def load_texture_array(tex_id: str, size: int | None = None) -> np.ndarray | None:
    """Return float32 RGB ``(H, W, 3)`` in 0..255 for ``tex_id``, or ``None`` if offline."""
    if not has_cc0_texture(tex_id):
        return None
    img = Image.open(RAW_DIR / "textures" / tex_id / "diff.jpg").convert("RGB")
    if size is not None and img.size != (size, size):
        img = img.resize((size, size), Image.LANCZOS)
    return np.asarray(img, dtype=np.float32)


def _ensure_png(jpg_path: Path, png_path: Path, max_size: int = 1024) -> Path:
    """Convert a downloaded CC0 JPEG map to PNG (MuJoCo's native lodepng format)."""
    if png_path.is_file():
        return png_path
    png_path.parent.mkdir(parents=True, exist_ok=True)
    img = Image.open(jpg_path).convert("RGB")
    if max(img.size) > max_size:
        img = img.resize((max_size, max_size), Image.LANCZOS)
    img.save(png_path, format="PNG", compress_level=3)
    return png_path


def pbr_texture_files(tex_id: str) -> dict[str, Path] | None:
    """Return ``{'rgb': Path, 'normal': Path, 'orm': Path}`` PNGs if downloaded, else ``None``."""
    if not has_cc0_texture(tex_id):
        return None
    raw_folder = RAW_DIR / "textures" / tex_id
    proc_folder = PROC_DIR / "textures" / tex_id
    out = {"rgb": _ensure_png(raw_folder / "diff.jpg", proc_folder / "diff.png")}
    if (raw_folder / "nor_gl.jpg").is_file():
        out["normal"] = _ensure_png(raw_folder / "nor_gl.jpg", proc_folder / "nor_gl.png")
    if (raw_folder / "arm.jpg").is_file():
        out["orm"] = _ensure_png(raw_folder / "arm.jpg", proc_folder / "arm.png")
    return out


def pbr_material_xml(mat_name: str, tex_id: str, texrepeat: tuple[float, float] = (1.0, 1.0),
                     fallback_rgba: tuple[float, float, float, float] = (0.32, 0.33, 0.35, 1.0),
                     roughness: float = 0.85, metallic: float = 0.0,
                     texuniform: bool = False) -> list[str]:
    """MJCF ``<texture>`` + PBR ``<material>`` entries for ``tex_id``, with procedural fallback."""
    paths = pbr_texture_files(tex_id)
    rep = f"{texrepeat[0]:g} {texrepeat[1]:g}"
    uni = "true" if texuniform else "false"
    if paths is None:
        rgba_s = " ".join(f"{c:.3f}" for c in fallback_rgba)
        return [
            f'<texture name="{mat_name}_proc" type="2d" builtin="flat" '
            f'rgb1="{fallback_rgba[0]:.3f} {fallback_rgba[1]:.3f} {fallback_rgba[2]:.3f}" '
            f'rgb2="{fallback_rgba[0]*0.88:.3f} {fallback_rgba[1]*0.88:.3f} {fallback_rgba[2]*0.88:.3f}" '
            'width="128" height="128" mark="random" markrgb="0.22 0.22 0.24"/>',
            f'<material name="{mat_name}" texture="{mat_name}_proc" texrepeat="{rep}" texuniform="{uni}" '
            f'rgba="{rgba_s}" roughness="{roughness:.3f}" metallic="{metallic:.3f}" specular="0.12"/>',
        ]
    xml = [f'<texture name="{mat_name}_rgb" type="2d" file="{paths["rgb"]}"/>']
    layers = [f'  <layer texture="{mat_name}_rgb" role="rgb"/>']
    if "normal" in paths:
        xml.append(f'<texture name="{mat_name}_nor" type="2d" file="{paths["normal"]}"/>')
        layers.append(f'  <layer texture="{mat_name}_nor" role="normal"/>')
    if "orm" in paths:
        xml.append(f'<texture name="{mat_name}_orm" type="2d" file="{paths["orm"]}"/>')
        layers.append(f'  <layer texture="{mat_name}_orm" role="orm"/>')
    xml.append(
        f'<material name="{mat_name}" texrepeat="{rep}" texuniform="{uni}" '
        f'roughness="{roughness:.3f}" metallic="{metallic:.3f}">\n'
        + "\n".join(layers)
        + "\n</material>"
    )
    return xml


def model_asset_xml(model_id: str, asset_name: str, scale: float = 1.0) -> tuple[list[str], bool]:
    """Return ``(asset_xml_lines, available)`` for a CC0 glTF prop model."""
    if not has_cc0_model(model_id):
        return [], False
    msh = build_gltf_msh(model_id)
    tex_dir = RAW_DIR / "models" / model_id / "textures"
    proc_tex = PROC_DIR / "models" / model_id
    diff = _ensure_png(tex_dir / f"{model_id}_diff_1k.jpg", proc_tex / "diff.png")
    nor = _ensure_png(tex_dir / f"{model_id}_nor_gl_1k.jpg", proc_tex / "nor_gl.png")
    arm = _ensure_png(tex_dir / f"{model_id}_arm_1k.jpg", proc_tex / "arm.png")
    xml = [
        f'<mesh name="{asset_name}_mesh" file="{msh}" scale="{scale:g} {scale:g} {scale:g}" inertia="shell"/>',
        f'<texture name="{asset_name}_rgb" type="2d" file="{diff}"/>',
        f'<texture name="{asset_name}_nor" type="2d" file="{nor}"/>',
        f'<texture name="{asset_name}_orm" type="2d" file="{arm}"/>',
        f'<material name="{asset_name}_mat" roughness="0.88" metallic="0.0">\n'
        f'  <layer texture="{asset_name}_rgb" role="rgb"/>\n'
        f'  <layer texture="{asset_name}_nor" role="normal"/>\n'
        f'  <layer texture="{asset_name}_orm" role="orm"/>\n'
        f'</material>',
    ]
    return xml, True


# ------------------------------------------------------------ CLI Runner
def fetch_all(categories: tuple[str, ...] = ("hdris", "textures", "models"),
              workers: int = 6) -> dict[str, int]:
    jobs = []
    for cat in categories:
        for asset_id, entry in MANIFEST.get(cat, {}).items():
            for rel_name, spec in entry["files"].items():
                dest = RAW_DIR / cat / asset_id / rel_name
                jobs.append((cat, asset_id, rel_name, spec["url"], dest, spec["md5"]))

    downloaded, cached = 0, 0
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futures = {
            pool.submit(_download_one, url, dest, md5): (cat, asset_id, rel_name)
            for cat, asset_id, rel_name, url, dest, md5 in jobs
        }
        for fut in as_completed(futures):
            cat, asset_id, rel_name = futures[fut]
            dest, did_dl = fut.result()
            if did_dl:
                downloaded += 1
                print(f"  fetched {cat}/{asset_id}/{rel_name} ({dest.stat().st_size / 1e6:.2f} MB)")
            else:
                cached += 1

    if "hdris" in categories:
        for sky_id in MANIFEST["hdris"]:
            _, sun = build_skybox_cubemap(sky_id, size=1024, yaw_deg=0.0)
            print(f"  prepared skybox cubemap {sky_id} (sun ENU = {sun[0]:.2f}, {sun[1]:.2f}, {sun[2]:.2f})")

    if "models" in categories:
        for model_id in MANIFEST["models"]:
            msh = build_gltf_msh(model_id)
            meta = json.loads((msh.parent / "meta.json").read_text())
            print(f"  prepared mesh {model_id}.msh ({meta['faces']} tris, size {meta['size_xyz_m']} m)")

    total_bytes = sum(p.stat().st_size for p in ASSET_ROOT.rglob("*") if p.is_file())
    print(f"CC0 showcase assets ready in {ASSET_ROOT} "
          f"({downloaded} downloaded, {cached} cached, {total_bytes / 1e6:.1f} MB total)")
    return {"downloaded": downloaded, "cached": cached, "bytes": total_bytes}


def verify_manifest() -> bool:
    ok = True
    for cat, items in MANIFEST.items():
        for asset_id, entry in items.items():
            for rel_name, spec in entry["files"].items():
                dest = RAW_DIR / cat / asset_id / rel_name
                if not dest.is_file():
                    print(f"MISSING: {dest}")
                    ok = False
                elif _md5(dest) != spec["md5"]:
                    print(f"BAD MD5: {dest}")
                    ok = False
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--verify", action="store_true", help="verify already-fetched files without downloading")
    parser.add_argument("--only", nargs="+", choices=("hdris", "textures", "models"),
                        default=("hdris", "textures", "models"))
    args = parser.parse_args()
    if args.verify:
        good = verify_manifest()
        print("All CC0 assets verified." if good else "Verification failed; run fetch_assets.py.")
        return 0 if good else 1
    fetch_all(tuple(args.only))
    return 0


if __name__ == "__main__":
    sys.exit(main())
