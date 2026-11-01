"""Registry of MediaPipe Tasks models (HandLandmarker, PoseLandmarker): official Google URLs,
size and SHA-256, download with verification. Standard library only.

URLs come from the MediaPipe documentation (storage.googleapis.com/mediapipe-models/...). The checksums
were pinned on 2026-11-01 from an actual download of these URLs (size and MD5 matched the GCS
headers ``content-length`` / ``x-goog-hash``). If Google updates a file at the same URL, the check
will fail — this is intentional: the checksums then have to be updated deliberately (``--allow-unpinned`` prints the new ones).

``.task`` files are zip archives with ``*.tflite`` inside; this is checked too.
"""
from __future__ import annotations

import hashlib
import os
import shutil
import tempfile
import zipfile
from dataclasses import dataclass
from typing import Callable, Dict, Optional

_BASE = "https://storage.googleapis.com/mediapipe-models"


@dataclass(frozen=True)
class ModelSpec:
    name: str
    kind: str          # 'hand' | 'pose'
    url: str
    size: int
    sha256: str
    md5: str
    note: str = ""

    @property
    def filename(self) -> str:
        return self.url.rsplit("/", 1)[-1]


MODELS: Dict[str, ModelSpec] = {
    "hand_landmarker": ModelSpec(
        name="hand_landmarker", kind="hand",
        url=f"{_BASE}/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task",
        size=7819105,
        sha256="fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1",
        md5="15318430ea3851670fe9914116a9cfad",
        note="21 points per hand + handedness; up to N hands (num_hands)"),
    "pose_landmarker_lite": ModelSpec(
        name="pose_landmarker_lite", kind="pose",
        url=f"{_BASE}/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task",
        size=5777746,
        sha256="59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a",
        md5="04a75ddf7c811ac7a1a4523266dd7d88",
        note="fastest, less accurate"),
    "pose_landmarker_full": ModelSpec(
        name="pose_landmarker_full", kind="pose",
        url=f"{_BASE}/pose_landmarker/pose_landmarker_full/float16/latest/pose_landmarker_full.task",
        size=9398198,
        sha256="4eaa5eb7a98365221087693fcc286334cf0858e2eb6e15b506aa4a7ecdcec4ad",
        md5="5a9ad88919b2231d02b1fdf4a54090ec",
        note="accuracy/speed balance — the bench default"),
    "pose_landmarker_heavy": ModelSpec(
        name="pose_landmarker_heavy", kind="pose",
        url=f"{_BASE}/pose_landmarker/pose_landmarker_heavy/float16/latest/pose_landmarker_heavy.task",
        size=30664242,
        sha256="64437af838a65d18e5ba7a0d39b465540069bc8aae8308de3e318aad31fcbc7b",
        md5="453dec4d02ccc4d3ce812b6de84fa516",
        note="most accurate, slow on CPU"),
}

POSE_VARIANTS = {"lite": "pose_landmarker_lite", "full": "pose_landmarker_full", "heavy": "pose_landmarker_heavy"}
DEFAULT_POSE = "full"
ENV_MODEL_DIR = "BENCH_MODEL_DIR"


class ModelError(RuntimeError):
    pass


class ModelVerificationError(ModelError):
    """The downloaded file does not match the pinned size/checksum or is not a .task archive."""


def default_model_dir() -> str:
    env = os.environ.get(ENV_MODEL_DIR)
    if env:
        return os.path.expanduser(env)
    return os.path.join(os.path.expanduser("~"), ".cache", "gesture-cine-control", "mediapipe")


def sha256_of(path: str, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def is_task_archive(path: str) -> bool:
    """A MediaPipe ``.task`` is a zip with tflite models inside."""
    try:
        with zipfile.ZipFile(path) as z:
            names = z.namelist()
    except (zipfile.BadZipFile, OSError):
        return False
    return any(n.endswith(".tflite") for n in names)


def verify_model_file(path: str, spec: ModelSpec, strict: bool = True) -> Dict[str, object]:
    """Verifies a model file. strict=False — do not compare with the pinned checksum, but return it."""
    if not os.path.isfile(path):
        raise ModelVerificationError(f"{spec.name}: file not found: {path}")
    size = os.path.getsize(path)
    digest = sha256_of(path)
    ok_archive = is_task_archive(path)
    info = {"path": path, "size": size, "sha256": digest, "is_task_archive": ok_archive,
            "pinned_sha256": spec.sha256, "matches_pin": (size == spec.size and digest == spec.sha256)}
    if not ok_archive:
        raise ModelVerificationError(f"{spec.name}: {path} is not a MediaPipe .task archive (zip with .tflite)")
    if strict and not info["matches_pin"]:
        raise ModelVerificationError(
            f"{spec.name}: file does not match the pinned version: size {size} (expected {spec.size}), "
            f"sha256 {digest} (expected {spec.sha256}). The file was downloaded from {spec.url}. If Google updated the model, "
            f"update the checksums in bench/models.py deliberately or run with --allow-unpinned.")
    return info


Downloader = Callable[[str, str], None]  # (url, dest_path) -> None


def urllib_download(url: str, dest: str, timeout: float = 120.0) -> None:
    """Download via urllib (honors HTTPS_PROXY from the environment). Writes to a temporary file."""
    import urllib.request
    req = urllib.request.Request(url, headers={"User-Agent": "gesture-cine-control-bench/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp, open(dest, "wb") as out:
        shutil.copyfileobj(resp, out, length=1 << 20)


def ensure_model(name: str, model_dir: Optional[str] = None, downloader: Optional[Downloader] = None,
                 force: bool = False, allow_unpinned: bool = False, log: Optional[Callable[[str], None]] = None) -> str:
    """Returns the path to a verified model file, downloading it if necessary.

    * already present and passes verification → nothing is downloaded;
    * missing / corrupted / ``force`` → download to a temporary file, verify, rename;
    * verification failed → ``ModelVerificationError``, the bad file is deleted.
    """
    if name in POSE_VARIANTS:
        name = POSE_VARIANTS[name]
    if name not in MODELS:
        raise ModelError(f"unknown model {name!r}; available: {', '.join(sorted(MODELS))}")
    spec = MODELS[name]
    model_dir = model_dir or default_model_dir()
    os.makedirs(model_dir, exist_ok=True)
    dest = os.path.join(model_dir, spec.filename)
    say = log or (lambda s: None)
    if os.path.isfile(dest) and not force:
        try:
            verify_model_file(dest, spec, strict=not allow_unpinned)
            return dest
        except ModelVerificationError as exc:
            say(f"{spec.name}: existing file failed verification ({exc}); downloading again")
            os.remove(dest)
    dl = downloader or urllib_download
    say(f"{spec.name}: downloading {spec.url} ({spec.size / 1e6:.1f} MB) → {dest}")
    fd, tmp = tempfile.mkstemp(prefix=spec.filename + ".", suffix=".part", dir=model_dir)
    os.close(fd)
    try:
        dl(spec.url, tmp)
        info = verify_model_file(tmp, spec, strict=not allow_unpinned)
        if not info["matches_pin"]:
            say(f"{spec.name}: WARNING — file differs from the pinned one (sha256 {info['sha256']}), "
                f"accepted because of --allow-unpinned")
        os.replace(tmp, dest)
    except Exception:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise
    say(f"{spec.name}: verified, sha256 {spec.sha256[:12]}…")
    return dest


def model_info(path: str, spec: ModelSpec) -> Dict[str, object]:
    """Short record for the JSONL header (without the full path — privacy)."""
    return {"name": spec.name, "file": os.path.basename(path), "sha256": sha256_of(path), "url": spec.url}
