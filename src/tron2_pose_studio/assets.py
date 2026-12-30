"""Upstream DACH geometry, verified before use. No downloads at import time."""

import hashlib
import json
import os
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

DATA = Path(__file__).parent / "data"
COMMIT = "9939c22e69d27653ec0ba8a505859a2903dd1a71"
URL = f"https://raw.githubusercontent.com/limxdynamics/tron2-robot-description/{COMMIT}/tron2a/DACH_TRON2A"
CACHE = Path.home() / ".cache" / "tron2-pose-studio" / COMMIT


def verify(data, size, digest, name):
    if len(data) != size or hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"Model checksum mismatch: {name}. Use a clean model directory.")


def full_model(directory: Path, *, fetch=False):
    _ensure_assets(directory, URL, "assets.json", fetch)
    return directory / "urdf/robot_grasper.urdf", directory / "xml/robot_grasper.xml"


MOBILE_COMMIT = "15f91105b135515c2a3d3f8d7863af6727ea70f9"


def mobile_model():
    directory = CACHE.parent / MOBILE_COMMIT / "DAM_TRON2B"
    url = f"https://raw.githubusercontent.com/limxdynamics/tron2-robot-description/{MOBILE_COMMIT}/tron2b/DAM_TRON2B"
    _ensure_assets(directory, url, "mobile.json", True)
    return directory


WRIST_CAD = tuple(f"meshes/wrist_roll_{side}_Link_cam.STL" for side in "LR")


def mobile_arms():
    """B arm chains with moving fingers, from the same release as DAM_TRON2B."""
    directory = CACHE.parent / MOBILE_COMMIT / "DACH_TRON2B"
    url = f"https://raw.githubusercontent.com/limxdynamics/tron2-robot-description/{MOBILE_COMMIT}/tron2b/DACH_TRON2B"
    first_install = not (directory / "urdf/robot_grasper.urdf").is_file()
    _ensure_assets(directory, url, "mobile_arms.json", True)
    # The B release omits the shared D405 assemblies. Cache only those two
    # A meshes for display. A B-only offline installation can still start.
    if first_install:
        _ensure_assets(CACHE, URL, "assets.json", True, names=WRIST_CAD)
    return directory / "urdf/robot_grasper.urdf", directory / "xml/robot_grasper.xml"


def wrist_cad(directory, link):
    name = f"meshes/{link}_cam.STL"
    local = directory / name
    if local.is_file() or directory != CACHE.parent / MOBILE_COMMIT / "DACH_TRON2B":
        return local
    shared = CACHE / name
    if shared.is_file():
        size, digest = json.loads((DATA / "assets.json").read_text())[name]
        verify(shared.read_bytes(), size, digest, name)
    return shared


def _ensure_assets(directory, url, filename, fetch, *, names=None):
    manifest = json.loads((DATA / filename).read_text())

    def ensure(name):
        size, digest = manifest[name]
        target = directory / name
        if target.is_file():
            verify(target.read_bytes(), size, digest, name)
            return
        if not fetch:
            raise FileNotFoundError(f"Missing {target}. Run tron2-gui --fetch-model first.")
        for attempt in range(3):
            try:
                with urlopen(f"{url}/{name}", timeout=35) as response:
                    blob = response.read(size + 1)
                break
            except OSError as err:
                if attempt == 2:
                    raise OSError(f"Cannot download {name}. Retry or supply --model-dir. {err}") from err
                time.sleep(attempt + 1)
        verify(blob, size, digest, name)
        target.parent.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=target.parent, delete=False) as stream:
            tmp = Path(stream.name)
            stream.write(blob)
        try:
            os.replace(tmp, target)
        finally:
            tmp.unlink(missing_ok=True)

    with ThreadPoolExecutor(max_workers=5) as pool:
        list(pool.map(ensure, manifest if names is None else names))
