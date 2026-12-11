#!/usr/bin/env python3
"""Download and verify the pinned Dobot Nova 5 robot description."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import logging
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[2]
REPOSITORY = "Dobot-Arm/DOBOT_6Axis_ROS2_V4"
REVISION = "7807ef8fb31e8f86a76cd474a4a9cddffef6eca9"
SOURCE_URL = f"https://raw.githubusercontent.com/{REPOSITORY}/{REVISION}"
LOGGER = logging.getLogger(__name__)
URDF_FILE = "dobot_rviz/urdf/nova5_robot.urdf"
MESH_DIR = "dobot_rviz/meshes/nova5"
SOURCE_HASHES = {
    "LICENSE": "a55351a1634b6cd46d2ca5555459a245761e11ac9956e3771faf343187cf2132",
    URDF_FILE: "a06be8da9cc05f59ba7495254543677c59647f7abcdf96c7a7cc79114b2843c5",
    f"{MESH_DIR}/base_link.STL": "ba127c64cf21500b64df841ea6563afbc9e0247ea60e52c7366e0fb2fe2bb43c",
    f"{MESH_DIR}/Link1.STL": "9c83374745953200965462041d798c6c57c371438ccdf0948c74047a589a17b0",
    f"{MESH_DIR}/Link2.STL": "9d6260d192b97db709006b8a0f8f3d68c608d4d522cea7e2a990ead86b190ee1",
    f"{MESH_DIR}/Link3.STL": "dd3f5b5101e612a9bb67c91b581b75e4a157d3201c30ae4b5d97b490d07e3898",
    f"{MESH_DIR}/Link4.STL": "8815c3d12f352a9deb19b925a7a077b7690d3c37d1cfc4bfa2dff84d9cb5e4b2",
    f"{MESH_DIR}/Link5.STL": "acb9f5a49b2faa7e284d106afd401bd411d04d77d2a6b8a64833a5b3569a4a30",
    f"{MESH_DIR}/Link6.STL": "fce89b691a627dabf0e06ad31ba851478fb42f09101da52d3e66c5c42972bf70",
}


def cache_path():
    """Return the shared cache directory for the pinned source revision."""
    workspace = Path(os.environ.get("SHARED_ROOT") or ROOT.parent).expanduser().resolve()
    return workspace / ".cache/robot_assets/dobot_nova5" / REVISION


def verify_file(path, expected):
    """Raise an error if a source file is missing or has an unexpected SHA-256."""
    if not path.is_file():
        raise FileNotFoundError(
            f"Nova 5 source file was not found at {path}. "
            "Run python scripts/dobot_nova5/download_description.py."
        )
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise ValueError(f"SHA-256 mismatch for {path}. Expected {expected}, got {actual}.")


def require_description():
    """Return the cache directory after verifying the URDF, meshes, and license."""
    cache = cache_path()
    for name, expected in SOURCE_HASHES.items():
        verify_file(cache / name, expected)
    return cache


def download_file(cache, name, expected):
    """Publish a verified source file without replacing an existing cache entry.

    Args:
        cache: Directory for the pinned source revision.
        name: File path relative to the upstream repository.
        expected: SHA-256 digest of the pinned file.
    """
    destination = cache / name
    if not destination.exists():
        LOGGER.info("Downloading %s", name)
        destination.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix=".nova5-download-", dir=destination.parent) as directory:
            staged = Path(directory) / destination.name
            for attempt in range(3):
                try:
                    with urlopen(f"{SOURCE_URL}/{name}", timeout=15) as response, staged.open("wb") as stream:
                        shutil.copyfileobj(response, stream)
                except OSError:
                    if attempt == 2:
                        raise
                else:
                    break
            verify_file(staged, expected)
            try:
                destination.hardlink_to(staged)
            except FileExistsError:
                # A concurrent downloader may have verified and published the file.
                pass
    verify_file(destination, expected)


def main():
    """Download or reuse the official files and print the verified cache path."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    cache = cache_path()
    try:
        with ThreadPoolExecutor(max_workers=4) as workers:
            downloads = [
                workers.submit(download_file, cache, name, expected)
                for name, expected in SOURCE_HASHES.items()
            ]
            for download in downloads:
                download.result()
    except (OSError, ValueError) as error:
        parser.exit(1, f"Nova 5 source preparation failed. {error}\n")
    print(f"Verified Nova 5 description at {cache}")


if __name__ == "__main__":
    main()
