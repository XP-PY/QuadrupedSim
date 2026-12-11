#!/usr/bin/env python3
"""Download and verify the official D1 Max URDF archive."""

import argparse
import hashlib
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[2]
ARCHIVE_NAME = "d1-max-urdf.zip"
ARCHIVE_URL = (
    "https://cms-tos.agibot.com/legacy/cn/file/ueditor/php/upload/file/"
    "20260515/1778836628774244.zip"
)
ARCHIVE_SHA256 = "54d730f0c4941c42e392fed5dcffef356ceb3ff6e7aa848b4e54c559c8b55de7"


def cached_archive_path():
    """Return the archive path under the shared workspace cache."""
    workspace = Path(os.environ.get("SHARED_ROOT") or ROOT.parent).expanduser()
    return workspace.resolve() / ".cache/robot_assets/d1_max" / ARCHIVE_NAME


def file_sha256(path):
    """Return the SHA-256 digest of a file without loading it all into memory."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def verify_official_archive(path):
    """Return the SHA-256 digest or raise ValueError if it differs from the pin."""
    actual = file_sha256(path)
    if actual != ARCHIVE_SHA256:
        raise ValueError(f"SHA-256 mismatch for {path}. Expected {ARCHIVE_SHA256}, got {actual}.")
    return actual


def resolve_archive(override):
    """Select the verified cache entry or an explicit local archive.

    Args:
        override: Optional archive path passed with `--archive`.

    Returns:
        A tuple of the selected absolute archive path and its SHA-256 digest.

    Raises:
        FileNotFoundError: If the requested archive is missing.
        ValueError: If the default cached archive fails checksum verification.
    """
    archive = cached_archive_path() if override is None else override.expanduser().resolve()
    if not archive.is_file():
        if override is None:
            raise FileNotFoundError(
                f"Official URDF archive was not found at {archive}. "
                "Run python scripts/d1_max/download_urdf.py to download it."
            )
        raise FileNotFoundError(f"URDF archive was not found at {archive}.")
    checksum = verify_official_archive(archive) if override is None else file_sha256(archive)
    return archive, checksum


def source_urdf_member(archive):
    """Find the source URDF ahead of any deeper ROS install copies in the ZIP."""
    candidates = (
        name for name in archive.namelist()
        if name == "urdf/max.urdf" or name.endswith("/urdf/max.urdf")
    )
    member = min(candidates, key=lambda name: (name.count("/"), name), default=None)
    if member is None:
        raise ValueError("The ZIP does not contain a D1 Max urdf/max.urdf file.")
    return member


def download_archive(destination):
    """Put a verified copy of the official ZIP in the shared cache.

    Args:
        destination: Cache path for the official archive.

    Raises:
        OSError: If downloading or writing the archive fails.
        ValueError: If a downloaded or existing archive has a different checksum.
    """
    if not destination.exists():
        destination.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix=".d1-max-urdf-", dir=destination.parent) as directory:
            staged = Path(directory) / ARCHIVE_NAME
            with urlopen(ARCHIVE_URL, timeout=30) as response, staged.open("wb") as stream:
                shutil.copyfileobj(response, stream, length=1024 * 1024)
            verify_official_archive(staged)
            try:
                destination.hardlink_to(staged)
            except FileExistsError:
                # Another download may have populated the cache first.
                pass
    verify_official_archive(destination)


def main():
    """Download the pinned archive and print its verified cache location."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    destination = cached_archive_path()
    try:
        download_archive(destination)
    except (OSError, ValueError) as error:
        parser.exit(1, f"URDF download failed. {error}\n")
    print(f"Verified D1 Max URDF archive at {destination}")


if __name__ == "__main__":
    main()
