#!/usr/bin/env python3
"""Install the unmodified Dobot V4 API and its license in the shared asset cache."""

from pathlib import Path
import sys
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/dobot_nova5_moveit"))
from dobot_nova5_moveit.teleoperation.sdk import HASHES, REVISION, sdk_directory, verify


def main():
    """Fetch absent SDK assets and check every file before exposing it to ROS."""
    directory = sdk_directory()
    directory.mkdir(parents=True, exist_ok=True)
    for name in HASHES:
        path = directory / name
        if path.exists():
            verify(name, path.read_bytes())
            continue
        url = f"https://raw.githubusercontent.com/Dobot-Arm/TCP-IP-Python-V4/{REVISION}/{name}"
        with urlopen(url, timeout=30) as response:
            content = response.read()
        verify(name, content)
        with NamedTemporaryFile(dir=directory, delete=False) as tmp:
            tmp.write(content)
        Path(tmp.name).replace(path)
    print(f"Verified Dobot TCP-IP-Python-V4 {REVISION}.")


if __name__ == "__main__":
    main()
