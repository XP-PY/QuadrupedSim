"""Load a verified copy of Dobot's V4 Python SDK without fetching code at runtime."""

from functools import lru_cache
import hashlib
import os
from pathlib import Path
from types import ModuleType


REVISION = "805247ae5688caeedacd9eb7846c94c76322513e"
HASHES = {
    "dobot_api.py": "05b738105acd5f2deb503f0192c294088417f48074391c8feb8934f7bf33be8e",
    "LICENSE": "c9d6a1346f605762868bd877f1403126c684e4a5f4091d8d43d21b31ade3136f",
}


def sdk_directory():
    """Locate the shared SDK cache for both source and installed ROS packages."""
    repo = Path(__file__).resolve().parents[4]
    if not (repo / "scripts/dobot_nova5").is_dir():
        repo = Path.cwd()
    shared = Path(os.environ.get("SHARED_ROOT") or repo.parent)
    return shared / ".cache/robot_assets/dobot_nova5/TCP-IP-Python-V4" / REVISION


def verify(name, content):
    """Reject a modified download or a mismatched controller SDK revision."""
    if hashlib.sha256(content).hexdigest() != HASHES[name]:
        raise ValueError(f"Unexpected SHA-256 for Dobot SDK file {name}.")


@lru_cache(maxsize=1)
def official_sdk():
    """Import the exact bytes verified here rather than a namesake on sys.path."""
    path = sdk_directory() / "dobot_api.py"
    try:
        code = path.read_bytes()
    except FileNotFoundError as exc:
        raise RuntimeError("Run python3 scripts/dobot_nova5/download_sdk.py before hardware use.") from exc
    verify(path.name, code)
    sdk = ModuleType("dobot_api")
    sdk.__file__ = str(path)
    exec(compile(code, str(path), "exec"), sdk.__dict__)
    if sdk.MyType.itemsize != 1440:
        raise RuntimeError("Incompatible Dobot V4 feedback record.")
    return sdk
