"""Serve a loopback-only grasp curation workspace independently of the ROS runtime."""

from hashlib import sha256
import io
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
from threading import Lock
from typing import Literal

from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from starlette.middleware.trustedhost import TrustedHostMiddleware
import trimesh
import yaml

from visual_grasping.interactive.inference import healthy
from visual_grasping.perception.grasp_generation.preset import validate_library
from visual_grasping.tool_geometry import library_directory

from .geometry import ASSEMBLY, CATALOG, TOOL, TOOL_ID, Clearance, model, propose


ROOT = Path(os.environ.get("GRASP_EDITOR_DATA", "results/grasp_editor"))
OBJECTS = ROOT / "objects"
LIBRARIES = library_directory(ROOT / "libraries", TOOL)
PORT = int(os.environ.get("GRASPGENX_PORT", "5556"))
LIMIT = 16 * 1024 * 1024
INFERENCE = Lock()
WRITE = Lock()
app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1", "[::1]"])


class Generate(BaseModel):
    """Parameters of one explicit CAD generation request."""

    algorithm: Literal["graspgenx", "axes"]
    count: int = Field(default=100, ge=1, le=200)


class Entry(BaseModel):
    """A single reviewed grasp, using metric translation and XYZW rotation."""

    model_config = ConfigDict(allow_inf_nan=False, extra="forbid")
    position_m: tuple[float, float, float]
    quaternion_xyzw: tuple[float, float, float, float]
    opening_m: float
    approach_m: float
    source: Literal["graspgenx", "axes"]
    score: float


class Selection(BaseModel):
    """Ordered entries and the library revision against which they were edited."""

    grasps: list[Entry] = Field(min_length=1, max_length=500)
    revision: str
    gripper: str
    object_id: str


@app.middleware("http")
async def local_writes(request: Request, call_next):
    """Require same-origin browser writes to prevent unsolicited local modifications."""
    origin = request.headers.get("origin")
    if request.method != "GET" and origin and origin != str(request.base_url).rstrip("/"):
        return JSONResponse({"detail": "Cross-origin writes are disabled."}, status_code=403)
    return await call_next(request)


def catalog():
    """Return the stock models installed on this host and immutable imported meshes."""
    stock = [key for key, file in CATALOG.items() if file.is_file()]
    return stock + sorted(path.stem for path in OBJECTS.glob("*.stl"))


def require_object(key):
    """Restrict access to a catalog identifier without accepting filesystem paths."""
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", key) or key not in catalog():
        raise HTTPException(404, "Unknown object.")


def atomic_write(path, content):
    """Replace a complete file atomically and clean up any interrupted write."""
    path.parent.mkdir(exist_ok=True, parents=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        tmp = Path(stream.name)
        try:
            stream.write(content)
            stream.flush()
            tmp.replace(path)
        finally:
            tmp.unlink(missing_ok=True)


def library(key):
    """Load validated saved entries, preserving an edit token for concurrent clients."""
    path = LIBRARIES / (key + ".yaml")
    if not path.is_file():
        return {"revision": "", "grasps": []}
    content = path.read_bytes()
    try:
        rows = validate_library(yaml.safe_load(content), key, TOOL)
    except (ValueError, yaml.YAMLError) as error:
        raise HTTPException(409, f"Library validation failed: {error}") from error
    return {"revision": sha256(content).hexdigest(), "grasps": rows}


@app.get("/api/catalog")
def index():
    """Describe the active tool and advertise the articulated model when installed."""
    tool = {key: np.asarray(value).tolist() for key, value in TOOL.items()}
    if ASSEMBLY is not None:
        tool["model_url"] = "/api/tool.glb"
    return {"objects": catalog(), "gripper": TOOL_ID, "tool": tool,
            "graspgenx": healthy("graspgenx", PORT, 700)}


@app.get("/api/tool.glb")
def tool_glb(request: Request):
    """Serve only the installed end effector, without exposing local file paths."""
    if ASSEMBLY is None:
        raise HTTPException(404, "This scene uses a primitive gripper.")
    headers = {"Cache-Control": "private, no-cache", "ETag": ASSEMBLY.etag}
    if request.headers.get("if-none-match") == ASSEMBLY.etag:
        return Response(status_code=304, headers=headers)
    return Response(ASSEMBLY.glb, media_type="model/gltf-binary", headers=headers)


@app.post("/api/import")
async def import_cad(request: Request, name: str, kind: Literal["stl", "obj", "ply"],
                     units: Literal["mm", "cm", "m"]):
    """Import one local, self-contained triangle mesh without resolving external assets."""
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", name) or name in CATALOG:
        raise HTTPException(400, "Choose a new ASCII mesh key (letters, digits, dash, underscore).")
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > LIMIT:
            raise HTTPException(413, "Mesh files must be at most 16 MiB.")
        data.extend(chunk)
    try:
        options = {"skip_materials": True} if kind == "obj" else {}
        mesh = trimesh.load(io.BytesIO(data), file_type=kind, force="mesh", **options)
        if (not isinstance(mesh, trimesh.Trimesh) or not 1 <= len(mesh.faces) <= 250000
                or not np.isfinite(mesh.vertices).all() or mesh.area <= 0):
            raise ValueError("Invalid mesh.")
        mesh.apply_scale({"mm": 0.001, "cm": 0.01, "m": 1.0}[units])
        if not 0.0001 <= mesh.extents.max() <= 10:
            raise ValueError("Invalid metric extents.")
        content = mesh.export(file_type="stl")
    except Exception as error:
        raise HTTPException(400, "Check the mesh, units and 250,000 triangle limit.") from error
    with WRITE:
        if name in catalog():
            raise HTTPException(409, "This object key already exists. Choose another name.")
        atomic_write(OBJECTS / (name + ".stl"), content)
    return {"key": name}


@app.get("/api/objects/{key}")
def describe(key: str):
    """Check saved grasps against the installed tool before showing their status."""
    require_object(key)
    mesh = model(key, OBJECTS)
    saved = library(key)
    if saved["grasps"]:
        clearance = Clearance(mesh)
        for row in saved["grasps"]:
            row["blocked"] = clearance.blocked(row)
    return {**saved, "key": key, "extents": mesh.extents.tolist(), "faces": len(mesh.faces)}


@app.get("/api/objects/{key}/model.glb")
def glb(key: str):
    """Render exactly the metric mesh used for surface sampling and registration."""
    require_object(key)
    return Response(model(key, OBJECTS).export(file_type="glb"), media_type="model/gltf-binary")


@app.post("/api/objects/{key}/generate")
def generate(key: str, settings: Generate):
    """Return ranked proposals for manual review without persisting them."""
    require_object(key)
    if not INFERENCE.acquire(blocking=False):
        raise HTTPException(409, "Another generation request is in progress.")
    try:
        if settings.algorithm == "graspgenx" and not healthy("graspgenx", PORT, 1500):
            raise HTTPException(503, "Start the GraspGen-X service or select geometric proposals.")
        return propose(model(key, OBJECTS), settings.algorithm, settings.count, PORT)
    except (RuntimeError, ValueError) as error:
        raise HTTPException(502, str(error)) from error
    finally:
        INFERENCE.release()


@app.post("/api/objects/{key}/check")
def check(key: str, entry: Entry):
    """Recheck the actual insertion after editing a candidate."""
    require_object(key)
    try:
        return {"blocked": Clearance(model(key, OBJECTS)).blocked(entry.model_dump(mode="json"))}
    except ValueError as error:
        raise HTTPException(422, str(error)) from error


@app.put("/api/objects/{key}/library")
def save(key: str, selection: Selection):
    """Persist only reviewed, collision-free entries in the operator's priority order."""
    require_object(key)
    rows = [dict(row.model_dump(mode="json"), priority=i) for i, row in enumerate(selection.grasps, 1)]
    document = {"version": 1, "frame": "object", "object_id": selection.object_id,
                "gripper": selection.gripper, "grasps": rows}
    try:
        validate_library(document, key, TOOL)
        clearance = Clearance(model(key, OBJECTS))
        for row in rows:
            if clearance.blocked(row):
                raise HTTPException(422, f"Grasp {row['priority']} intersects the object during insertion.")
    except ValueError as error:
        raise HTTPException(422, str(error)) from error
    with WRITE:
        if library(key)["revision"] != selection.revision:
            raise HTTPException(409, "Another session updated this library. Reload to review the changes.")
        content = yaml.safe_dump(document, sort_keys=False).encode()
        atomic_write(LIBRARIES / (key + ".yaml"), content)
    return {"revision": sha256(content).hexdigest()}


@app.get("/api/objects/{key}/library.yaml")
def download(key: str):
    """Export the latest saved selection as portable YAML."""
    require_object(key)
    path = LIBRARIES / (key + ".yaml")
    if not path.is_file():
        raise HTTPException(404, "Save a library before downloading it.")
    return Response(path.read_bytes(), media_type="application/yaml",
                    headers={"Content-Disposition": f'attachment; filename="{key}.yaml"'})


app.mount("/", StaticFiles(directory=Path(__file__).parent / "web/dist", html=True))
