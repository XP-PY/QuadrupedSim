"""Adapter for the official NVlabs FoundationPose model-based pipeline."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from visual_grasping.perception.target_tracking import PoseStream, TrackingStatus, depth_image, seed_mask


def uv_mesh(asset, *, flat=False):
    """Use identical vertices, normals and UV seams for both texture treatments."""
    from PIL import Image

    with np.load(asset) as data:
        pixels = data["rgb"]
        if flat:
            pixels[:] = data["gray"]
        visual = trimesh.visual.TextureVisuals(uv=data["uv"], image=Image.fromarray(pixels))
        return trimesh.Trimesh(data["vertices"], data["faces"], visual=visual, process=False)


def load_mesh(spec, scene):
    """Load a metric CAD mesh or export the stock MJCF primitives in body coordinates.

    Only local geometry, material colors and dimensions are used. World placement
    and simulated free-joint poses must never enter registration.
    """
    if "path" in spec:
        mesh = trimesh.load(spec["path"], force="mesh")
        mesh.apply_scale(float(spec.get("scale_to_m", 1.0)))
        return mesh
    xml = ET.parse(scene)
    body = xml.find(f"worldbody/body[@name='{spec['body']}']")
    if body is None:
        raise ValueError("The model geometry is missing from the specified scene.")
    parts = []
    for geom in body.findall("geom"):
        if {"quat", "euler", "axisangle", "xyaxes", "zaxis", "fromto"} & geom.attrib.keys():
            raise ValueError("Provide an explicit CAD mesh for rotated geometry.")
        if geom.get("type") == "mesh":
            # The textured scene uses one visible OBJ and an invisible collision box.
            asset = xml.find(f"asset/mesh[@name='{geom.attrib['mesh']}']")
            mesh = trimesh.load(Path(scene).parent / asset.attrib["file"], force="mesh")
            mesh.apply_scale(np.fromstring(asset.get("scale", "1 1 1"), sep=" "))
            mesh.apply_translation(np.fromstring(geom.get("pos", "0 0 0"), sep=" "))
            return mesh
        size = np.fromstring(geom.attrib["size"], sep=" ")
        if geom.get("type") == "box":
            part = trimesh.creation.box(extents=size * 2)
        elif geom.get("type") == "cylinder":
            part = trimesh.creation.cylinder(radius=size[0], height=2 * size[1], sections=64)
        else:
            raise ValueError("Provide a CAD mesh for non-primitive target geometry.")
        part.apply_translation(np.fromstring(geom.get("pos", "0 0 0"), sep=" "))
        rgba = np.fromstring(geom.get("rgba", "0.5 0.5 0.5 1"), sep=" ")
        part.visual.vertex_colors = (rgba * 255).astype(np.uint8)
        parts.append(part)
    return trimesh.util.concatenate(parts)


def mesh_surface_mask(mesh, points_m, tolerance_m):
    """Label observed XYZ points within a metric distance of the original mesh.

    Both inputs use the uncentered CAD frame. The bounding box only accelerates
    the query. Unsigned triangle distances also work for open or concave scans.
    """
    import open3d as o3d

    lower, upper = mesh.bounds
    near = np.all((points_m >= lower - tolerance_m) & (points_m <= upper + tolerance_m), axis=1)
    mask = np.zeros(len(points_m), dtype=bool)
    if near.any():
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(np.asarray(mesh.vertices, dtype=np.float32),
                            np.asarray(mesh.faces, dtype=np.uint32))
        distances = scene.compute_distance(np.asarray(points_m[near], dtype=np.float32)).numpy()
        mask[near] = distances <= tolerance_m
    return mask


class FoundationPoseTracker(PoseStream):
    """Estimate the mesh pose with the official registration and refinement models."""

    def __init__(self, config, mesh, scratch, sam2_checkpoint=None):
        """Load the two pose networks and, when enabled, the independent mask verifier."""
        import nvdiffrast.torch as dr
        from estimater import FoundationPose, PoseRefinePredictor, ScorePredictor

        super().__init__("mesh")
        # Keep the original CAD frame. The estimator uses a centered copy internally.
        self.registration_mesh = mesh
        self.register_steps = int(config["register_iterations"])
        self.track_steps = int(config["track_iterations"])
        self.estimator = FoundationPose(
            model_pts=mesh.vertices, model_normals=mesh.vertex_normals, mesh=mesh,
            scorer=ScorePredictor(), refiner=PoseRefinePredictor(),
            glctx=dr.RasterizeCudaContext(), debug=0, debug_dir=str(scratch),
        )

        self.verifier = None
        recovery = config.get("recovery", {})
        if recovery.get("enabled", False):
            from .mask_verification import MaskVerifier

            self.verifier = MaskVerifier(recovery, sam2_checkpoint)

    def _register(self, obs, mask):
        """Register globally without an old pose prior or a centroid-only fallback."""
        self.estimator.pose_last = None
        pose = self.estimator.register(
            K=obs.intrinsics, rgb=obs.rgb, depth=depth_image(obs),
            ob_mask=mask, iteration=self.register_steps,
        )
        return pose if self.estimator.pose_last is not None else None

    def initialize(self, observation, target):
        """Register the selected mesh and seed a separate video mask stream once."""
        mask = seed_mask(observation, target)
        if self.verifier is not None and np.count_nonzero(mask) < self.verifier.min_pixels:
            raise RuntimeError("Insufficient valid depth in the initial selection.")
        pose = self._register(observation, mask)
        if pose is None:
            raise RuntimeError("FoundationPose could not register the target with valid depth.")
        if self.verifier is not None:
            if self.verifier.overlap(self.estimator, observation, mask) < self.verifier.min_iou:
                raise RuntimeError("Initial CAD projection disagrees with the selected mask.")
            self.verifier.initialize(observation.rgb, mask)
        self.begin(observation)
        return self.pose(observation, pose)

    def _refine(self, obs):
        """Refine the last pose with the upstream single-frame update."""
        return self.estimator.track_one(
            K=obs.intrinsics, rgb=obs.rgb, depth=depth_image(obs),
            iteration=self.track_steps,
        )

    def update(self, observation):
        """Withhold mismatches immediately and re-register after persistent loss.

        Registration uses the current RGB-D frame and independently tracked mask.
        The mesh frame and original grasp reference survive a successful recovery.
        """
        self.advance(observation)
        verifier = self.verifier
        if verifier is None:
            self.last_status = TrackingStatus("tracking")
            return self.pose(observation, self._refine(observation))

        stamp = observation.stamp_ns
        mask = verifier.observe(observation.rgb)
        pixels = int(mask.sum())
        valid = mask & observation.valid_depth_mask
        visible = np.count_nonzero(valid) >= verifier.min_pixels
        previous = self.last_status.state
        overlap = None
        if previous != "lost" and visible:
            pose = self._refine(observation)
            overlap = verifier.overlap(self.estimator, observation, mask)
        matches = overlap is not None and overlap >= verifier.min_iou
        lost = verifier.lost(stamp, matches)
        if matches:
            state = "recovered" if previous == "suspect" else "tracking"
            self.last_status = TrackingStatus(state, overlap, pixels)
            return self.pose(observation, pose)

        self.last_status = TrackingStatus("lost" if lost else "suspect", overlap, pixels)
        if not lost or not visible or stamp < verifier.retry_after:
            return None

        verifier.retry_after = stamp + verifier.retry_ns
        pose = self._register(observation, valid)
        score = None if pose is None else verifier.overlap(self.estimator, observation, mask)
        accepted = score is not None and score >= verifier.min_iou
        self.last_status = TrackingStatus(
            "recovered" if accepted else "lost", overlap, pixels,
            registration_attempted=True, registration_iou=score,
        )
        if not accepted:
            return None
        verifier.mismatch_start = None
        return self.pose(observation, pose)
