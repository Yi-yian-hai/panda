"""Fail-closed geometry loading for audited CAD-backed Gazebo visuals."""

import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from vision.mcb_synthetic.types import ModelGeometry


def _numbers(text, count, reason):
    try:
        values = tuple(float(v) for v in (text or "").split())
    except ValueError as exc:
        raise ValueError(reason) from exc
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(reason)
    return values


def _stl_vertices(path):
    data = path.read_bytes()
    if data.lstrip().startswith(b"solid"):
        vertices = []
        for line in data.decode("utf-8", errors="strict").splitlines():
            words = line.split()
            if words and words[0] == "vertex" and len(words) == 4:
                vertices.append(tuple(float(v) for v in words[1:]))
    else:
        if len(data) < 84:
            vertices = []
        else:
            triangles = struct.unpack_from("<I", data, 80)[0]
            if len(data) != 84 + 50 * triangles:
                raise ValueError("REPRESENTATION_STL_INVALID")
            vertices = []
            for index in range(triangles):
                values = struct.unpack_from("<9f", data, 84 + index * 50 + 12)
                vertices.extend(tuple(values[i:i+3]) for i in range(0, 9, 3))
    if not vertices or not all(math.isfinite(v) for p in vertices for v in p):
        raise ValueError("REPRESENTATION_STL_INVALID")
    return vertices


def load_visual_representation_geometry(profile, model_root):
    model_dir = Path(model_root) / profile.gazebo.model
    sdf_path = model_dir / "model.sdf"
    if not sdf_path.is_file():
        raise ValueError(f"REPRESENTATION_SDF_MISSING: {sdf_path}")
    try:
        root = ET.parse(sdf_path).getroot()
    except ET.ParseError as exc:
        raise ValueError("REPRESENTATION_SDF_INVALID") from exc
    model = root.find("model")
    if model is None or model.get("name") != profile.gazebo.model:
        raise ValueError("REPRESENTATION_MODEL_MISMATCH")
    visuals = model.findall(".//visual")
    mesh_visuals = [v for v in visuals if v.find("./geometry/mesh") is not None]
    if len(mesh_visuals) != 1:
        raise ValueError("REPRESENTATION_VISUAL_COUNT_INVALID")
    visual = mesh_visuals[0]
    pose = _numbers(visual.findtext("pose", "0 0 0 0 0 0"), 6, "REPRESENTATION_VISUAL_POSE_INVALID")
    if any(abs(v) > 1e-12 for v in pose[3:]):
        raise ValueError("REPRESENTATION_VISUAL_ROTATION_UNSUPPORTED")
    mesh = visual.find("./geometry/mesh")
    scale = _numbers(mesh.findtext("scale", "1 1 1"), 3, "REPRESENTATION_SCALE_INVALID")
    if min(scale) <= 0 or not (math.isclose(scale[0], scale[1]) and math.isclose(scale[1], scale[2])):
        raise ValueError("REPRESENTATION_SCALE_INVALID")
    expected_uri = f"model://{profile.gazebo.model}/meshes/model.stl"
    if mesh.findtext("uri") != expected_uri:
        raise ValueError("REPRESENTATION_MESH_URI_INVALID")
    mesh_path = model_dir / "meshes/model.stl"
    if not mesh_path.is_file():
        raise ValueError("REPRESENTATION_MESH_MISSING")
    vertices = _stl_vertices(mesh_path)
    mins = tuple(min(p[i] for p in vertices) * scale[i] + pose[i] for i in range(3))
    maxs = tuple(max(p[i] for p in vertices) * scale[i] + pose[i] for i in range(3))
    size = tuple(maxs[i] - mins[i] for i in range(3))
    raw = profile.geometry.raw_cad_bbox_m
    if raw is None or not all(math.isclose(size[i], (raw.x,raw.y,raw.z)[i], rel_tol=1e-6, abs_tol=2e-7) for i in range(3)):
        raise ValueError("REPRESENTATION_GEOMETRY_MISMATCH")
    center = tuple((mins[i] + maxs[i]) / 2 for i in range(3))
    return ModelGeometry.from_box(center, size)


def representation_metadata(profile, geometry):
    return {
        "gazebo_model": profile.gazebo.model,
        "gazebo_sdf": profile.gazebo.sdf,
        "mesh_uri": f"model://{profile.gazebo.model}/meshes/model.stl",
        "mesh_scale": [0.001, 0.001, 0.001],
        "geometry_source": profile.provenance.get("geometry_source"),
        "local_bbox_center_m": list(geometry.local_bbox_center_m),
        "size_xyz_m": list(geometry.size_m),
    }
