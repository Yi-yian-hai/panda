"""Validated, robot-neutral workpiece identities and geometry."""

from dataclasses import dataclass
import math
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import yaml


def _required(value, names):
    for name in names:
        if name not in value:
            raise ValueError(f"PROFILE_FIELD_REQUIRED: {name}")


def _positive(value, reason):
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(reason)
    return number


@dataclass(frozen=True)
class AxisDimensions:
    x: float
    y: float
    z: float

    @classmethod
    def from_mapping(cls, value):
        _required(value, ("x", "y", "z"))
        return cls(*(_positive(value[k], "INVALID_RAW_CAD_DIMENSION") for k in ("x", "y", "z")))


@dataclass(frozen=True)
class SemanticDimensions:
    length: float
    width: float
    height: float

    @classmethod
    def from_mapping(cls, value):
        _required(value, ("length", "width", "height"))
        return cls(*(_positive(value[k], "INVALID_SEMANTIC_DIMENSION") for k in ("length", "width", "height")))


@dataclass(frozen=True)
class SemanticAxisMapping:
    length: str
    width: str
    height: str

    @classmethod
    def from_mapping(cls, value):
        _required(value, ("length", "width", "height"))
        result = cls(*(str(value[k]) for k in ("length", "width", "height")))
        if set((result.length, result.width, result.height)) != {"x", "y", "z"}:
            raise ValueError("SEMANTIC_AXIS_MAPPING_NOT_BIJECTIVE")
        return result


@dataclass(frozen=True)
class WorkpieceGeometry:
    raw_cad_bbox_m: AxisDimensions | None
    semantic_dimensions_m: SemanticDimensions
    semantic_axis_mapping: SemanticAxisMapping
    manufacturer_nominal_dimensions_m: SemanticDimensions | None


@dataclass(frozen=True)
class GazeboModelReference:
    package: str
    model: str
    sdf: str
    collision: str | None


@dataclass(frozen=True)
class WorkpieceProfile:
    workpiece_id: str
    class_id: int
    class_name: str
    family: str
    manufacturer: str | None
    model_variant: str
    profile_role: str
    spec_resolver_eligible: bool
    gazebo: GazeboModelReference
    geometry: WorkpieceGeometry
    specification: Mapping[str, object]
    pose_modes: Mapping[str, object]
    grasp: Mapping[str, object]
    provenance: Mapping[str, object]

    @classmethod
    def from_mapping(cls, workpiece_id: str, value: Mapping[str, object]):
        fields = ("class_id", "class_name", "family", "manufacturer", "model_variant",
                  "profile_role", "spec_resolver_eligible", "gazebo", "geometry",
                  "specification", "pose_modes", "grasp", "provenance")
        _required(value, fields)
        role = str(value["profile_role"])
        eligible = bool(value["spec_resolver_eligible"])
        if role not in ("simulation_surrogate", "physical_product"):
            raise ValueError("INVALID_PROFILE_ROLE")
        if eligible and role != "physical_product":
            raise ValueError("SURROGATE_RESOLVER_ELIGIBILITY_FORBIDDEN")
        geometry_value = value["geometry"]
        _required(geometry_value, ("raw_cad_bbox_m", "semantic_dimensions_m",
                                   "semantic_axis_mapping", "manufacturer_nominal_dimensions_m"))
        raw = geometry_value["raw_cad_bbox_m"]
        raw = None if raw is None else AxisDimensions.from_mapping(raw)
        semantic = SemanticDimensions.from_mapping(geometry_value["semantic_dimensions_m"])
        axes = SemanticAxisMapping.from_mapping(geometry_value["semantic_axis_mapping"])
        nominal = geometry_value["manufacturer_nominal_dimensions_m"]
        nominal = None if nominal is None else SemanticDimensions.from_mapping(nominal)
        if raw is not None:
            for semantic_name in ("length", "width", "height"):
                expected = getattr(raw, getattr(axes, semantic_name))
                if not math.isclose(getattr(semantic, semantic_name), expected,
                                    rel_tol=1e-9, abs_tol=1e-12):
                    raise ValueError("SEMANTIC_AXIS_VALUE_MISMATCH")
        gazebo = value["gazebo"]
        _required(gazebo, ("package", "model", "sdf", "collision"))
        manufacturer = value["manufacturer"]
        return cls(
            workpiece_id=str(workpiece_id), class_id=int(value["class_id"]),
            class_name=str(value["class_name"]), family=str(value["family"]),
            manufacturer=None if manufacturer is None else str(manufacturer),
            model_variant=str(value["model_variant"]), profile_role=role,
            spec_resolver_eligible=eligible,
            gazebo=GazeboModelReference(str(gazebo["package"]), str(gazebo["model"]),
                                        str(gazebo["sdf"]), gazebo["collision"]),
            geometry=WorkpieceGeometry(raw, semantic, axes, nominal),
            specification=MappingProxyType(dict(value["specification"])),
            pose_modes=MappingProxyType(dict(value["pose_modes"])),
            grasp=MappingProxyType(dict(value["grasp"])),
            provenance=MappingProxyType(dict(value["provenance"])),
        )


@dataclass(frozen=True)
class WorkpieceCatalog:
    profiles: tuple[WorkpieceProfile, ...]

    def __post_init__(self):
        ids = set(); by_id = {}; by_name = {}
        for profile in self.profiles:
            if profile.workpiece_id in ids:
                raise ValueError(f"DUPLICATE_WORKPIECE_ID: {profile.workpiece_id}")
            ids.add(profile.workpiece_id)
            mapping = (profile.class_name, profile.family)
            if profile.class_id in by_id and by_id[profile.class_id] != mapping:
                raise ValueError("CLASS_MAPPING_CONFLICT")
            if profile.class_name in by_name and by_name[profile.class_name] != profile.class_id:
                raise ValueError("CLASS_MAPPING_CONFLICT")
            by_id[profile.class_id] = mapping; by_name[profile.class_name] = profile.class_id

    def get(self, workpiece_id: str):
        for profile in self.profiles:
            if profile.workpiece_id == workpiece_id:
                return profile
        raise KeyError(f"UNKNOWN_WORKPIECE_ID: {workpiece_id}")

    def spec_resolver_candidates(self, class_id, class_name=None, family=None):
        return tuple(p for p in self.profiles if p.class_id == class_id
                     and p.profile_role == "physical_product" and p.spec_resolver_eligible
                     and (class_name is None or p.class_name == class_name)
                     and (family is None or p.family == family))


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise ValueError(f"DUPLICATE_YAML_KEY: {key}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueKeyLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_workpiece_catalog(path: str | Path) -> WorkpieceCatalog:
    with Path(path).open("r", encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueKeyLoader)
    if not isinstance(data, Mapping) or "workpieces" not in data:
        raise ValueError("CATALOG_FIELD_REQUIRED: workpieces")
    workpieces = data["workpieces"]
    if not isinstance(workpieces, Mapping):
        raise ValueError("INVALID_WORKPIECES_MAPPING")
    return WorkpieceCatalog(tuple(
        WorkpieceProfile.from_mapping(workpiece_id, value)
        for workpiece_id, value in workpieces.items()))


def _dimensions_metadata(value):
    if value is None:
        return None
    return {name: getattr(value, name) for name in value.__dataclass_fields__}


def profile_identity_metadata(profile: WorkpieceProfile) -> dict:
    return {
        "workpiece_id": profile.workpiece_id,
        "class_id": profile.class_id,
        "class_name": profile.class_name,
        "family": profile.family,
        "manufacturer": profile.manufacturer,
        "model_variant": profile.model_variant,
        "profile_role": profile.profile_role,
    }


def profile_geometry_metadata(profile: WorkpieceProfile) -> dict:
    geometry = profile.geometry
    return {
        "raw_cad_bbox_m": _dimensions_metadata(geometry.raw_cad_bbox_m),
        "semantic_dimensions_m": _dimensions_metadata(geometry.semantic_dimensions_m),
        "semantic_axis_mapping": _dimensions_metadata(geometry.semantic_axis_mapping),
        "manufacturer_nominal_dimensions_m": _dimensions_metadata(
            geometry.manufacturer_nominal_dimensions_m),
        "provenance": dict(profile.provenance),
    }
