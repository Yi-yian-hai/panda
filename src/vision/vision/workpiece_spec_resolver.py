"""Deterministic geometry matching for eligible physical products only."""

from dataclasses import dataclass
import math
from typing import Mapping

from .workpiece_measurement import MeasurementResult
from .workpiece_profile import WorkpieceCatalog


@dataclass(frozen=True)
class ResolverConfig:
    absolute_tolerance_m: Mapping[str, float]
    relative_tolerance: Mapping[str, float]
    ambiguity_margin: float = 0.05

    def __post_init__(self):
        if not math.isfinite(self.ambiguity_margin) or self.ambiguity_margin < 0:
            raise ValueError("INVALID_AMBIGUITY_MARGIN")
        for name in ("length", "width"):
            if name not in self.absolute_tolerance_m or name not in self.relative_tolerance:
                raise ValueError(f"TOLERANCE_FIELD_REQUIRED: {name}")
            absolute = float(self.absolute_tolerance_m[name]); relative = float(self.relative_tolerance[name])
            if not math.isfinite(absolute) or not math.isfinite(relative) or absolute < 0 or relative < 0 or (absolute == 0 and relative == 0):
                raise ValueError("INVALID_DIMENSION_TOLERANCE")


@dataclass(frozen=True)
class CandidateMatch:
    workpiece_id: str
    geometry_error: float
    confidence: float
    dimension_errors: Mapping[str, float]


@dataclass(frozen=True)
class SpecResolutionResult:
    status: str
    candidate: str | None
    confidence: float | None
    geometry_error: float | None
    compared_dimensions: tuple[str, ...]
    ambiguous_candidates: tuple[CandidateMatch, ...]
    reason: str


def _none(reason, compared=()):
    return SpecResolutionResult("no_match", None, None, None, tuple(compared), (), reason)


def resolve_workpiece_spec(*, class_id: int, measurement: MeasurementResult,
                           catalog: WorkpieceCatalog, config: ResolverConfig,
                           class_name: str | None = None,
                           family: str | None = None):
    if not measurement.valid:
        return _none("INVALID_MEASUREMENT")
    measured = {"length": measurement.long_side_m, "width": measurement.short_side_m}
    if not all(v is not None and math.isfinite(v) and v > 0 for v in measured.values()):
        return _none("INVALID_MEASUREMENT")
    candidates = tuple(p for p in catalog.spec_resolver_candidates(class_id, class_name, family)
                       if p.profile_role == "physical_product" and p.spec_resolver_eligible)
    if not candidates:
        return _none("NO_ELIGIBLE_CANDIDATES")
    matches = []
    for profile in candidates:
        errors = {}; passes = True
        semantic = profile.geometry.semantic_dimensions_m
        for name in ("length", "width"):
            nominal = getattr(semantic, name)
            allowed = max(float(config.absolute_tolerance_m[name]),
                          float(config.relative_tolerance[name]) * nominal)
            normalized = abs(measured[name] - nominal) / allowed
            errors[name] = normalized
            passes = passes and normalized <= 1.0 + 1e-12
        if passes:
            geometry_error = math.sqrt(sum(v*v for v in errors.values()) / len(errors))
            matches.append(CandidateMatch(profile.workpiece_id, geometry_error,
                                           max(0.0, min(1.0, 1.0-geometry_error)), errors))
    if not matches:
        return _none("NO_GEOMETRY_MATCH", ("length", "width"))
    matches.sort(key=lambda item: (item.geometry_error, item.workpiece_id))
    if len(matches) > 1 and abs(matches[0].confidence - matches[1].confidence) <= config.ambiguity_margin:
        return SpecResolutionResult("ambiguous", None, None, None, ("length", "width"),
                                    tuple(matches), "AMBIGUOUS_GEOMETRY_MATCH")
    best = matches[0]
    return SpecResolutionResult("match", best.workpiece_id, best.confidence,
                                best.geometry_error, ("length", "width"), (),
                                "UNIQUE_GEOMETRY_MATCH")
