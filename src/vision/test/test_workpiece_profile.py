import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.workpiece_profile import (
    AxisDimensions,
    SemanticAxisMapping,
    SemanticDimensions,
    WorkpieceCatalog,
    WorkpieceProfile,
)


CATALOG_PATH = Path(__file__).parents[1] / "config" / "workpiece_catalog.yaml"


def valid_profile_data(**updates):
    data = {
        "class_id": 0,
        "class_name": "mcb",
        "family": "mcb",
        "manufacturer": None,
        "model_variant": "fixture",
        "profile_role": "simulation_surrogate",
        "spec_resolver_eligible": False,
        "gazebo": {"package": "pkg", "model": "fixture", "sdf": "model.sdf", "collision": "body"},
        "geometry": {
            "raw_cad_bbox_m": None,
            "semantic_dimensions_m": {"length": 0.07, "width": 0.036, "height": 0.082},
            "semantic_axis_mapping": {"length": "y", "width": "x", "height": "z"},
            "manufacturer_nominal_dimensions_m": None,
        },
        "specification": {}, "pose_modes": {}, "grasp": {}, "provenance": {},
    }
    data.update(updates)
    return data


def make_profile(workpiece_id="fixture", **updates):
    return WorkpieceProfile.from_mapping(workpiece_id, valid_profile_data(**updates))


def chint_data():
    return valid_profile_data(
        manufacturer="chint", model_variant="nxb63_2p", profile_role="physical_product",
        spec_resolver_eligible=True,
        geometry={
            "raw_cad_bbox_m": {"x": 0.081, "y": 0.0749568621, "z": 0.0358000082},
            "semantic_dimensions_m": {"length": 0.0749568621, "width": 0.0358000082, "height": 0.081},
            "semantic_axis_mapping": {"length": "y", "width": "z", "height": "x"},
            "manufacturer_nominal_dimensions_m": None,
        },
    )


def test_valid_simulation_surrogate_is_not_resolver_eligible():
    assert make_profile().spec_resolver_eligible is False


def test_valid_physical_product_can_be_resolver_eligible():
    assert WorkpieceProfile.from_mapping("chint", chint_data()).spec_resolver_eligible is True


def test_surrogate_cannot_be_resolver_eligible():
    with pytest.raises(ValueError, match="SURROGATE_RESOLVER_ELIGIBILITY_FORBIDDEN"):
        make_profile(spec_resolver_eligible=True)


def test_missing_class_id_is_rejected():
    data = valid_profile_data(); del data["class_id"]
    with pytest.raises(ValueError, match="PROFILE_FIELD_REQUIRED: class_id"):
        WorkpieceProfile.from_mapping("candidate", data)


@pytest.mark.parametrize("value", [0.0, -0.01, math.nan, math.inf])
def test_nonpositive_or_nonfinite_semantic_dimension_is_rejected(value):
    data = valid_profile_data(); data["geometry"]["semantic_dimensions_m"]["length"] = value
    with pytest.raises(ValueError, match="INVALID_SEMANTIC_DIMENSION"):
        WorkpieceProfile.from_mapping("candidate", data)


def test_raw_cad_axis_mapping_must_match_semantic_dimensions():
    data = chint_data()
    data["geometry"]["semantic_axis_mapping"].update(length="x", height="y")
    with pytest.raises(ValueError, match="SEMANTIC_AXIS_VALUE_MISMATCH"):
        WorkpieceProfile.from_mapping("chint", data)


def test_raw_cad_axis_mapping_cannot_reuse_axis():
    data = chint_data(); data["geometry"]["semantic_axis_mapping"]["width"] = "y"
    with pytest.raises(ValueError, match="SEMANTIC_AXIS_MAPPING_NOT_BIJECTIVE"):
        WorkpieceProfile.from_mapping("chint", data)


def test_manufacturer_nominal_null_is_preserved():
    profile = WorkpieceProfile.from_mapping("chint", chint_data())
    assert profile.geometry.manufacturer_nominal_dimensions_m is None


def test_duplicate_workpiece_id_is_rejected():
    with pytest.raises(ValueError, match="DUPLICATE_WORKPIECE_ID"):
        WorkpieceCatalog((make_profile("duplicate"), make_profile("duplicate")))


def test_class_mapping_conflicts_are_rejected():
    with pytest.raises(ValueError, match="CLASS_MAPPING_CONFLICT"):
        WorkpieceCatalog((make_profile("a"), make_profile("b", class_name="relay", family="relay")))
    with pytest.raises(ValueError, match="CLASS_MAPPING_CONFLICT"):
        WorkpieceCatalog((make_profile("a"), make_profile("b", class_id=3)))


def test_unknown_catalog_id_is_explicit():
    with pytest.raises(KeyError, match="UNKNOWN_WORKPIECE_ID"):
        WorkpieceCatalog((make_profile(),)).get("missing")
