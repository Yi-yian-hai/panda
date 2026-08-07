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
    load_workpiece_catalog,
    profile_geometry_metadata,
    profile_identity_metadata,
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


def test_catalog_yaml_loads_four_phase_one_profiles():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    assert tuple(p.workpiece_id for p in catalog.profiles) == (
        "dg_mcb_2p_dataset_static", "chint_nxb63_2p", "chint_cjx2", "chint_sak25")


def test_duplicate_yaml_workpiece_key_is_rejected(tmp_path):
    path = tmp_path / "duplicate.yaml"
    path.write_text("workpieces:\n  duplicate: {}\n  duplicate: {}\n", encoding="utf-8")
    with pytest.raises(ValueError, match="DUPLICATE_YAML_KEY: duplicate"):
        load_workpiece_catalog(path)


def test_legacy_and_chint_mcb_are_independent_profiles():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    legacy = catalog.get("dg_mcb_2p_dataset_static")
    physical = catalog.get("chint_nxb63_2p")
    assert legacy != physical and legacy.manufacturer is None
    assert (legacy.profile_role, legacy.spec_resolver_eligible) == ("simulation_surrogate", False)
    assert (physical.manufacturer, physical.model_variant) == ("chint", "nxb63_2p")
    assert (physical.profile_role, physical.spec_resolver_eligible) == ("physical_product", True)


def test_phase_one_chint_geometry_and_provenance():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    nxb = catalog.get("chint_nxb63_2p")
    assert nxb.geometry.raw_cad_bbox_m == AxisDimensions(0.081, 0.0749568621, 0.0358000082)
    assert nxb.geometry.semantic_dimensions_m == SemanticDimensions(0.0749568621, 0.0358000082, 0.081)
    assert nxb.geometry.semantic_axis_mapping == SemanticAxisMapping("y", "z", "x")
    for workpiece_id, class_id, class_name, raw, semantic, axes in (
        ("chint_cjx2", 1, "contactor", AxisDimensions(0.045, 0.075, 0.0805),
         SemanticDimensions(0.075, 0.045, 0.0805), SemanticAxisMapping("y", "x", "z")),
        ("chint_sak25", 2, "terminal", AxisDimensions(0.04106, 0.0065, 0.040),
         SemanticDimensions(0.04106, 0.0065, 0.040), SemanticAxisMapping("x", "y", "z")),
    ):
        profile = catalog.get(workpiece_id)
        assert (profile.class_id, profile.class_name) == (class_id, class_name)
        assert profile.geometry.raw_cad_bbox_m == raw
        assert profile.geometry.semantic_dimensions_m == semantic
        assert profile.geometry.semantic_axis_mapping == axes
        assert profile.gazebo.collision is None
    for profile in catalog.profiles[1:]:
        assert profile.geometry.manufacturer_nominal_dimensions_m is None
        assert profile.provenance["geometry_source"] == "stl_vertex_aabb"
        assert profile.provenance["manufacturer_datasheet_verified"] is False


def test_catalog_candidates_exclude_surrogate_by_construction():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    assert tuple(p.workpiece_id for p in catalog.spec_resolver_candidates(0, "mcb", "mcb")) == ("chint_nxb63_2p",)


def test_profile_metadata_preserves_geometry_boundaries():
    profile = load_workpiece_catalog(CATALOG_PATH).get("chint_nxb63_2p")
    assert profile_identity_metadata(profile)["workpiece_id"] == "chint_nxb63_2p"
    geometry = profile_geometry_metadata(profile)
    assert geometry["raw_cad_bbox_m"]["x"] == 0.081
    assert geometry["manufacturer_nominal_dimensions_m"] is None
