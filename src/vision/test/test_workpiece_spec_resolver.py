from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.workpiece_measurement import MeasurementResult
from vision.workpiece_profile import WorkpieceCatalog, WorkpieceProfile, load_workpiece_catalog
from vision.workpiece_spec_resolver import ResolverConfig, resolve_workpiece_spec

CATALOG = Path(__file__).parents[1] / "config" / "workpiece_catalog.yaml"


def measurement(long=0.075, short=0.036, valid=True):
    return MeasurementResult(valid, None if valid else "bad", 1, 1, 100, 100, 100,
        1.0 if valid else None, 1.0 if valid else None, long if valid else None,
        short if valid else None, None, "rgbd_planar_estimate", "camera")


def config(abs_m=0.006, relative=0.05, ambiguity=0.05):
    return ResolverConfig({"length": abs_m, "width": abs_m},
                          {"length": relative, "width": relative}, ambiguity)


def test_unique_geometry_match_returns_physical_product():
    result = resolve_workpiece_spec(class_id=0, class_name="mcb", family="mcb",
        measurement=measurement(), catalog=load_workpiece_catalog(CATALOG), config=config())
    assert result.status == "match" and result.candidate == "chint_nxb63_2p"
    assert result.compared_dimensions == ("length", "width")


def test_outside_tolerance_returns_no_match():
    result = resolve_workpiece_spec(class_id=0, measurement=measurement(.15,.10),
        catalog=load_workpiece_catalog(CATALOG), config=config(.002,.01))
    assert result.status == "no_match" and result.reason == "NO_GEOMETRY_MATCH"


def test_surrogate_is_never_a_candidate_and_class_mismatch_has_none():
    catalog = load_workpiece_catalog(CATALOG)
    result = resolve_workpiece_spec(class_id=0, measurement=measurement(.070,.036), catalog=catalog, config=config(.01,.2))
    assert result.candidate != "dg_mcb_2p_dataset_static"
    assert "dg_mcb_2p_dataset_static" not in {c.workpiece_id for c in result.ambiguous_candidates}
    surrogate_only = WorkpieceCatalog((catalog.get("dg_mcb_2p_dataset_static"),))
    assert resolve_workpiece_spec(class_id=0, measurement=measurement(), catalog=surrogate_only, config=config()).reason == "NO_ELIGIBLE_CANDIDATES"
    assert resolve_workpiece_spec(class_id=3, measurement=measurement(), catalog=catalog, config=config()).reason == "NO_ELIGIBLE_CANDIDATES"


def physical(workpiece_id, length):
    data = {
      "class_id": 0, "class_name": "mcb", "family": "mcb", "manufacturer": "x",
      "model_variant": workpiece_id, "profile_role": "physical_product", "spec_resolver_eligible": True,
      "gazebo": {"package":"p","model":workpiece_id,"sdf":"m.sdf","collision":None},
      "geometry": {"raw_cad_bbox_m":None, "semantic_dimensions_m":{"length":length,"width":.036,"height":.08},
                   "semantic_axis_mapping":{"length":"x","width":"y","height":"z"},
                   "manufacturer_nominal_dimensions_m":None},
      "specification":{},"pose_modes":{},"grasp":{},"provenance":{}}
    return WorkpieceProfile.from_mapping(workpiece_id, data)


def test_nearby_products_return_ambiguous():
    catalog = WorkpieceCatalog((physical("candidate_a", .075), physical("candidate_b", .0752)))
    result = resolve_workpiece_spec(class_id=0, measurement=measurement(.0751,.036), catalog=catalog, config=config(.005,0,.05))
    assert result.status == "ambiguous" and result.candidate is None
    assert tuple(c.workpiece_id for c in result.ambiguous_candidates) == ("candidate_a","candidate_b")


@pytest.mark.parametrize(("measured", "status"), [(0.080,"match"),(0.0800001,"no_match")])
def test_tolerance_boundary_is_inclusive(measured, status):
    catalog = WorkpieceCatalog((physical("candidate", .075),))
    result = resolve_workpiece_spec(class_id=0, measurement=measurement(measured,.036), catalog=catalog, config=config(.005,0))
    assert result.status == status


def test_invalid_measurement_fails_closed():
    result = resolve_workpiece_spec(class_id=0, measurement=measurement(valid=False), catalog=load_workpiece_catalog(CATALOG), config=config())
    assert result.status == "no_match" and result.reason == "INVALID_MEASUREMENT"
