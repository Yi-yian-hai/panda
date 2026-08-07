from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.multi_workpiece_synthetic.representation_geometry import (
    load_visual_representation_geometry, representation_metadata)
from vision.workpiece_profile import WorkpieceProfile, load_workpiece_catalog

VISION = Path(__file__).parents[1]
MODELS = VISION.parents[0] / "conveyor_belt_sim/models"
CATALOG = load_workpiece_catalog(VISION / "config/workpiece_catalog.yaml")


@pytest.mark.parametrize(("workpiece_id","size"), [
    ("chint_nxb63_2p",(.081,.0749568621,.0358000082)),
    ("chint_cjx2",(.045,.075,.0805)),
    ("chint_sak25",(.04106,.0065,.040))])
def test_real_visual_geometry_matches_raw_stl_aabb_and_bottom(workpiece_id,size):
    profile = CATALOG.get(workpiece_id)
    geometry = load_visual_representation_geometry(profile, MODELS)
    assert geometry.size_m == pytest.approx(size, abs=2e-7)
    assert geometry.model_origin_to_bottom_m == pytest.approx(0.0, abs=2e-7)
    metadata = representation_metadata(profile, geometry)
    assert metadata["gazebo_model"] == profile.gazebo.model
    assert metadata["mesh_scale"] == [0.001,0.001,0.001]
    assert metadata["geometry_source"] == "stl_vertex_aabb"


def test_missing_model_fails_closed(tmp_path):
    with pytest.raises(ValueError, match="REPRESENTATION_SDF_MISSING"):
        load_visual_representation_geometry(CATALOG.get("chint_nxb63_2p"), tmp_path)


def test_wrong_profile_model_fails_closed():
    profile = CATALOG.get("chint_nxb63_2p")
    raw = {
      "class_id":0,"class_name":"mcb","family":"mcb","manufacturer":"chint","model_variant":"nxb63_2p",
      "profile_role":"physical_product","spec_resolver_eligible":True,
      "gazebo":{"package":"conveyor_belt_sim","model":"dg_real_chint_cjx2","sdf":"models/dg_real_chint_cjx2/model.sdf","collision":None},
      "geometry":{"raw_cad_bbox_m":{"x":.081,"y":.0749568621,"z":.0358000082},
      "semantic_dimensions_m":{"length":.0749568621,"width":.0358000082,"height":.081},
      "semantic_axis_mapping":{"length":"y","width":"z","height":"x"},"manufacturer_nominal_dimensions_m":None},
      "specification":{},"pose_modes":{},"grasp":{},"provenance":{"geometry_source":"stl_vertex_aabb"}}
    wrong = WorkpieceProfile.from_mapping(profile.workpiece_id,raw)
    with pytest.raises(ValueError, match="REPRESENTATION_GEOMETRY_MISMATCH"):
        load_visual_representation_geometry(wrong, MODELS)


def test_malformed_or_rotated_visual_fails_closed(tmp_path):
    model = tmp_path / "dg_real_chint_nxb63_2p"; (model/"meshes").mkdir(parents=True)
    (model/"meshes/model.stl").write_text("solid bad\nendsolid bad\n")
    (model/"model.sdf").write_text('''<sdf version="1.7"><model name="dg_real_chint_nxb63_2p"><link name="body"><visual name="v"><pose>0 0 0 0.1 0 0</pose><geometry><mesh><uri>model://dg_real_chint_nxb63_2p/meshes/model.stl</uri><scale>0.001 0.001 0.001</scale></mesh></geometry></visual></link></model></sdf>''')
    with pytest.raises(ValueError, match="REPRESENTATION_VISUAL_ROTATION_UNSUPPORTED"):
        load_visual_representation_geometry(CATALOG.get("chint_nxb63_2p"),tmp_path)
