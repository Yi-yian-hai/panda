from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.types import ProjectionResult, ScenePose
from vision.multi_workpiece_synthetic.metadata import build_pilot_metadata
from vision.multi_workpiece_synthetic.planning import build_pilot30_plans
from vision.multi_workpiece_synthetic.representation_geometry import load_visual_representation_geometry
from vision.workpiece_profile import load_workpiece_catalog

VISION=Path(__file__).parents[1]; CATALOG=load_workpiece_catalog(VISION/"config/workpiece_catalog.yaml")


def test_metadata_separates_broad_class_product_and_geometry_provenance():
    plan=next(p for p in build_pilot30_plans(7,CATALOG) if p.workpiece_id=="chint_nxb63_2p")
    profile=CATALOG.get(plan.workpiece_id)
    geometry=load_visual_representation_geometry(profile,VISION.parents[0]/"conveyor_belt_sim/models")
    projection=ProjectionResult(((0,0,1),)*8,((1,1),)*8,((1,1),(2,1),(2,2)),((1,1),(2,1),(2,2),(1,2)),((.1,.1),(.2,.1),(.2,.2),(.1,.2)),(1.5,1.5),1,1,0,True,1,1)
    artifacts={"image":"images/train/a.png","depth":"depth/train/a.npy","label":"labels/train/a.txt"}
    metadata=build_pilot_metadata(plan,profile,geometry,ScenePose.from_rpy((1,2,3),0,0,.2),projection,artifacts)
    assert metadata["schema_version"]==2
    assert (metadata["class_id"],metadata["class_name"],metadata["workpiece_id"])==(0,"mcb","chint_nxb63_2p")
    assert metadata["gazebo_model"]=="dg_real_chint_nxb63_2p"
    assert metadata["nominal_geometry"]["manufacturer_nominal_dimensions_m"] is None
    assert metadata["nominal_geometry"]["provenance"]["geometry_source"]=="stl_vertex_aabb"
    assert metadata["artifacts"]==artifacts
    assert metadata["ground_truth_obb"]["class_id"]==0
    assert metadata["plan_seed"]==plan.plan_seed and metadata["scene_seed"]==plan.scene_seed
