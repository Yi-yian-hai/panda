from collections import Counter
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.multi_workpiece_synthetic.planning import (
    build_pilot30_plans, pilot_plan_for_index)
from vision.workpiece_profile import WorkpieceCatalog, WorkpieceProfile, load_workpiece_catalog

CATALOG_PATH = Path(__file__).parents[1] / "config/workpiece_catalog.yaml"


def catalog():
    return load_workpiece_catalog(CATALOG_PATH)


def test_same_seed_rebuilds_identical_complete_plan():
    first = build_pilot30_plans(20260807, catalog())
    assert first == build_pilot30_plans(20260807, catalog())
    assert len(first) == 30
    assert len({p.sample_id for p in first}) == 30
    assert tuple(p.sample_id for p in first) == tuple(f"mwv1_{i:06d}" for i in range(30))


def test_fixed_class_and_split_quotas_are_exact():
    plans = build_pilot30_plans(20260807, catalog())
    assert Counter(p.class_name for p in plans) == {"mcb":10,"contactor":10,"terminal":10}
    assert Counter(p.split for p in plans) == {"train":24,"val":3,"test":3}
    assert Counter((p.class_name,p.split) for p in plans) == {
        (name, split): count for name in ("mcb","contactor","terminal")
        for split, count in (("train",8),("val",1),("test",1))}


def test_profile_bindings_and_seeds_are_explicit():
    expected = {"chint_nxb63_2p":(0,"mcb","dg_real_chint_nxb63_2p"),
                "chint_cjx2":(1,"contactor","dg_real_chint_cjx2"),
                "chint_sak25":(2,"terminal","dg_real_chint_sak25")}
    for plan in build_pilot30_plans(7, catalog()):
        profile = catalog().get(plan.workpiece_id)
        assert (plan.class_id,plan.class_name,profile.gazebo.model) == expected[plan.workpiece_id]
        assert profile.profile_role == "physical_product"
        assert all(isinstance(v,int) for v in (plan.plan_seed,plan.scene_seed,plan.augmentation_seed))


def test_surrogate_or_wrong_model_binding_fails_closed():
    base = catalog()
    with pytest.raises(ValueError, match="PILOT_PROFILE_INCOMPATIBLE"):
        build_pilot30_plans(7, WorkpieceCatalog((base.get("dg_mcb_2p_dataset_static"), base.get("chint_cjx2"), base.get("chint_sak25"))))
    profile = base.get("chint_nxb63_2p")
    data = {name:getattr(profile,name) for name in ()}
    raw = {
      "class_id":0,"class_name":"mcb","family":"mcb","manufacturer":"chint","model_variant":"nxb63_2p",
      "profile_role":"physical_product","spec_resolver_eligible":True,
      "gazebo":{"package":"conveyor_belt_sim","model":"wrong","sdf":"models/wrong/model.sdf","collision":None},
      "geometry":{"raw_cad_bbox_m":{"x":.081,"y":.0749568621,"z":.0358000082},
      "semantic_dimensions_m":{"length":.0749568621,"width":.0358000082,"height":.081},
      "semantic_axis_mapping":{"length":"y","width":"z","height":"x"},"manufacturer_nominal_dimensions_m":None},
      "specification":{},"pose_modes":{},"grasp":{},"provenance":{}}
    wrong = WorkpieceProfile.from_mapping("chint_nxb63_2p", raw)
    with pytest.raises(ValueError, match="PILOT_PROFILE_INCOMPATIBLE"):
        build_pilot30_plans(7, WorkpieceCatalog((wrong,base.get("chint_cjx2"),base.get("chint_sak25"))))


def test_plan_lookup_rejects_negative_index():
    with pytest.raises(IndexError):
        pilot_plan_for_index(build_pilot30_plans(7,catalog()), -1)
