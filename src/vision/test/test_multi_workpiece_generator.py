from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.gazebo_client import require_dataset_entity_name
from vision.mcb_synthetic.types import ProjectionResult
from vision.mcb_synthetic.types import quaternion_matrix
from vision.multi_workpiece_synthetic.generator_node import (
    PoseAdmissionError, sample_scene_pose, serialize_single_target_label, validate_pilot_profile,
    validate_single_target_projection)
from vision.multi_workpiece_synthetic.planning import build_pilot30_plans
from vision.multi_workpiece_synthetic.ros_generator import (
    execute_pose_attempts, wait_for_stable_absence)
from vision.workpiece_profile import load_workpiece_catalog

VISION=Path(__file__).parents[1]; CATALOG=load_workpiece_catalog(VISION/"config/workpiece_catalog.yaml")


def projection(inside=True,area=500):
    return ProjectionResult(((0,0,1),)*8,((1,1),)*8,((1,1),(2,1),(2,2)),((100,100),(200,100),(200,200),(100,200)),((.1,.1),(.2,.1),(.2,.2),(.1,.2)),(150,150),100,100,0,inside,area,1)


def test_labels_use_profile_class_and_are_exactly_one_line():
    for workpiece_id,class_id in (("chint_nxb63_2p",0),("chint_cjx2",1),("chint_sak25",2)):
        label=serialize_single_target_label(CATALOG.get(workpiece_id),projection())
        assert len(label.splitlines())==1 and int(label.split()[0])==class_id


def test_surrogate_and_invalid_model_are_rejected():
    with pytest.raises(ValueError,match="PILOT_PROFILE_INCOMPATIBLE"):
        validate_pilot_profile(CATALOG.get("dg_mcb_2p_dataset_static"))


def test_scene_pose_is_deterministic_bounded_and_has_small_variation():
    plan=build_pilot30_plans(7,CATALOG)[0]
    geometry=type("G",(),{"local_corners_8":((-0.04,-0.04,0),(0.04,-0.04,0),(0.04,0.04,0),(-0.04,0.04,0),(-0.04,-0.04,.08),(0.04,-0.04,.08),(0.04,0.04,.08),(-0.04,0.04,.08))})()
    first=sample_scene_pose(plan,geometry,-1.11053,-.83199,.08,.12,.741,.001)
    assert first==sample_scene_pose(plan,geometry,-1.11053,-.83199,.08,.12,.741,.001)
    assert abs(first.position_world[0]+1.11053)<=.08 and abs(first.position_world[1]+.83199)<=.12
    assert max(abs(first.roll_rad),abs(first.pitch_rad))<=.105
    matrix=quaternion_matrix(first.quaternion_world)
    lowest_world_z=min(
        first.position_world[2]+sum(
            row*corner[column] for column,row in enumerate(matrix[2]))
        for corner in geometry.local_corners_8
    )
    assert lowest_world_z == pytest.approx(.742)


def test_retry_pose_varies_deterministically_without_leaving_bounds():
    plan=build_pilot30_plans(7,CATALOG)[0]
    geometry=type("G",(),{"local_corners_8":((-0.04,-0.04,0),(0.04,-0.04,0),(0.04,0.04,0),(-0.04,0.04,0),(-0.04,-0.04,.08),(0.04,-0.04,.08),(0.04,0.04,.08),(-0.04,0.04,.08))})()
    retry=sample_scene_pose(plan,geometry,-1.11053,-.83199,.08,.12,.741,.001,attempt_index=1)
    assert retry==sample_scene_pose(plan,geometry,-1.11053,-.83199,.08,.12,.741,.001,attempt_index=1)
    assert retry!=sample_scene_pose(plan,geometry,-1.11053,-.83199,.08,.12,.741,.001)
    assert abs(retry.position_world[0]+1.11053)<=.08
    assert abs(retry.position_world[1]+.83199)<=.12
    retry_seed_plan=replace(plan,scene_seed=plan.scene_seed+1000003)
    assert retry==sample_scene_pose(
        retry_seed_plan,geometry,-1.11053,-.83199,.08,.12,.741,.001)


def test_pose_retry_count_attempt_numbers_and_cleanup_are_exact():
    attempts=[]; cleanups=[]; preparations=[]
    def operation(attempt):
        attempts.append(attempt)
        raise PoseAdmissionError("TARGET_PROJECTION_TOO_SMALL")
    with pytest.raises(RuntimeError,match="MAXIMUM_SAMPLE_RETRIES_EXCEEDED"):
        execute_pose_attempts(
            3,operation,lambda:cleanups.append(True),
            before_retry=lambda:preparations.append(True))
    assert attempts==[0,1,2]
    assert len(cleanups)==3
    assert len(preparations)==2


def test_pose_retry_stops_after_success_and_fatal_errors_are_not_retried():
    attempts=[]; cleanups=[]
    def succeeds(attempt):
        attempts.append(attempt)
        if attempt==0:
            raise PoseAdmissionError("TARGET_OUT_OF_VIEW")
        return "accepted"
    assert execute_pose_attempts(3,succeeds,lambda:cleanups.append(True))=="accepted"
    assert attempts==[0,1] and len(cleanups)==2
    attempts.clear(); cleanups.clear()
    def fatal(attempt):
        attempts.append(attempt)
        raise RuntimeError("SCENE_INCOMPLETE")
    with pytest.raises(RuntimeError,match="SCENE_INCOMPLETE"):
        execute_pose_attempts(10,fatal,lambda:cleanups.append(True))
    assert attempts==[0] and len(cleanups)==1


def test_retry_waits_for_consecutive_absent_entity_states():
    states=iter((False,False,True,False,False,False))
    pauses=[]
    assert wait_for_stable_absence(
        lambda:type("R",(),{"success":next(states)})(),
        required_confirmations=3,maximum_checks=10,
        pause=lambda:pauses.append(True))
    assert len(pauses)==5
    with pytest.raises(RuntimeError,match="ENTITY_ABSENCE_STABILITY_TIMEOUT"):
        wait_for_stable_absence(
            lambda:type("R",(),{"success":True})(),
            required_confirmations=2,maximum_checks=3,pause=lambda:None)


def test_wrong_gazebo_binding_is_rejected():
    profile=CATALOG.get("chint_nxb63_2p")
    wrong=replace(profile,gazebo=replace(profile.gazebo,model="dg_real_chint_cjx2"))
    with pytest.raises(ValueError,match="PILOT_PROFILE_INCOMPATIBLE"):
        validate_pilot_profile(wrong)


def test_projection_gate_fails_closed_out_of_view_or_too_small():
    with pytest.raises(ValueError,match="TARGET_OUT_OF_VIEW"): validate_single_target_projection(projection(False),400)
    with pytest.raises(ValueError,match="TARGET_PROJECTION_TOO_SMALL"): validate_single_target_projection(projection(True,399),400)
    assert validate_single_target_projection(projection(),400).fully_inside_image


def test_existing_gazebo_safety_boundary_still_refuses_non_dataset_entity():
    with pytest.raises(ValueError,match="refusing non-dataset"): require_dataset_entity_name("dg_real_chint_cjx2")


def test_ros_orchestration_factory_is_importable_without_initializing_ros():
    from vision.multi_workpiece_synthetic.ros_generator import (
        create_multi_workpiece_generator_node_class)
    assert callable(create_multi_workpiece_generator_node_class)
