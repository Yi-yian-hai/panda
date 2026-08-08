import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "urdf" / "robot2_robot3_moveit.urdf.xacro"
SRDF = ROOT / "srdf" / "robot2_robot3_moveit.srdf.xacro"
KINEMATICS = ROOT / "config" / "robot2_robot3_kinematics.yaml"
CONTROLLERS = ROOT / "config" / "robot2_robot3_moveit_controllers.yaml"
OMPL = ROOT / "config" / "robot2_robot3_ompl_planning.yaml"
LAUNCH = ROOT / "launch" / "robot2_robot3_moveit.launch.py"

def test_joint_moveit_files_exist():
    expected = [URDF, SRDF, KINEMATICS, CONTROLLERS, OMPL, LAUNCH]
    missing = [str(path.relative_to(ROOT)) for path in expected if not path.is_file()]
    assert not missing, f"missing files: {missing}"


def run_xacro(path: Path, *args: str) -> str:
    if not path.is_file():
        pytest.skip(f"{path.name} not created yet")
    result = subprocess.run(
        ["xacro", str(path), *args],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout


def test_planning_urdf_has_no_gazebo_control_plugin():
    xml = run_xacro(URDF, "sim_gazebo:=false")
    assert "libgazebo_ros2_control.so" not in xml


def test_srdf_contains_joint_groups():
    xml = run_xacro(SRDF)
    for group in (
        "left_ur_manipulator",
        "right_ur_manipulator",
        "dual_arm",
        "left_gripper",
        "right_gripper",
    ):
        assert f"name=\"{group}\"" in xml


def test_controller_mapping_contains_runtime_interfaces():
    if not CONTROLLERS.is_file():
        pytest.skip("controller mapping not created yet")
    text = CONTROLLERS.read_text(encoding="utf-8")
    for controller in (
        "/robot2/left_ur5e_arm_controller",
        "/robot2/left_gripper_controller",
        "/robot3/right_ur5e_arm_controller",
        "/robot3/right_gripper_controller",
    ):
        assert controller in text


def test_joint_state_filter_keeps_only_robot2_and_robot3():
    import importlib.util
    script = ROOT / "scripts" / "robot2_robot3_joint_state_filter.py"
    assert script.is_file()
    spec = importlib.util.spec_from_file_location("joint_filter", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    names = ["shoulder_pan_joint", "left_elbow_joint", "right_wrist_3_joint"]
    assert module.keep_indices(names) == [1, 2]
    assert module.select_values([1.0, 2.0, 3.0], [1, 2], 3) == [2.0, 3.0]


def test_robot3_moveit_smoke_contract():
    source = ROOT / "src" / "robot3_moveit_smoke.cpp"
    assert source.is_file()
    text = source.read_text(encoding="utf-8")
    assert "right_ur_manipulator" in text
    assert "setMaxVelocityScalingFactor(0.1)" in text
    assert "ROBOT3_SMOKE_PASS" in text


def test_joint_state_filter_shutdown_is_clean():
    script = ROOT / "scripts" / "robot2_robot3_joint_state_filter.py"
    text = script.read_text(encoding="utf-8")
    assert "except KeyboardInterrupt" in text
    assert "if rclpy.ok()" in text


def test_robot3_pick_mcb_contract():
    pick = ROOT / "src" / "robot3_pick_mcb.cpp"
    follower = ROOT / "scripts" / "robot3_object_follower.py"
    assert pick.is_file()
    assert follower.is_file()
    pick_text = pick.read_text(encoding="utf-8")
    follower_text = follower.read_text(encoding="utf-8")
    assert "right_ur_manipulator" in pick_text
    assert "dg_mcb_outfeed_test" in pick_text
    assert "0.08" in pick_text
    assert "ROBOT3_PICK_PASS" in pick_text
    assert "lock_robot3_mcb" in follower_text
    assert "unlock_robot3_mcb" in follower_text


def test_robot3_object_follower_offsets():
    import importlib.util
    script = ROOT / "scripts" / "robot3_object_follower.py"
    assert script.is_file()
    spec = importlib.util.spec_from_file_location("object_follower", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.compute_offset((1, 2, 3), (4, 6, 9)) == (3, 4, 6)
    assert module.apply_offset((10, 20, 30), (3, 4, 6)) == (13, 24, 36)


def test_robot3_pick_launch_contract():
    launch = (ROOT / "launch" / "robot2_robot3_moveit.launch.py").read_text(encoding="utf-8")
    assert "run_robot3_pick" in launch
    assert "robot3_object_follower.py" in launch
    assert "robot3_pick_mcb" in launch
