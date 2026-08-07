import os
from pathlib import Path
import subprocess


VISION = Path(__file__).parents[1]
RUNNER = VISION / "scripts/run_multi_workpiece_vision_pilot30.sh"


def test_runner_dry_fixture_calls_exact_indices_then_checker_and_sheet(tmp_path):
    log = tmp_path / "commands.log"
    pointer = tmp_path / "root.txt"
    environment = {
        **os.environ,
        "MWV1_WORKTREE": str(VISION.parents[1]),
        "MWV1_OUTPUT_BASE": str(tmp_path / "datasets"),
        "MWV1_ROOT_POINTER": str(pointer),
        "MWV1_TIMESTAMP": "20260807T120000Z",
        "MWV1_DRY_RUN": "1",
        "MWV1_SKIP_ENV_SETUP": "1",
        "MWV1_COMMAND_LOG": str(log),
    }
    result = subprocess.run(
        ["bash", str(RUNNER)], env=environment,
        text=True, capture_output=True, check=False)
    assert result.returncode == 0, result.stderr + result.stdout
    lines = log.read_text().splitlines()
    generator = [line for line in lines if line.startswith("generator ")]
    assert len(generator) == 30
    assert [int(line.split()[1]) for line in generator] == list(range(30))
    assert all("mcb_v3_datasets" not in line for line in lines)
    assert lines[-2].startswith("checker ")
    assert lines[-1].startswith("contact_sheet ")
    root = Path(pointer.read_text().strip())
    assert root.parent == (tmp_path / "datasets").resolve()
    assert root.name == "multi_workpiece_vision_pilot30_20260807T120000Z"


def test_runner_has_no_sample_count_override_and_requires_models():
    text = RUNNER.read_text()
    assert "num_samples:=1" in text
    assert 'for index in $(seq 0 29)' in text
    assert "SAMPLE_COUNT" not in text
    assert "/root/ros2_ws/multi_workpiece_datasets" in text
    assert "/tmp/multi_workpiece_vision_pilot30_root.txt" in text
    for model in (
        "dg_real_chint_nxb63_2p",
        "dg_real_chint_cjx2",
        "dg_real_chint_sak25",
    ):
        assert model in text
    assert "ros2 service list" in text
    assert "ros2 topic list" in text
    assert "multi_workpiece_synthetic_generate" in text
    assert text.rfind("check_multi_workpiece_vision_pilot30.py") < text.rfind(
        "make_multi_workpiece_contact_sheet.py")


def test_runner_suspends_nounset_only_while_sourcing_ros_environment():
    text = RUNNER.read_text()
    disable = text.index("set +u")
    ros_setup = text.index("source /opt/ros/humble/setup.bash")
    gazebo_setup = text.index("source /usr/share/gazebo/setup.sh")
    worktree_setup = text.index('source "$WORKTREE/install/setup.bash"')
    restore = text.index("set -u", disable)
    assert disable < ros_setup < gazebo_setup < worktree_setup < restore
