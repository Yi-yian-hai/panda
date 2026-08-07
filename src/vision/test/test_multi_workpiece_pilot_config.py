from pathlib import Path

import yaml


VISION = Path(__file__).parents[1]
CONFIG = VISION / "config/multi_workpiece_vision_pilot30.yaml"


def test_pilot_config_fixes_all_contracts():
    data = yaml.safe_load(CONFIG.read_text())
    assert data["profile_name"] == "multi_workpiece_vision_pilot30"
    assert data["root_seed"] == 20260807
    assert data["sample_count"] == 30
    assert data["profiles"] == [
        "chint_nxb63_2p", "chint_cjx2", "chint_sak25"]
    assert data["classes"] == {0: "mcb", 1: "contactor", 2: "terminal"}
    assert data["quota_per_class"] == 10
    assert data["split_per_class"] == {"train": 8, "val": 1, "test": 1}
    assert data["robot3"] == {
        "rgb_topic": "/robot3_vision/color/image_raw",
        "depth_topic": "/robot3_vision/depth/image_raw",
        "camera_info_topic": "/robot3_vision/color/camera_info",
        "camera_frame": "robot3_vision_camera_optical_frame",
        "world_frame": "world",
    }
    assert data["pose"]["working_plane_z"] == .741
    assert data["pose"]["plane_clearance_m"] == .001
    assert data["admission"] == {
        "require_full_obb_inside_image": True,
        "minimum_projected_area_px": 400.0,
        "maximum_sample_retries": 10,
    }
    assert data["required_scene_entities"] == [
        "dg_transfer_conveyor_infeed",
        "dg_transfer_conveyor_buffer",
        "dg_transfer_conveyor_outfeed",
        "dg_shared_assembly_station",
        "dg_robot3_overhead_rgbd_camera",
    ]
    assert data["output_base"] == "/root/ros2_ws/multi_workpiece_datasets"
    assert data["output_prefix"] == "multi_workpiece_vision_pilot30_"
    assert data["required_gazebo_models"] == [
        "dg_real_chint_nxb63_2p",
        "dg_real_chint_cjx2",
        "dg_real_chint_sak25",
    ]
