#!/usr/bin/env python3
"""Phase 2 contracts for the ROS orchestration boundary.

External ROS and Gazebo calls are represented by complete boundary values;
the behavior under test is validation, clock-domain handling, and lossless
sample conversion rather than the mocked middleware itself.
"""

import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.generator_node import (  # noqa: E402
    GenerationError,
    build_sample_metadata,
    capture_scene_change_stamp,
    depth_message_to_npy,
    response_status_detail,
    wait_for_entity_presence,
    validate_preflight_snapshot,
    validate_projection_for_sample,
    load_matrix80_workpiece_profile,
)
from vision.mcb_synthetic.types import ProjectionResult  # noqa: E402
from vision.workpiece_profile import load_workpiece_catalog  # noqa: E402


class FakeRosStamp:
    def __init__(self, sec, nanosec):
        self.sec = sec
        self.nanosec = nanosec


class FakeRosTime:
    def __init__(self, stamp):
        self._stamp = stamp

    def to_msg(self):
        return self._stamp


class FakeRosClock:
    def __init__(self, stamp):
        self._stamp = stamp
        self.calls = 0

    def now(self):
        self.calls += 1
        return FakeRosTime(self._stamp)


def valid_projection(inside=True, area=900.0):
    return ProjectionResult(
        corners_camera=((0.0, 0.0, 1.0),) * 8,
        corners_pixel=((10.0, 10.0),) * 8,
        convex_hull_pixel=((10.0, 10.0), (40.0, 10.0), (40.0, 40.0), (10.0, 40.0)),
        obb_corners_pixel=((10.0, 10.0), (40.0, 10.0), (40.0, 40.0), (10.0, 40.0)),
        obb_corners_normalized=((0.1, 0.1), (0.4, 0.1), (0.4, 0.4), (0.1, 0.4)),
        center_pixel=(25.0, 25.0), long_side_px=30.0, short_side_px=30.0,
        angle_rad=0.0, fully_inside_image=inside, projected_area_px=area,
        distance_camera_m=1.0,
    )


class TestGeneratorClock(unittest.TestCase):

    def test_scene_change_stamp_comes_from_ros_clock(self):
        stamp = FakeRosStamp(123, 456000000)
        clock = FakeRosClock(stamp)
        self.assertIs(capture_scene_change_stamp(clock), stamp)
        self.assertEqual(clock.calls, 1)

    def test_wall_clock_number_is_not_accepted_as_ros_clock(self):
        with self.assertRaises(GenerationError) as context:
            capture_scene_change_stamp(1785908213.0)
        self.assertEqual(context.exception.reason, 'ROS_CLOCK_REQUIRED')


class TestGeneratorPreflight(unittest.TestCase):

    def snapshot(self, **changes):
        values = {
            'services': {'spawn': True, 'delete': True, 'get_state': True, 'set_state': True},
            'publishers': {'rgb': 1, 'depth': 1, 'camera_info': 1},
            'camera_info_available': True,
            'tf_available': True,
        }
        values.update(changes)
        return values

    def assert_rejected(self, reason, **changes):
        with self.assertRaises(GenerationError) as context:
            validate_preflight_snapshot(**self.snapshot(**changes))
        self.assertEqual(context.exception.reason, reason)

    def test_missing_spawn_service_fails_closed(self):
        services = self.snapshot()['services'].copy()
        services['spawn'] = False
        self.assert_rejected('SPAWN_SERVICE_UNAVAILABLE', services=services)

    def test_missing_rgb_publisher_fails_closed(self):
        self.assert_rejected('RGB_TOPIC_UNAVAILABLE', publishers={'rgb': 0, 'depth': 1, 'camera_info': 1})

    def test_missing_depth_publisher_fails_closed(self):
        self.assert_rejected('DEPTH_TOPIC_UNAVAILABLE', publishers={'rgb': 1, 'depth': 0, 'camera_info': 1})

    def test_missing_camera_info_fails_closed(self):
        self.assert_rejected('CAMERA_INFO_UNAVAILABLE', camera_info_available=False)

    def test_missing_tf_fails_closed(self):
        self.assert_rejected('TF_UNAVAILABLE', tf_available=False)

    def test_complete_snapshot_is_accepted(self):
        self.assertTrue(validate_preflight_snapshot(**self.snapshot()))

    def test_get_state_failure_without_status_message_has_safe_detail(self):
        self.assertEqual(response_status_detail(SimpleNamespace(success=False)), '')

    def test_entity_transition_waits_for_expected_presence(self):
        responses = iter((SimpleNamespace(success=True), SimpleNamespace(success=True), SimpleNamespace(success=False)))
        result = wait_for_entity_presence(lambda: next(responses), False, maximum_checks=3)
        self.assertFalse(result.success)

    def test_entity_transition_timeout_fails_closed(self):
        with self.assertRaises(GenerationError) as context:
            wait_for_entity_presence(lambda: SimpleNamespace(success=True), False, maximum_checks=2)
        self.assertEqual(context.exception.reason, 'ENTITY_STATE_TRANSITION_TIMEOUT')


class TestDepthPersistence(unittest.TestCase):

    def round_trip(self, encoding, array):
        message = SimpleNamespace(encoding=encoding, height=array.shape[0], width=array.shape[1])
        encoded, dtype_name, scale = depth_message_to_npy(message, array)
        restored = np.load(io.BytesIO(encoded), allow_pickle=False)
        self.assertEqual(restored.dtype, array.dtype)
        self.assertTrue(np.array_equal(restored, array, equal_nan=True))
        return dtype_name, scale

    def test_16uc1_is_saved_without_value_or_dtype_conversion(self):
        dtype_name, scale = self.round_trip('16UC1', np.array([[0, 742, 1500]], dtype=np.uint16))
        self.assertEqual((dtype_name, scale), ('uint16', 0.001))

    def test_32fc1_is_saved_without_value_or_dtype_conversion(self):
        dtype_name, scale = self.round_trip('32FC1', np.array([[0.0, 0.742, np.nan]], dtype=np.float32))
        self.assertEqual((dtype_name, scale), ('float32', 1.0))

    def test_unsupported_depth_encoding_is_rejected(self):
        message = SimpleNamespace(encoding='8UC1', height=1, width=1)
        with self.assertRaises(GenerationError) as context:
            depth_message_to_npy(message, np.zeros((1, 1), dtype=np.uint8))
        self.assertEqual(context.exception.reason, 'UNSUPPORTED_DEPTH_ENCODING')


class TestSampleAdmission(unittest.TestCase):

    def test_matrix80_profile_binding_is_fixed_to_legacy_surrogate(self):
        profile = load_matrix80_workpiece_profile(Path(__file__).parents[1] / "config" / "workpiece_catalog.yaml")
        self.assertEqual(profile.workpiece_id, "dg_mcb_2p_dataset_static")
        self.assertEqual((profile.profile_role, profile.spec_resolver_eligible), ("simulation_surrogate", False))
        self.assertEqual((profile.class_id, profile.gazebo.model, profile.gazebo.collision), (0, "dg_mcb_2p_dataset_static", "main_collision"))

    def test_matrix80_binding_rejects_physical_product_substitution(self, tmp_path=None):
        import tempfile
        source = (Path(__file__).parents[1] / "config" / "workpiece_catalog.yaml").read_text()
        source = source.replace("profile_role: simulation_surrogate", "profile_role: physical_product", 1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "catalog.yaml"; path.write_text(source)
            with self.assertRaisesRegex(GenerationError, "MATRIX80_PROFILE_INCOMPATIBLE"):
                load_matrix80_workpiece_profile(path)

    def metadata_arguments(self):
        return dict(identity={}, topics={}, synchronization={}, image={}, camera_info={},
            world_to_camera={}, entity_pose_world={"position":[0,0,0], "quaternion_xyzw":[0,0,0,1]},
            model_geometry={"size_m":[.036,.070,.082]}, projection={"obb_corners_px":[]},
            ground_truth_measurement={"distance_camera_m":1.0,"length_m":.070,"width_m":.036,"height_m":.082},
            ground_truth_axes_world={"long_axis":[0,1,0],"short_axis":[1,0,0]},
            ground_truth_graspability={})

    def test_legacy_metadata_call_remains_schema_v2_unchanged(self):
        metadata = build_sample_metadata(**self.metadata_arguments())
        self.assertEqual(metadata["schema_version"], 2)
        self.assertNotIn("workpiece", metadata)
        self.assertNotIn("nominal_geometry", metadata)
        self.assertNotIn("measurement_ground_truth", metadata)

    def test_schema_v2_adds_profile_metadata_without_replacing_legacy_fields(self):
        profile = load_workpiece_catalog(Path(__file__).parents[1] / "config" / "workpiece_catalog.yaml").get("dg_mcb_2p_dataset_static")
        arguments = self.metadata_arguments()
        metadata = build_sample_metadata(**arguments, workpiece_profile=profile)
        self.assertEqual(metadata["schema_version"], 2)
        self.assertEqual(metadata["workpiece"]["workpiece_id"], "dg_mcb_2p_dataset_static")
        self.assertEqual(metadata["workpiece"]["profile_role"], "simulation_surrogate")
        self.assertIsNone(metadata["nominal_geometry"]["raw_cad_bbox_m"])
        self.assertEqual(metadata["nominal_geometry"]["semantic_axis_mapping"], {"length":"y","width":"x","height":"z"})
        self.assertEqual(metadata["measurement_ground_truth"]["source"], "gazebo_truth")
        self.assertEqual(metadata["measurement_ground_truth"]["distance_camera_m"], 1.0)
        self.assertEqual(metadata["specification"]["pole_count"], 2)
        self.assertEqual(metadata["model_geometry"], arguments["model_geometry"])
        self.assertEqual(metadata["ground_truth_measurement"], arguments["ground_truth_measurement"])

    def test_projection_outside_image_is_rejected(self):
        with self.assertRaises(GenerationError) as context:
            validate_projection_for_sample(valid_projection(inside=False), True, 400.0)
        self.assertEqual(context.exception.reason, 'OBB_OUTSIDE_IMAGE')

    def test_projection_below_minimum_area_is_rejected(self):
        with self.assertRaises(GenerationError) as context:
            validate_projection_for_sample(valid_projection(area=399.0), True, 400.0)
        self.assertEqual(context.exception.reason, 'PROJECTED_AREA_TOO_SMALL')

    def test_valid_projection_is_accepted(self):
        projection = valid_projection()
        self.assertIs(validate_projection_for_sample(projection, True, 400.0), projection)

    def test_metadata_contains_sync_depth_camera_tf_and_truth_sections(self):
        metadata = build_sample_metadata(
            identity={'sample_id': 'mcb_000000', 'split': 'train', 'seed': 7, 'scene_group_id': 'scene-0'},
            topics={'rgb_topic': '/rgb', 'depth_topic': '/depth', 'camera_info_topic': '/info'},
            synchronization={'rgb_stamp': {'sec': 1, 'nanosec': 10}, 'depth_stamp': {'sec': 1, 'nanosec': 20}, 'sync_delta_sec': 1e-8},
            image={'rgb_encoding': 'rgb8', 'depth_encoding': '32FC1', 'depth_dtype': 'float32', 'depth_scale': 1.0, 'image_width': 1280, 'image_height': 960},
            camera_info={'fx': 800.0, 'fy': 800.0, 'cx': 640.0, 'cy': 480.0, 'k': [0.0] * 9, 'p': [0.0] * 12, 'd': [0.0] * 5, 'distortion_model': 'plumb_bob'},
            world_to_camera={'translation': [0.0, 0.0, 1.0], 'quaternion_xyzw': [0.0, 0.0, 0.0, 1.0]},
            entity_pose_world={'position': [0.0, 0.0, 0.742], 'quaternion_xyzw': [0.0, 0.0, 0.0, 1.0], 'roll_rad': 0.0, 'pitch_rad': 0.0, 'yaw_rad': 0.0},
            model_geometry={'local_bbox_center_m': [0.0, 0.0, 0.041], 'size_m': [0.036, 0.070, 0.082], 'local_corners_8': [[0.0, 0.0, 0.0]] * 8},
            projection={'projected_area_px': 900.0},
            ground_truth_measurement={'center_world_m': [0.0, 0.0, 0.783], 'length_m': 0.070, 'width_m': 0.036, 'height_m': 0.082, 'distance_camera_m': 1.0},
            ground_truth_axes_world={'long_axis': [0.0, 1.0, 0.0], 'short_axis': [1.0, 0.0, 0.0], 'surface_normal': [0.0, 0.0, 1.0]},
            ground_truth_graspability={'short_side_required_width_m': 0.046, 'long_side_required_width_m': 0.080, 'short_side_geometrically_graspable': True, 'long_side_geometrically_graspable': True},
        )
        self.assertEqual(metadata['schema_version'], 2)
        for key in ('rgb_stamp', 'depth_stamp', 'camera_intrinsics', 'world_to_camera', 'entity_pose_world', 'model_geometry', 'projection', 'ground_truth_measurement', 'ground_truth_axes_world', 'ground_truth_graspability'):
            self.assertIn(key, metadata)

    def test_nonfinite_metadata_is_rejected_before_writing(self):
        arguments = dict(
            identity={'sample_id': 'mcb_000000', 'split': 'train', 'seed': 7, 'scene_group_id': 'scene-0'},
            topics={}, synchronization={}, image={}, camera_info={'fx': float('nan')},
            world_to_camera={}, entity_pose_world={}, model_geometry={}, projection={},
            ground_truth_measurement={}, ground_truth_axes_world={}, ground_truth_graspability={},
        )
        with self.assertRaises(ValueError):
            build_sample_metadata(**arguments)


class TestV3SceneHandlerInterface(unittest.TestCase):

    def _generator_node_class(self):
        import ast

        source_path = (
            Path(__file__).resolve().parents[1]
            / "vision"
            / "mcb_synthetic"
            / "generator_node.py"
        )
        tree = ast.parse(
            source_path.read_text(encoding="utf-8")
        )

        node_classes = [
            node
            for node in ast.walk(tree)
            if isinstance(node, ast.ClassDef)
            and node.name == "McbSyntheticGeneratorNode"
        ]
        self.assertEqual(len(node_classes), 1)
        return node_classes[0]

    def _method_names(self):
        import ast

        return {
            node.name
            for node in self._generator_node_class().body
            if isinstance(
                node,
                (ast.FunctionDef, ast.AsyncFunctionDef),
            )
        }

    def test_required_scene_handler_methods_exist(self):
        required_methods = {
            "_make_positive_sample",
            "_make_empty_scene_sample",
            "_make_industrial_clutter_sample",
            "_make_similar_object_sample",
            "_make_extreme_occlusion_sample",
        }

        self.assertEqual(
            required_methods - self._method_names(),
            set(),
        )

    def test_legacy_make_sample_is_removed(self):
        self.assertNotIn(
            "_make_sample",
            self._method_names(),
        )

    def test_run_uses_immutable_plan_dispatch(self):
        import ast

        node_class = self._generator_node_class()
        run_methods = [
            node
            for node in node_class.body
            if isinstance(node, ast.FunctionDef)
            and node.name == "run"
        ]
        self.assertEqual(len(run_methods), 1)

        called_names = set()
        for node in ast.walk(run_methods[0]):
            if not isinstance(node, ast.Call):
                continue

            if isinstance(node.func, ast.Name):
                called_names.add(node.func.id)
            elif isinstance(node.func, ast.Attribute):
                called_names.add(node.func.attr)

        required_calls = {
            "build_trial_plans",
            "plan_for_index",
            "sample_handler_name",
        }

        self.assertEqual(
            required_calls - called_names,
            set(),
        )


if __name__ == '__main__':
    unittest.main()
