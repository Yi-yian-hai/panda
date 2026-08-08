#!/usr/bin/env python3
"""固定俯视RGB-D相机模型与启动链的纯Python契约测试。"""

import ast
import math
from pathlib import Path
import runpy
import sys
from types import ModuleType
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch


SOURCE_ROOT = Path(__file__).resolve().parents[2]
MODEL_DIRECTORY = (
    SOURCE_ROOT
    / 'conveyor_belt_sim'
    / 'models'
    / 'dg_robot3_overhead_rgbd_camera'
)
MODEL_CONFIG = MODEL_DIRECTORY / 'model.config'
MODEL_SDF = MODEL_DIRECTORY / 'model.sdf'
CAMERA_LAUNCH = (
    SOURCE_ROOT
    / 'production_line_bringup'
    / 'launch'
    / 'robot3_overhead_rgbd_camera.launch.py'
)
MAIN_LAUNCH = (
    SOURCE_ROOT
    / 'production_line_bringup'
    / 'launch'
    / 'split_three_ur5e_transfer_conveyor.launch.py'
)


class FakeAction:
    """保存launch action构造参数，不替代被测生成逻辑。"""

    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class FakeLaunchDescription:

    def __init__(self, entities):
        self.entities = list(entities)


class FakeLaunchConfiguration:

    def __init__(self, name):
        self.name = name


def load_camera_launch_description():
    """在无ROS环境中执行真实launch生成函数。"""
    modules = {}
    modules['ament_index_python'] = ModuleType('ament_index_python')
    modules['ament_index_python.packages'] = ModuleType(
        'ament_index_python.packages'
    )
    modules['ament_index_python.packages'].get_package_share_directory = (
        lambda package: str(SOURCE_ROOT / package)
    )
    modules['launch'] = ModuleType('launch')
    modules['launch'].LaunchDescription = FakeLaunchDescription
    modules['launch.actions'] = ModuleType('launch.actions')
    modules['launch.actions'].DeclareLaunchArgument = FakeAction
    modules['launch.substitutions'] = ModuleType('launch.substitutions')
    modules['launch.substitutions'].LaunchConfiguration = (
        FakeLaunchConfiguration
    )
    modules['launch_ros'] = ModuleType('launch_ros')
    modules['launch_ros.actions'] = ModuleType('launch_ros.actions')
    modules['launch_ros.actions'].Node = FakeAction
    with patch.dict(sys.modules, modules):
        namespace = runpy.run_path(str(CAMERA_LAUNCH))
        return namespace['generate_launch_description']()


class TestRobot3OverheadRgbdCamera(unittest.TestCase):

    def setUp(self):
        if not MODEL_SDF.is_file():
            if self._testMethodName != 'test_model_config_and_sdf_exist':
                self.skipTest('camera model.sdf does not exist yet')
            return
        self.root = ET.parse(MODEL_SDF).getroot()
        self.model = self.root.find('model')
        self.sensor = self.root.find('.//sensor')
        self.camera = self.sensor.find('camera')
        self.plugin = self.sensor.find('plugin')

    def test_model_config_and_sdf_exist(self):
        self.assertTrue(MODEL_CONFIG.is_file())
        self.assertTrue(MODEL_SDF.is_file())

    def test_model_is_static_with_one_depth_sensor(self):
        self.assertEqual(self.model.get('name'), 'dg_robot3_overhead_rgbd_camera')
        self.assertEqual(self.model.findtext('static'), 'true')
        sensors = self.root.findall('.//sensor')
        self.assertEqual(len(sensors), 1)
        self.assertEqual(self.sensor.get('type'), 'depth')

    def test_uses_standard_gazebo_ros_camera_plugin_only(self):
        self.assertEqual(
            self.plugin.get('filename'),
            'libgazebo_ros_camera.so',
        )
        model_xml = ET.tostring(self.root, encoding='unicode').lower()
        self.assertNotIn('realsense', model_xml)

    def test_rgb_and_depth_share_resolution_fov_and_rate(self):
        self.assertEqual(self.sensor.findtext('update_rate'), '15.0')
        self.assertEqual(self.camera.findtext('image/width'), '1280')
        self.assertEqual(self.camera.findtext('image/height'), '960')
        self.assertEqual(self.camera.findtext('horizontal_fov'), '1.20')
        self.assertEqual(self.camera.findtext('clip/near'), '0.05')
        self.assertEqual(self.camera.findtext('clip/far'), '4.0')

    def test_topics_and_optical_frame_match_contract(self):
        self.assertEqual(self.plugin.findtext('camera_name'), 'color')
        self.assertEqual(
            self.plugin.findtext('frame_name'),
            'robot3_vision_camera_optical_frame',
        )
        remappings = {
            element.text for element in self.plugin.findall('ros/remapping')
        }
        self.assertEqual(remappings, {
            'color/depth/image_raw:=depth/image_raw',
            'color/depth/camera_info:=depth/camera_info',
        })

    def test_working_plane_coverage_and_mcb_pixels_meet_targets(self):
        camera_z = 1.80
        working_plane_z = 0.74
        distance = camera_z - working_plane_z
        horizontal_fov = float(self.camera.findtext('horizontal_fov'))
        width = float(self.camera.findtext('image/width'))
        height = float(self.camera.findtext('image/height'))
        vertical_fov = 2.0 * math.atan(
            math.tan(horizontal_fov / 2.0) * height / width
        )
        world_x_coverage = 2.0 * distance * math.tan(horizontal_fov / 2.0)
        world_y_coverage = 2.0 * distance * math.tan(vertical_fov / 2.0)
        focal_length_px = width / (2.0 * math.tan(horizontal_fov / 2.0))

        self.assertGreaterEqual(world_x_coverage, 0.8)
        self.assertGreaterEqual(world_y_coverage, 0.9)
        self.assertGreaterEqual(focal_length_px * 0.036 / distance, 25.0)
        self.assertGreaterEqual(focal_length_px * 0.070 / distance, 50.0)

    def test_camera_shell_has_no_collision_or_large_support(self):
        self.assertEqual(self.root.findall('.//collision'), [])
        visual_sizes = [
            tuple(float(value) for value in size.text.split())
            for size in self.root.findall('.//visual/geometry/box/size')
        ]
        self.assertTrue(visual_sizes)
        self.assertLessEqual(max(max(size) for size in visual_sizes), 0.20)


class TestRobot3OverheadCameraLaunch(unittest.TestCase):

    def setUp(self):
        if not CAMERA_LAUNCH.is_file():
            if self._testMethodName != 'test_camera_launch_exists':
                self.skipTest('camera launch does not exist yet')
            return
        self.description = load_camera_launch_description()

    def test_camera_launch_exists(self):
        self.assertTrue(CAMERA_LAUNCH.is_file())

    def test_declares_all_eight_override_arguments(self):
        declarations = [
            action for action in self.description.entities
            if action.args and isinstance(action.args[0], str)
        ]
        self.assertEqual(
            {action.args[0] for action in declarations},
            {
                'camera_x', 'camera_y', 'camera_z',
                'camera_roll', 'camera_pitch', 'camera_yaw',
                'entity_name', 'camera_namespace',
            },
        )

    def test_generates_one_entity_and_two_static_tf_nodes(self):
        nodes = [
            action for action in self.description.entities
            if 'package' in action.kwargs
        ]
        spawn_nodes = [
            node for node in nodes
            if node.kwargs['package'] == 'gazebo_ros'
            and node.kwargs['executable'] == 'spawn_entity.py'
        ]
        tf_nodes = [
            node for node in nodes
            if node.kwargs['package'] == 'tf2_ros'
            and node.kwargs['executable'] == 'static_transform_publisher'
        ]
        self.assertEqual(len(spawn_nodes), 1)
        self.assertEqual(len(tf_nodes), 2)
        self.assertEqual(len(nodes), 3)

    def test_spawn_uses_installed_model_world_pose_and_namespace(self):
        spawn = next(
            action for action in self.description.entities
            if action.kwargs.get('package') == 'gazebo_ros'
        )
        arguments = spawn.kwargs['arguments']
        self.assertIn('-file', arguments)
        self.assertIn(str(MODEL_SDF), arguments)
        self.assertIn('-reference_frame', arguments)
        self.assertIn('world', arguments)
        self.assertIn('-robot_namespace', arguments)
        launch_values = {
            value.name for value in arguments
            if isinstance(value, FakeLaunchConfiguration)
        }
        self.assertEqual(launch_values, {
            'camera_x', 'camera_y', 'camera_z',
            'camera_roll', 'camera_pitch', 'camera_yaw',
            'entity_name', 'camera_namespace',
        })

    def test_tf_chain_uses_world_link_and_optical_frames(self):
        tf_nodes = [
            action for action in self.description.entities
            if action.kwargs.get('package') == 'tf2_ros'
        ]
        all_arguments = [
            value
            for node in tf_nodes
            for value in node.kwargs['arguments']
        ]
        self.assertIn('world', all_arguments)
        self.assertEqual(
            all_arguments.count('robot3_vision_camera_link'),
            2,
        )
        self.assertIn('robot3_vision_camera_optical_frame', all_arguments)


class TestProductionLineCameraIntegration(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.source = MAIN_LAUNCH.read_text(encoding='utf-8')
        cls.tree = ast.parse(cls.source)

    def test_camera_include_is_defined_and_returned_once(self):
        assignments = [
            node for node in ast.walk(self.tree)
            if isinstance(node, ast.Assign)
            and any(
                isinstance(target, ast.Name)
                and target.id == 'robot3_overhead_rgbd_camera_launch'
                for target in node.targets
            )
            and isinstance(node.value, ast.Call)
            and getattr(node.value.func, 'id', '') == 'IncludeLaunchDescription'
        ]
        returned_names = []
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Return) or not isinstance(node.value, ast.Call):
                continue
            if getattr(node.value.func, 'id', '') != 'LaunchDescription':
                continue
            returned_names.extend(
                item.id for item in ast.walk(node.value)
                if isinstance(item, ast.Name)
                and item.id == 'robot3_overhead_rgbd_camera_launch'
            )

        self.assertEqual(len(assignments), 1)
        self.assertEqual(len(returned_names), 1)

    def test_main_launch_declares_all_camera_overrides(self):
        declared_names = {
            node.args[0].value
            for node in ast.walk(self.tree)
            if isinstance(node, ast.Call)
            and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
            and node.args
            and isinstance(node.args[0], ast.Constant)
        }
        self.assertTrue({
            'camera_x', 'camera_y', 'camera_z',
            'camera_roll', 'camera_pitch', 'camera_yaw',
            'entity_name', 'camera_namespace',
        }.issubset(declared_names))

    def test_main_launch_has_no_direct_camera_spawn(self):
        direct_camera_spawn_calls = []
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Call):
                continue
            if getattr(node.func, 'id', '') != 'Node':
                continue
            string_values = {
                child.value for child in ast.walk(node)
                if isinstance(child, ast.Constant)
                and isinstance(child.value, str)
            }
            if 'dg_robot3_overhead_rgbd_camera' in string_values:
                direct_camera_spawn_calls.append(node)
        self.assertEqual(direct_camera_spawn_calls, [])

    def test_unique_camera_marker_appears_once(self):
        self.assertEqual(
            self.source.count('DG_ROBOT3_OVERHEAD_RGBD_CAMERA_20260804'),
            1,
        )


if __name__ == '__main__':
    unittest.main()
