#!/usr/bin/env python3
"""Static contract tests for robot-neutral task perception messages."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[2] / 'assembly_task_interfaces'


class TestTaskInterfaceSchema(unittest.TestCase):

    def _message(self, name):
        return (ROOT / 'msg' / name).read_text(encoding='utf-8')

    def test_interface_package_uses_rosidl_and_geometry_dependencies(self):
        package = (ROOT / 'package.xml').read_text(encoding='utf-8')
        cmake = (ROOT / 'CMakeLists.txt').read_text(encoding='utf-8')
        self.assertIn('rosidl_default_generators', package)
        self.assertIn('member_of_group>rosidl_interface_packages', package)
        self.assertIn('rosidl_generate_interfaces', cmake)
        self.assertIn('DEPENDENCIES std_msgs geometry_msgs', cmake)

    def test_object_observation_separates_detection_orientation_measurement(self):
        message = self._message('ObjectObservation.msg')
        for field in (
            'std_msgs/Header header', 'bool detected',
            'bool orientation_valid', 'bool measurement_valid',
            'geometry_msgs/Vector3 long_axis',
            'geometry_msgs/Vector3 short_axis',
            'geometry_msgs/Vector3 surface_normal',
            'string[] status_reasons',
        ):
            self.assertIn(field, message)

    def test_grasp_candidate_has_fixed_contacts_and_safety_flags(self):
        message = self._message('GraspCandidate.msg')
        self.assertIn('geometry_msgs/Point[2] contact_points', message)
        self.assertIn('float32 required_opening_m', message)
        self.assertIn('bool geometric_feasible', message)
        self.assertIn('bool ik_checked', message)
        self.assertIn('bool collision_checked', message)

    def test_candidate_array_reuses_package_candidate_type(self):
        message = self._message('GraspCandidateArray.msg')
        self.assertIn('assembly_task_interfaces/GraspCandidate[] candidates', message)

    def test_moveit_status_is_system_not_per_robot_execution(self):
        message = self._message('MoveItSystemStatus.msg')
        self.assertIn('string system_id', message)
        self.assertIn('string[] member_robots', message)
        self.assertIn('string[] available_planning_groups', message)
        self.assertIn('bool execution_enabled', message)


if __name__ == '__main__':
    unittest.main()
