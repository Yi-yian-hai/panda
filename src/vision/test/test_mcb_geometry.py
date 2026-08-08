#!/usr/bin/env python3
"""MCB二维几何和稳定器的纯Python单元测试。"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_geometry import (  # noqa: E402
    MeasurementStabilizer,
    NormalizedRegion,
    TargetMeasurement,
    detection_allowed_by_regions,
    geometry_from_corners,
    normalize_axis_angle,
    target_measurement_data,
)
from vision.mcb_detection_backend import (  # noqa: E402
    DetectionCandidate,
    select_best_detection,
)


def make_measurement(angle_rad, orientation_valid=True, center_u=10.0):
    """创建用于稳定器测试的确定性测量。"""
    return TargetMeasurement(
        center_u=center_u,
        center_v=20.0,
        long_side=40.0,
        short_side=20.0,
        angle_rad=angle_rad,
        confidence=0.8,
        orientation_valid=orientation_valid,
    )


def make_candidate(class_name, confidence):
    """创建用于目标选择测试的检测候选。"""
    return DetectionCandidate(
        class_name=class_name,
        confidence=confidence,
        center_u=10.0,
        center_v=20.0,
        long_side=40.0,
        short_side=20.0,
        angle_rad=0.0,
        orientation_valid=False,
        bbox_xyxy=(0.0, 10.0, 40.0, 30.0),
        corners=None,
    )


class FakeTensor:
    """镜像Ultralytics结果转换所使用的完整张量边界。"""

    def __init__(self, values):
        self._values = values

    def cpu(self):
        return self

    def numpy(self):
        return self

    def tolist(self):
        return self._values


class TestMcbGeometry(unittest.TestCase):

    def test_axis_angle_treats_zero_and_pi_as_equivalent(self):
        self.assertAlmostEqual(normalize_axis_angle(0.0), 0.0)
        self.assertAlmostEqual(normalize_axis_angle(math.pi), 0.0)
        self.assertAlmostEqual(normalize_axis_angle(-math.pi), 0.0)

    def test_axis_angle_normalizes_to_half_open_interval(self):
        self.assertAlmostEqual(
            normalize_axis_angle(3.0 * math.pi / 4.0),
            -math.pi / 4.0,
        )

    def test_rotated_rectangle_reports_center_and_ordered_sides(self):
        result = geometry_from_corners(((0, 0), (4, 0), (4, 2), (0, 2)))

        self.assertAlmostEqual(result.center_u, 2.0)
        self.assertAlmostEqual(result.center_v, 1.0)
        self.assertAlmostEqual(result.long_side, 4.0)
        self.assertAlmostEqual(result.short_side, 2.0)
        self.assertAlmostEqual(result.angle_rad, 0.0)

    def test_ninety_degree_rotation_changes_long_axis(self):
        result = geometry_from_corners(((0, 0), (0, 4), (-2, 4), (-2, 0)))

        self.assertAlmostEqual(result.center_u, -1.0)
        self.assertAlmostEqual(result.center_v, 2.0)
        self.assertAlmostEqual(result.long_side, 4.0)
        self.assertAlmostEqual(result.short_side, 2.0)
        self.assertAlmostEqual(result.angle_rad, -math.pi / 2.0)

    def test_geometry_rejects_wrong_corner_count(self):
        with self.assertRaisesRegex(ValueError, "exactly four"):
            geometry_from_corners(((0, 0), (1, 0), (1, 1)))

    def test_geometry_rejects_degenerate_box(self):
        with self.assertRaisesRegex(ValueError, "non-zero"):
            geometry_from_corners(((0, 0), (0, 0), (0, 0), (0, 0)))

    def test_stabilizer_uses_medians_for_linear_values(self):
        stabilizer = MeasurementStabilizer(3)
        stabilizer.add(make_measurement(0.0, center_u=10.0))
        stabilizer.add(make_measurement(0.0, center_u=100.0))
        result = stabilizer.add(make_measurement(0.0, center_u=20.0))

        self.assertAlmostEqual(result.center_u, 20.0)
        self.assertAlmostEqual(result.confidence, 0.8)

    def test_stabilizer_handles_axis_angle_period_boundary(self):
        stabilizer = MeasurementStabilizer(3)
        for degrees in (89.0, -89.0, 88.0):
            result = stabilizer.add(make_measurement(math.radians(degrees)))

        self.assertTrue(result.orientation_valid)
        self.assertLess(
            abs(abs(result.angle_rad) - math.pi / 2.0),
            math.radians(2.0),
        )

    def test_stabilizer_never_invents_detect_orientation(self):
        stabilizer = MeasurementStabilizer(3)
        result = stabilizer.add(make_measurement(1.2, orientation_valid=False))

        self.assertFalse(result.orientation_valid)
        self.assertEqual(result.angle_rad, 0.0)

    def test_clear_removes_expired_measurements(self):
        stabilizer = MeasurementStabilizer(3)
        stabilizer.add(make_measurement(0.0, center_u=10.0))
        stabilizer.clear()
        result = stabilizer.add(make_measurement(0.0, center_u=99.0))

        self.assertEqual(result.center_u, 99.0)


class TestTargetSelection(unittest.TestCase):

    def test_filters_class_and_threshold_then_uses_highest_confidence(self):
        detections = (
            make_candidate('other', 0.99),
            make_candidate('cube', 0.49),
            make_candidate('cube', 0.80),
            make_candidate('cube', 0.90),
        )

        result = select_best_detection(detections, 'cube', 0.50)

        self.assertIsNotNone(result)
        self.assertEqual(result.confidence, 0.90)

    def test_threshold_is_inclusive(self):
        result = select_best_detection(
            (make_candidate('cube', 0.50),),
            'cube',
            0.50,
        )

        self.assertIsNotNone(result)

    def test_returns_none_without_current_class_match(self):
        result = select_best_detection(
            (make_candidate('other', 0.99),),
            'cube',
            0.50,
        )

        self.assertIsNone(result)

    def test_equal_confidence_keeps_backend_order(self):
        first = make_candidate('cube', 0.90)
        second = make_candidate('cube', 0.90)

        result = select_best_detection((first, second), 'cube', 0.50)

        self.assertIs(result, first)


class TestCompatibilityAndRegions(unittest.TestCase):

    def test_legacy_target_array_keeps_original_seven_field_order(self):
        measurement = make_measurement(0.25, orientation_valid=True, center_u=11.0)

        data = target_measurement_data(measurement)

        self.assertEqual(data, [11.0, 20.0, 40.0, 20.0, 0.25, 0.8, 1.0])

    def test_pickup_roi_accepts_normalized_center_inside(self):
        pickup = NormalizedRegion(True, 0.25, 0.25, 0.75, 0.75)

        accepted, reason = detection_allowed_by_regions(
            640.0, 480.0, 1280, 960, pickup, ()
        )

        self.assertTrue(accepted)
        self.assertEqual(reason, 'OK')

    def test_exclusion_region_rejects_without_scene_changes(self):
        pickup = NormalizedRegion(True, 0.0, 0.0, 1.0, 1.0)
        exclusions = (NormalizedRegion(True, 0.4, 0.4, 0.6, 0.6),)

        accepted, reason = detection_allowed_by_regions(
            640.0, 480.0, 1280, 960, pickup, exclusions
        )

        self.assertFalse(accepted)
        self.assertEqual(reason, 'STATIC_EXCLUSION_REGION')


class TestBackendConversion(unittest.TestCase):

    @staticmethod
    def make_backend():
        from vision.mcb_detection_backend import UltralyticsDetectionBackend

        backend = UltralyticsDetectionBackend.__new__(
            UltralyticsDetectionBackend
        )
        backend.names = {0: 'cube'}
        return backend

    def test_detect_box_has_center_and_no_orientation(self):
        result = SimpleNamespace(boxes=SimpleNamespace(
            xyxy=FakeTensor([[10.0, 20.0, 50.0, 40.0]]),
            conf=FakeTensor([0.75]),
            cls=FakeTensor([0.0]),
        ))

        detection = self.make_backend()._convert_axis_aligned(result)[0]

        self.assertEqual(detection.class_name, 'cube')
        self.assertEqual(detection.center_u, 30.0)
        self.assertEqual(detection.center_v, 30.0)
        self.assertEqual(detection.long_side, 40.0)
        self.assertEqual(detection.short_side, 20.0)
        self.assertEqual(detection.angle_rad, 0.0)
        self.assertFalse(detection.orientation_valid)
        self.assertIsNone(detection.corners)

    def test_obb_uses_four_corners_for_real_orientation(self):
        result = SimpleNamespace(obb=SimpleNamespace(
            xyxyxyxy=FakeTensor([
                [[0.0, 0.0], [0.0, 4.0], [-2.0, 4.0], [-2.0, 0.0]],
            ]),
            conf=FakeTensor([0.90]),
            cls=FakeTensor([0.0]),
        ))

        detection = self.make_backend()._convert_obb(result)[0]

        self.assertEqual(detection.center_u, -1.0)
        self.assertEqual(detection.center_v, 2.0)
        self.assertEqual(detection.long_side, 4.0)
        self.assertEqual(detection.short_side, 2.0)
        self.assertAlmostEqual(detection.angle_rad, -math.pi / 2.0)
        self.assertTrue(detection.orientation_valid)
        self.assertEqual(len(detection.corners), 4)

    def test_missing_result_container_returns_no_detection(self):
        backend = self.make_backend()

        self.assertEqual(backend._convert_axis_aligned(SimpleNamespace()), [])
        self.assertEqual(backend._convert_obb(SimpleNamespace()), [])


if __name__ == '__main__':
    unittest.main()
