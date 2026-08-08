#!/usr/bin/env python3
"""Phase 5 offline guards and OBB metric normalization tests."""

import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.train_cli import (  # noqa: E402
    enforce_offline_training_environment,
    TrainingError,
    inspect_local_obb_model,
    require_local_weight,
)
from vision.mcb_synthetic.validate_cli import (  # noqa: E402
    _validation_call_kwargs,
    compare_obb_measurements,
    convex_polygon_iou,
    match_single_truth_predictions,
)


class FakeModel:
    def __init__(self, task, names):
        self.task = task
        self.names = names


class TestTrainingGuards(unittest.TestCase):

    def test_missing_weight_requires_explicit_local_obb_base(self):
        with self.assertRaises(TrainingError) as context:
            require_local_weight('/definitely/missing/yolo11n-obb.pt')
        self.assertEqual(context.exception.code, 'LOCAL_OBB_BASE_WEIGHT_REQUIRED')

    def test_detect_model_is_rejected_for_obb_training(self):
        with tempfile.NamedTemporaryFile(suffix='.pt') as stream:
            with self.assertRaises(TrainingError) as context:
                inspect_local_obb_model(stream.name, lambda unused: FakeModel('detect', {0: 'cube'}))
        self.assertEqual(context.exception.code, 'MODEL_TASK_NOT_OBB')

    def test_local_obb_model_is_accepted_without_network_access(self):
        with tempfile.NamedTemporaryFile(suffix='.pt') as stream:
            model = inspect_local_obb_model(stream.name, lambda unused: FakeModel('obb', {0: 'object'}))
        self.assertEqual(model.task, 'obb')

    def test_training_environment_explicitly_disables_online_and_amp(self):
        options = enforce_offline_training_environment()
        self.assertEqual(options, {'amp': False})
        import os
        self.assertEqual(os.environ['YOLO_OFFLINE'], 'true')


class TestValidationMetrics(unittest.TestCase):

    def test_validation_reuses_requested_output_directory(self):
        kwargs = _validation_call_kwargs(
            data_path='/tmp/data.yaml',
            device='cpu',
            output=Path('/tmp/runs/mcb_obb/validation'),
        )
        self.assertTrue(kwargs['exist_ok'])
        self.assertEqual(kwargs['project'], '/tmp/runs/mcb_obb')
        self.assertEqual(kwargs['name'], 'validation')

    def test_identical_polygon_iou_is_one(self):
        square = ((0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0))
        self.assertAlmostEqual(convex_polygon_iou(square, square), 1.0)

    def test_disjoint_polygon_iou_is_zero(self):
        first = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))
        second = ((2.0, 2.0), (3.0, 2.0), (3.0, 3.0), (2.0, 3.0))
        self.assertEqual(convex_polygon_iou(first, second), 0.0)

    def test_angle_error_uses_180_degree_equivalence(self):
        metrics = compare_obb_measurements(
            (100.0, 50.0, 0.01), (100.0, 50.0, math.pi - 0.01)
        )
        self.assertAlmostEqual(metrics['angle_error_rad'], 0.02)

    def test_long_short_swap_is_normalized_before_comparison(self):
        metrics = compare_obb_measurements(
            (50.0, 100.0, -math.pi / 2.0), (100.0, 50.0, 0.0)
        )
        self.assertAlmostEqual(metrics['long_side_error_px'], 0.0)
        self.assertAlmostEqual(metrics['short_side_error_px'], 0.0)
        self.assertAlmostEqual(metrics['angle_error_rad'], 0.0)

    def test_extra_and_wrong_class_predictions_count_as_false_positives(self):
        counts = match_single_truth_predictions(
            truth_class_id=0,
            predictions=((0, 0.8), (0, 0.2), (1, 0.9)),
            iou_threshold=0.5,
        )
        self.assertEqual(counts, {'tp': 1, 'fp': 2, 'fn': 0})


if __name__ == '__main__':
    unittest.main()
