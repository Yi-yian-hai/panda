#!/usr/bin/env python3
"""Red tests for deterministic MCB RGB augmentation."""

from pathlib import Path
import json
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.augmentation import (
    AugmentationConfig,
    apply_augmentation,
    augmentation_to_metadata,
    sample_augmentation,
)


def gradient_image():
    height, width = 48, 64
    y, x = np.indices((height, width))
    return np.stack(
        (
            (x * 4) % 256,
            (y * 5) % 256,
            ((x + y) * 3) % 256,
        ),
        axis=2,
    ).astype(np.uint8)


class TestDeterministicAugmentation(unittest.TestCase):

    def test_same_seed_gives_equal_plan_and_identical_output_bytes(self):
        config = AugmentationConfig()
        image = gradient_image()

        first_plan = sample_augmentation(config, 20260805)
        second_plan = sample_augmentation(config, 20260805)

        self.assertEqual(first_plan, second_plan)

        first = apply_augmentation(image, first_plan)
        second = apply_augmentation(image, second_plan)

        self.assertEqual(first.tobytes(), second.tobytes())

    def test_output_preserves_shape_dtype_and_input_array(self):
        config = AugmentationConfig()
        image = gradient_image()
        original = image.copy()

        output = apply_augmentation(
            image,
            sample_augmentation(config, 37),
        )

        self.assertEqual(output.shape, image.shape)
        self.assertEqual(output.dtype, np.uint8)
        self.assertTrue(np.array_equal(image, original))
        self.assertIsNot(output, image)

    def test_disabled_augmentation_is_pixel_identical(self):
        config = AugmentationConfig(enabled=False)
        image = gradient_image()

        plan = sample_augmentation(config, 99)
        output = apply_augmentation(image, plan)

        self.assertFalse(plan.enabled)
        self.assertTrue(np.array_equal(output, image))
        self.assertIsNot(output, image)

    def test_different_seeds_produce_different_plans(self):
        config = AugmentationConfig()

        self.assertNotEqual(
            sample_augmentation(config, 1),
            sample_augmentation(config, 2),
        )

    def test_metadata_contains_all_sampled_parameters(self):
        plan = sample_augmentation(
            AugmentationConfig(),
            12345,
        )
        metadata = augmentation_to_metadata(plan)

        expected_keys = {
            "enabled",
            "brightness",
            "contrast",
            "gamma",
            "hue_shift",
            "saturation_scale",
            "temperature_shift",
            "noise_std",
            "shadow_enabled",
            "shadow_center_xy",
            "shadow_axes_xy",
            "shadow_angle_deg",
            "shadow_strength",
            "jpeg_quality",
        }
        self.assertEqual(set(metadata), expected_keys)
        self.assertEqual(metadata["enabled"], plan.enabled)

        # Metadata must be directly safe for sample JSON.
        json.dumps(
            metadata,
            allow_nan=False,
            sort_keys=True,
        )


if __name__ == "__main__":
    unittest.main()
