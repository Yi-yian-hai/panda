#!/usr/bin/env python3
"""Tests for deterministic generated and fixed industrial distractors."""

from pathlib import Path
import tempfile
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.distractors import (
    GeneratedBoxDescriptor,
    IndustrialModelDescriptor,
    build_box_sdf,
    load_industrial_whitelist,
    sample_generated_box,
    select_industrial_model,
)


class TestGeneratedDistractors(unittest.TestCase):

    def test_same_seed_is_deterministic_and_size_factors_are_exact(self):
        mcb_size = (0.20, 0.10, 0.08)

        for seed in range(100):
            first = sample_generated_box(seed, mcb_size)
            second = sample_generated_box(seed, mcb_size)

            self.assertEqual(first, second)
            self.assertGreaterEqual(first.size_m[0], 0.65 * mcb_size[0])
            self.assertLessEqual(first.size_m[0], 1.35 * mcb_size[0])
            self.assertGreaterEqual(first.size_m[1], 0.65 * mcb_size[1])
            self.assertLessEqual(first.size_m[1], 1.35 * mcb_size[1])
            self.assertGreaterEqual(first.size_m[2], 0.45 * mcb_size[2])
            self.assertLessEqual(first.size_m[2], 1.20 * mcb_size[2])

        self.assertEqual(
            {
                sample_generated_box(seed, mcb_size).family
                for seed in range(100)
            },
            {
                "dark_gray_module",
                "blue_enclosure",
                "white_terminal",
                "black_flat_controller",
            },
        )

    def test_box_sdf_contains_exact_name_collision_visual_and_size(self):
        descriptor = GeneratedBoxDescriptor(
            family="blue_enclosure",
            size_m=(0.12, 0.08, 0.05),
            rgba=(0.08, 0.22, 0.55, 1.0),
        )

        xml = build_box_sdf(
            "mcb_similar_box_17",
            descriptor,
        )
        root = ET.fromstring(xml)

        model = root.find("model")
        self.assertIsNotNone(model)
        self.assertEqual(
            model.attrib["name"],
            "mcb_similar_box_17",
        )
        self.assertIsNotNone(
            root.find(".//collision")
        )
        self.assertIsNotNone(
            root.find(".//visual")
        )

        sizes = [
            element.text.strip()
            for element in root.findall(".//box/size")
        ]
        self.assertEqual(
            sizes,
            ["0.12 0.08 0.05", "0.12 0.08 0.05"],
        )


class TestIndustrialWhitelist(unittest.TestCase):

    def create_model(self, root, name):
        path = Path(root) / "models" / name / "model.sdf"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            "<sdf version='1.6'><model name='x'/></sdf>\n",
            encoding="utf-8",
        )
        return path

    def write_yaml(self, root, records):
        path = Path(root) / "whitelist.yaml"
        path.write_text(
            yaml.safe_dump(
                {"models": records},
                sort_keys=False,
            ),
            encoding="utf-8",
        )
        return path

    def test_valid_whitelist_resolves_paths(self):
        with tempfile.TemporaryDirectory() as root:
            first = self.create_model(root, "battery")
            second = self.create_model(root, "sensor")
            config = self.write_yaml(
                root,
                [
                    {
                        "id": "battery",
                        "model_sdf": "models/battery/model.sdf",
                    },
                    {
                        "id": "sensor",
                        "model_sdf": "models/sensor/model.sdf",
                    },
                ],
            )

            models = load_industrial_whitelist(
                config,
                root,
            )

            self.assertEqual(
                models,
                (
                    IndustrialModelDescriptor(
                        "battery",
                        first.resolve(),
                    ),
                    IndustrialModelDescriptor(
                        "sensor",
                        second.resolve(),
                    ),
                ),
            )

    def test_duplicate_ids_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            self.create_model(root, "battery")
            config = self.write_yaml(
                root,
                [
                    {
                        "id": "duplicate",
                        "model_sdf": "models/battery/model.sdf",
                    },
                    {
                        "id": "duplicate",
                        "model_sdf": "models/battery/model.sdf",
                    },
                ],
            )

            with self.assertRaisesRegex(
                ValueError,
                "duplicate industrial model id",
            ):
                load_industrial_whitelist(config, root)

    def test_missing_model_path_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            config = self.write_yaml(
                root,
                [
                    {
                        "id": "missing",
                        "model_sdf": "models/missing/model.sdf",
                    },
                ],
            )

            with self.assertRaisesRegex(
                ValueError,
                "industrial model SDF does not exist",
            ):
                load_industrial_whitelist(config, root)

    def test_retry_rotates_only_within_whitelist(self):
        models = tuple(
            IndustrialModelDescriptor(
                name,
                Path("/tmp") / name / "model.sdf",
            )
            for name in ("a", "b", "c")
        )

        self.assertEqual(
            select_industrial_model(models, 1, 0),
            models[1],
        )
        self.assertEqual(
            select_industrial_model(models, 1, 1),
            models[2],
        )
        self.assertEqual(
            select_industrial_model(models, 1, 2),
            models[0],
        )
        self.assertEqual(
            select_industrial_model(models, 1, 3),
            models[1],
        )

        with self.assertRaisesRegex(
            ValueError,
            "industrial whitelist is empty",
        ):
            select_industrial_model((), 0, 0)


if __name__ == "__main__":
    unittest.main()
