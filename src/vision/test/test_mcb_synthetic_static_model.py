#!/usr/bin/env python3
"""Phase 2 checks for the isolated static dataset MCB model."""

from pathlib import Path
import xml.etree.ElementTree as ET
import unittest
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vision.workpiece_profile import load_workpiece_catalog
from vision.mcb_synthetic.model_geometry import load_box_geometry


ROOT = Path(__file__).resolve().parents[2] / 'conveyor_belt_sim/models'


class TestDatasetStaticModel(unittest.TestCase):

    def test_legacy_profile_dimensions_equal_authoritative_collision(self):
        profile = load_workpiece_catalog(Path(__file__).resolve().parents[1] / "config/workpiece_catalog.yaml").get("dg_mcb_2p_dataset_static")
        geometry = load_box_geometry(ROOT / "dg_mcb_2p_dataset_static/model.sdf", "main_collision")
        semantic = profile.geometry.semantic_dimensions_m
        self.assertEqual((semantic.width, semantic.length, semantic.height), geometry.size_m)

    def test_dataset_model_is_static_independent_and_geometrically_equal(self):
        production = ET.parse(ROOT / 'dg_mcb_2p/model.sdf').getroot()
        dataset = ET.parse(ROOT / 'dg_mcb_2p_dataset_static/model.sdf').getroot()
        dataset_model = dataset.find('model')
        self.assertEqual(dataset_model.get('name'), 'dg_mcb_2p_dataset_static')
        self.assertEqual(dataset_model.findtext('static').strip(), 'true')
        self.assertEqual(
            production.findtext('.//collision[@name="main_collision"]/geometry/box/size').split(),
            dataset.findtext('.//collision[@name="main_collision"]/geometry/box/size').split(),
        )
        self.assertEqual(
            production.findtext('.//collision[@name="main_collision"]/pose').split(),
            dataset.findtext('.//collision[@name="main_collision"]/pose').split(),
        )


if __name__ == '__main__':
    unittest.main()
