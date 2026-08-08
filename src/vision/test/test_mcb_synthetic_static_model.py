#!/usr/bin/env python3
"""Phase 2 checks for the isolated static dataset MCB model."""

from pathlib import Path
import xml.etree.ElementTree as ET
import unittest


ROOT = Path(__file__).resolve().parents[2] / 'conveyor_belt_sim/models'


class TestDatasetStaticModel(unittest.TestCase):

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
