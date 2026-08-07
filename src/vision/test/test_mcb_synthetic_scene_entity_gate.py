#!/usr/bin/env python3
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

VISION_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION_ROOT))

from vision.mcb_synthetic import generator_node  # noqa: E402


SCENE_GATE = getattr(
    generator_node,
    "validate_required_scene_entities",
    None,
)
DEFAULT_ENTITIES = getattr(
    generator_node,
    "DEFAULT_REQUIRED_SCENE_ENTITIES",
    None,
)


class TestRequiredSceneEntityGate(unittest.TestCase):

    def require_gate(self):
        self.assertIsNotNone(
            SCENE_GATE,
            "validate_required_scene_entities is missing",
        )
        return SCENE_GATE

    def test_all_required_entities_are_accepted_in_order(self):
        gate = self.require_gate()
        calls = []

        def query(name):
            calls.append(name)
            return SimpleNamespace(success=True)

        required = (
            "conveyor_infeed",
            "conveyor_buffer",
            "camera",
        )

        result = gate(required, query)

        self.assertEqual(result, required)
        self.assertEqual(calls, list(required))

    def test_all_missing_entities_are_reported(self):
        gate = self.require_gate()

        states = {
            "conveyor_infeed": True,
            "conveyor_buffer": False,
            "conveyor_outfeed": False,
        }

        with self.assertRaises(
            generator_node.GenerationError
        ) as context:
            gate(
                tuple(states),
                lambda name: SimpleNamespace(
                    success=states[name]
                ),
            )

        self.assertEqual(
            context.exception.reason,
            "SCENE_INCOMPLETE",
        )
        self.assertEqual(
            context.exception.detail,
            "conveyor_buffer,conveyor_outfeed",
        )

    def test_empty_required_entity_list_fails_closed(self):
        gate = self.require_gate()

        with self.assertRaises(
            generator_node.GenerationError
        ) as context:
            gate((), lambda unused_name: None)

        self.assertEqual(
            context.exception.reason,
            "REQUIRED_SCENE_ENTITIES_EMPTY",
        )

    def test_generator_wires_default_parameter_and_attempt_gate(self):
        self.assertEqual(
            DEFAULT_ENTITIES,
            (
                "dg_transfer_conveyor_infeed",
                "dg_transfer_conveyor_buffer",
                "dg_transfer_conveyor_outfeed",
                "dg_shared_assembly_station",
                "dg_robot3_overhead_rgbd_camera",
            ),
        )

        source = (
            VISION_ROOT
            / "vision"
            / "mcb_synthetic"
            / "generator_node.py"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "'required_scene_entities': "
            "list(DEFAULT_REQUIRED_SCENE_ENTITIES)",
            source,
        )

        loop_index = source.index(
            "for attempt in range("
        )
        gate_index = source.index(
            "validate_required_scene_entities(",
            loop_index,
        )
        handler_index = source.index(
            "handler(",
            gate_index,
        )

        self.assertLess(gate_index, handler_index)
        self.assertIn(
            ") == 'SCENE_INCOMPLETE':",
            source,
        )


    def test_scene_gate_uses_read_only_scene_query(self):
        source = (
            VISION_ROOT
            / "vision"
            / "mcb_synthetic"
            / "generator_node.py"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "def _query_scene_entity(self, entity_name):",
            source,
        )

        dataset_start = source.index(
            "def _query_entity(self, entity_name):"
        )
        scene_start = source.index(
            "def _query_scene_entity(self, entity_name):"
        )
        pose_start = source.index(
            "def _pose_message(self, scene_pose):"
        )

        dataset_query = source[
            dataset_start:scene_start
        ]
        scene_query = source[
            scene_start:pose_start
        ]

        self.assertIn(
            "require_dataset_entity_name",
            dataset_query,
        )
        self.assertNotIn(
            "require_dataset_entity_name",
            scene_query,
        )

        loop_start = source.index(
            "for attempt in range("
        )
        gate_start = source.index(
            "validate_required_scene_entities(",
            loop_start,
        )
        handler_start = source.index(
            "outputs.append(",
            gate_start,
        )
        gate_call = source[gate_start:handler_start]

        self.assertIn(
            "self._query_scene_entity",
            gate_call,
        )
        self.assertNotIn(
            "self._query_entity,",
            gate_call,
        )


if __name__ == "__main__":
    unittest.main()
