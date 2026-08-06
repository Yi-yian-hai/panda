#!/usr/bin/env python3
"""Static contracts for completed Task 7B Gazebo scene handlers."""

from pathlib import Path
import ast
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

SOURCE_PATH = (
    Path(__file__).resolve().parents[1]
    / "vision"
    / "mcb_synthetic"
    / "generator_node.py"
)


def generator_class():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    classes = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.ClassDef)
        and node.name == "McbSyntheticGeneratorNode"
    ]
    if len(classes) != 1:
        raise AssertionError(
            "expected exactly one McbSyntheticGeneratorNode"
        )
    return classes[0]


def method(name):
    matches = [
        node
        for node in generator_class().body
        if isinstance(node, ast.FunctionDef)
        and node.name == name
    ]
    if len(matches) != 1:
        raise AssertionError(
            "expected one method: {0}".format(name)
        )
    return matches[0]



def called_functions(node):
    """Return names of functions called inside one AST node."""

    names = set()

    for item in ast.walk(node):
        if not isinstance(item, ast.Call):
            continue

        function = item.func

        if isinstance(function, ast.Name):
            names.add(function.id)
        elif isinstance(function, ast.Attribute):
            names.add(function.attr)

    return names


def method_source(name):
    source = SOURCE_PATH.read_text(encoding="utf-8")
    lines = source.splitlines()
    node = method(name)
    return "\n".join(lines[node.lineno - 1:node.end_lineno])


def called_names(name):
    result = set()
    for node in ast.walk(method(name)):
        if not isinstance(node, ast.Call):
            continue
        if isinstance(node.func, ast.Name):
            result.add(node.func.id)
        elif isinstance(node.func, ast.Attribute):
            result.add(node.func.attr)
    return result


class TestTask7BSceneHandlers(unittest.TestCase):

    def test_no_task7b_placeholder_remains(self):
        text = SOURCE_PATH.read_text(encoding="utf-8")
        for marker in (
            "EMPTY_SCENE_HANDLER_NOT_IMPLEMENTED",
            "INDUSTRIAL_CLUTTER_HANDLER_NOT_IMPLEMENTED",
            "SIMILAR_OBJECT_HANDLER_NOT_IMPLEMENTED",
        ):
            self.assertNotIn(marker, text)

    def test_negative_handlers_use_common_capture_contract(self):
        for name in (
            "_make_empty_scene_sample",
            "_make_industrial_clutter_sample",
            "_make_similar_object_sample",
        ):
            with self.subTest(name=name):
                self.assertIn(
                    "_capture_negative_sample",
                    called_names(name),
                )

    def test_clutter_and_similar_handlers_spawn_owned_entities(self):
        self.assertIn(
            "_spawn_dataset_entity",
            called_names("_make_industrial_clutter_sample"),
        )
        self.assertIn(
            "_spawn_dataset_entity",
            called_names("_make_similar_object_sample"),
        )

    def test_geometry_and_fixed_model_sources_are_both_present(self):
        source = method_source("_make_similar_object_sample")
        self.assertIn('"geometry"', source)
        self.assertIn('"industrial_model"', source)
        self.assertIn(
            "load_industrial_whitelist",
            called_names("_make_similar_object_sample"),
        )
        self.assertIn(
            "select_industrial_model",
            called_names("_make_similar_object_sample"),
        )

    def test_rgb_augmentation_is_applied_to_both_kinds(self):
        self.assertIn(
            "sample_augmentation",
            called_names("_make_positive_sample"),
        )
        self.assertIn(
            "sample_augmentation",
            called_names("_capture_negative_sample"),
        )
        self.assertIn(
            "apply_augmentation",
            called_names("_encode_images"),
        )

    def test_negative_payload_has_empty_label(self):
        source = method_source("_capture_negative_sample")
        compact = "".join(source.split())
        self.assertIn('label_line=""', compact)
        self.assertIn('sample_kind="hard_negative"', compact)

    def test_extreme_occlusion_uses_two_pass_depth_confirmation(self):
        calls = called_functions(
            method("_make_extreme_occlusion_sample")
        )
        for required in (
            "_spawn_target",
            "scene_changed",
            "wait",
            "depth_array_to_metres",
            "sample_extreme_occluders",
            "measure_depth_visibility",
            "validate_extreme_occlusion",
            "_capture_negative_sample",
        ):
            self.assertIn(required, calls)

        source = method_source(
            "_make_extreme_occlusion_sample"
        )
        self.assertNotIn(
            "EXTREME_OCCLUSION_REQUIRES_TWO_PASS",
            source,
        )
        self.assertIn(
            "captured_pair",
            source,
        )
        self.assertIn(
            "visibility_details",
            source,
        )

    def test_three_fixed_cleanup_slots_are_declared(self):
        run_source = method_source("run")
        self.assertIn(
            "DATASET_OCCLUDER_PREFIX + '2'",
            run_source,
        )


if __name__ == "__main__":
    unittest.main()
