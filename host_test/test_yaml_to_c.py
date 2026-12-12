import json
import os
import tempfile
import unittest

from tools.yaml_to_c import compile_scene


class SceneCompilerTests(unittest.TestCase):
    def compile_document(self, document):
        with tempfile.TemporaryDirectory() as directory:
            source = os.path.join(directory, "scene.yaml")
            output = os.path.join(directory, "scene.h")
            with open(source, "w", encoding="utf-8") as scene_file:
                json.dump(document, scene_file)
            compile_scene(source, output, "test_scene", False, False)
            with open(output, "r", encoding="utf-8") as header_file:
                return header_file.read()

    def test_new_layer_fixture_generates_all_types(self):
        with tempfile.TemporaryDirectory() as directory:
            output = os.path.join(directory, "scene.h")
            compile_scene("host_test/hybrid_new_layers.yaml", output, "test_scene", False, False)
            with open(output, "r", encoding="utf-8") as header_file:
                header = header_file.read()
        self.assertIn("POLLUX_HYBRID_SCENE_ABI_VERSION 2u", header)
        self.assertIn("POLLUX_PRIM_VOLUME_PAIR", header)
        self.assertIn("POLLUX_PRIM_POSTPROC_LAYER", header)
        self.assertIn("POLLUX_POSTPROC_SCREEN", header)

    def test_nested_expression_is_rejected(self):
        document = {
            "primitives": [{
                "type": "convex_poly",
                "vertices": [
                    {"x": 0, "x_expr": "time", "y": 0, "z": 0},
                    {"x": 1, "y": 0, "z": 0},
                    {"x": 0, "y": 1, "z": 0},
                ],
            }],
        }
        with self.assertRaisesRegex(ValueError, r"primitives\[0\]\.vertices\[0\]\.x_expr"):
            self.compile_document(document)

    def test_short_volume_bitplane_is_rejected(self):
        document = {
            "primitives": [{
                "type": "volume_pair",
                "w": 2,
                "h": 2,
                "slices": [
                    {"origin": [0, 0, 0], "normal": [0, 0, 1], "axis_u": [1, 0, 0],
                     "axis_v": [0, 1, 0], "bitplanes_hex": "000000"},
                    {"origin": [0, 0, 0], "normal": [0, 1, 0], "axis_u": [1, 0, 0],
                     "axis_v": [0, 0, 1], "bitplanes_hex": "00000000"},
                ],
            }],
        }
        with self.assertRaisesRegex(ValueError, r"slices\[0\]\.bitplanes_hex"):
            self.compile_document(document)


if __name__ == "__main__":
    unittest.main()
