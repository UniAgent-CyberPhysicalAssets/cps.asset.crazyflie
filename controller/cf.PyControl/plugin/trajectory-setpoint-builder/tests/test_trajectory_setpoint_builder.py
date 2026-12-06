import math
import tempfile
import unittest
from pathlib import Path

from trajectory_setpoint_builder import TrajectorySetpointBuilder as Builder


ROOT = Path(__file__).resolve().parents[1]
SPACE_YAML = ROOT / "space_cyberzoo.yaml"


class TestTrajectorySetpointBuilder(unittest.TestCase):
    def test_load_space_yaml(self):
        space = Builder.load_space_yaml(SPACE_YAML)
        self.assertEqual(space["home"], {"x": 0.0, "y": 0.0, "z": 0.0})
        self.assertEqual(space["range"], {"x": 2.0, "y": 2.0, "z": 1.0})

    def test_build_square_includes_takeoff_pattern_and_landing(self):
        points = Builder.build_from_yaml(SPACE_YAML, ["square"])
        self.assertEqual(len(points), 8)  # 1 takeoff + 5 square + 2 landing
        self.assertEqual(points[0], (0.0, 0.0, 1.0, 0.0))
        self.assertEqual(points[1], (-2.0, -2.0, 1.0, 0.0))
        self.assertEqual(points[-2], (0.0, 0.0, 1.0, 0.0))
        self.assertEqual(points[-1], (0.0, 0.0, 0.0, 0.0))

    def test_build_multiple_patterns_in_order(self):
        points = Builder.build_from_yaml(SPACE_YAML, ["triangle", "square"])
        self.assertEqual(len(points), 1 + 4 + 5 + 2)
        self.assertEqual(points[1], (2.0, 0.0, 1.0, 0.0))
        self.assertEqual(points[5], (-2.0, -2.0, 1.0, 0.0))

    def test_nothing_preserves_source_sentinel(self):
        self.assertIsNone(Builder.build_from_yaml(SPACE_YAML, ["nothing"]))

    def test_random_pattern_is_repeatable_when_seeded(self):
        first = Builder.build_from_yaml(SPACE_YAML, ["random"], random_seed=42)
        second = Builder.build_from_yaml(SPACE_YAML, ["random"], random_seed=42)
        self.assertEqual(first, second)

    def test_scan_is_serpentine(self):
        points = Builder.scan_area((0, 1), (0, 1), 0.5, 1.0)
        self.assertEqual(
            points,
            [
                (0.0, 0.0, 1.0, 0.0), (0.0, 1.0, 1.0, 0.0),
                (0.5, 1.0, 1.0, 0.0), (0.5, 0.0, 1.0, 0.0),
                (1.0, 0.0, 1.0, 0.0), (1.0, 1.0, 1.0, 0.0),
            ],
        )

    def test_rejects_unknown_pattern(self):
        with self.assertRaisesRegex(ValueError, "Unknown trajectory"):
            Builder.build_from_yaml(SPACE_YAML, ["circle"])

    def test_rejects_invalid_space_config(self):
        with self.assertRaisesRegex(ValueError, "range.x.*must be > 0"):
            Builder.build(["square"], {
                "home": {"x": 0, "y": 0, "z": 0},
                "range": {"x": 0, "y": 2, "z": 1},
            })

    def test_rejects_missing_yaml_keys(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "bad.yaml"
            path.write_text("home:\n  x: 0\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "missing 'home.y'"):
                Builder.load_space_yaml(path)

    def test_polygon_is_closed(self):
        points = Builder.xy_polygon(1, 2, 8, 0.5, 1, 30)
        self.assertEqual(len(points), 9)
        self.assertEqual(points[0], points[-1])
        self.assertAlmostEqual(math.hypot(points[0][0] - 1, points[0][1] - 2), 0.5)


if __name__ == "__main__":
    unittest.main()
