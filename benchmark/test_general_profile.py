"""Regression tests for the raw general workload profile reader."""
import unittest

from run_axial_windows import general_profile


class GeneralProfileTests(unittest.TestCase):
    def test_headerless_trace_preserves_first_frame(self):
        # Hundred-frame joint benchmark; first frame is genuinely slower.
        trace = "100 1 2 3 4 5 6\n" + "1 0 0 0 0 0 0\n" * 94 + "20 0 0 0 0 0 0\n" * 5
        result = general_profile(trace, "joint_grid")
        self.assertEqual(result["frame_count"], 100)
        self.assertEqual(result["first_frame_us"], 100000)
        self.assertEqual(result["median_all_us"], 1000)
        self.assertEqual(result["p95_us"], 1000)
        self.assertEqual(result["p95_all_us"], 20000)
        self.assertEqual(result["phase_total_ms"]["step"], 294)
        self.assertEqual(result["phase_total_ms"]["collide"], 2)

    def test_incomplete_or_invalid_trace_rejected(self):
        for row, count in (("1 0 0 0 0 0 0\n", 99), ("1 0 0 0 0 0\n", 100),
                           ("nan 0 0 0 0 0 0\n", 100), ("1 0 0 0 0 0 -1\n", 100)):
            with self.subTest(row=row, count=count), self.assertRaises(ValueError):
                general_profile(row * count, "joint_grid")


if __name__ == "__main__":
    unittest.main()
