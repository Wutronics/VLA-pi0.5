from __future__ import annotations

import unittest

from scripts.evaluate.d3_cartesian_teleop_probe import extract_sample, summarize


class D3CartesianTeleopProbeTest(unittest.TestCase):
    def test_extracts_read_only_mapping_sample(self) -> None:
        payload = {
            "published_at_unix_s": 10.0,
            "collection": {"state": "TELEOP"},
            "exoskeleton": {
                "right_joint_raw_rad": [0.2] * 7,
                "right_action_rad": [0.1] * 7,
                "source_timestamp_s": 9.9,
                "telemetry_format_version": 3,
                "torso_quat_raw": [0.0, 0.0, 0.0, 1.0],
                "extra_quat_raw": [0.0, 0.0, 0.0, 1.0],
            },
            "robot": {
                "command_joint_rad": [0.2] * 7,
                "feedback_joint_rad": [0.19] * 7,
                "right_status": {"pose": [0.3, -0.2, -0.4, 0.0, 0.0, 0.0, 1.0]},
            },
        }
        sample = extract_sample(payload, "x")
        self.assertIsNotNone(sample)
        assert sample is not None
        self.assertEqual(sample["label"], "x")
        self.assertEqual(sample["exo_joint_space"], "qnbot_raw_encoder")
        self.assertEqual(sample["exo_right_joint_rad"], [0.2] * 7)
        self.assertEqual(sample["exo_right_action_rad"], [0.1] * 7)
        self.assertEqual(sample["exo_telemetry_format_version"], 3)
        self.assertEqual(sample["d3_cart_pose_xyz_xyzw"][:3], [0.3, -0.2, -0.4])

    def test_rejects_incomplete_payload_and_summarizes_range(self) -> None:
        self.assertIsNone(extract_sample({}, "idle"))
        rows = []
        for timestamp, x in ((1.0, 0.1), (1.1, 0.4)):
            rows.append(
                {
                    "published_at_unix_s": timestamp,
                    "collection_state": "TELEOP",
                    "exo_telemetry_format_version": 2,
                    "exo_torso_quat_raw": [0.0, 0.0, 0.0, 1.0],
                    "exo_extra_quat_raw": None,
                    "d3_cart_pose_xyz_xyzw": [x, 0.2, -0.3, 0.0, 0.0, 0.0, 1.0],
                }
            )
        result = summarize(rows)
        self.assertEqual(result["sample_count"], 2)
        self.assertAlmostEqual(result["effective_hz"], 10.0)
        self.assertAlmostEqual(result["d3_position_range_m"][0], 0.3)
        self.assertTrue(result["torso_imu_available"])
        self.assertFalse(result["extra_imu_available"])


if __name__ == "__main__":
    unittest.main()
