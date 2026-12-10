import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import adaptive_source_rim_20261115 as source_rim
from continuous_turntable import rim_observation_valid
from source_processing_1280 import SourceRim1280, to_calibrated, to_small
from turntable_detector import CircleFit


class AdaptiveSourceRimTests(unittest.TestCase):
    def setUp(self):
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary_directory.cleanup)
        self.config_path = Path(self.temporary_directory.name) / "rim.json"
        self.config_path.write_text("{}", encoding="ascii")
        self.profile = {
            "reference_center_px": [500.0, 400.0],
            "response_px_per_command_mm": [[1.0, 0.0], [0.0, 1.0]],
            "scale_mm_per_px": 1.0,
            "position_tolerance_mm": 10.0,
            "profile_id": "test",
        }
        self.frame = np.zeros((1080, 1920, 3), dtype=np.uint8)

    @patch.object(source_rim, "load_turntable_detector_config", return_value=object())
    @patch.object(source_rim, "TurntableDetector")
    def test_uses_stable_detector_center(self, detector_class, _load_config):
        detector = detector_class.return_value
        detector.detect.return_value = SimpleNamespace(
            detected=True,
            stable=True,
            center_x_px=510.0,
            center_y_px=420.0,
            radius_px=600.0,
            fit_rms_px=4.5,
            tracking_mode="local",
        )
        adapter = source_rim.AdaptiveSourceRim(self.profile, self.config_path)

        observation = adapter.estimate(self.frame)

        self.assertEqual(observation["center_px"], [511.0, 421.0])
        self.assertEqual(observation["fit_rms_px"], 4.5)
        self.assertTrue(observation["stable"])
        self.assertFalse(observation["raw_current_frame"])
        self.assertTrue(observation["temporal_filter_used"])

    @patch.object(source_rim, "load_turntable_detector_config", return_value=object())
    @patch.object(source_rim, "TurntableDetector")
    def test_rejects_unstable_detector_center(self, detector_class, _load_config):
        detector = detector_class.return_value
        detector.detect.return_value = SimpleNamespace(
            detected=True,
            stable=False,
            detail="累计稳定帧 3/5",
        )
        adapter = source_rim.AdaptiveSourceRim(self.profile, self.config_path)

        with self.assertRaisesRegex(ValueError, "3/5"):
            adapter.estimate(self.frame)


class SourceRim1280Tests(unittest.TestCase):
    def setUp(self):
        project = Path(__file__).resolve().parents[1]
        import json
        self.profile = json.loads((project / "body-profile.json").read_text(encoding="utf-8"))
        self.adapter = SourceRim1280(self.profile, project / "rim-detector.json")
        self.frame = np.zeros((960, 1280, 3), dtype=np.uint8)
        self.fit_center = to_small([980.0, 400.0])

    def attach_fit(self, offset_px, rms_px=3.0):
        import time
        fit = CircleFit(True, self.fit_center[0] + offset_px,
                        self.fit_center[1], 400.0, 180.0, rms_px, 0.8)
        detector = self.adapter.detector
        detector.detect = lambda _frame: detector._accepted(
            time.perf_counter(), fit, "local")

    def test_live_1280_adapter_waits_for_stable_median_center(self):
        for offset in range(4):
            self.attach_fit(offset)
            with self.assertRaises(ValueError):
                self.adapter.estimate(self.frame)

        self.attach_fit(4)
        observation = self.adapter.estimate(self.frame)

        self.assertTrue(observation["stable"])
        self.assertFalse(observation["raw_current_frame"])
        self.assertTrue(observation["temporal_filter_used"])
        expected_center = to_calibrated(self.fit_center + [2.0, 0.0]) + 1.0
        np.testing.assert_allclose(observation["center_px"], expected_center)

    def test_live_1280_adapter_keeps_raw_rms_inside_existing_gate(self):
        for offset in range(4):
            self.attach_fit(offset, rms_px=3.0)
            with self.assertRaises(ValueError):
                self.adapter.estimate(self.frame)
        self.attach_fit(4, rms_px=3.4)

        observation = self.adapter.estimate(self.frame)

        self.assertGreater(observation["fit_rms_px"], 5.0)
        self.assertFalse(rim_observation_valid(observation, 5.0))


if __name__ == "__main__":
    unittest.main()
