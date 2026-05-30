import math
import unittest

from ardusub_test_env.ibvs_wrench_controller import (
    IBVSWrenchController,
    IBVSWrenchGains,
    TargetFeatures,
    compute_feature_error,
)
from ardusub_test_env.vision_apriltag import TagMeasurement
from ardusub_test_env.wrench import Wrench6D


class IBVSWrenchControllerTests(unittest.TestCase):
    def test_computes_normalized_feature_error(self):
        measurement = TagMeasurement(
            timestamp=1.0,
            tag_id=1,
            center_u=384.0,
            center_v=216.0,
            corners=[],
            area_px=3072.0,
            angle_rad=0.25,
            decision_margin=50.0,
        )
        target = TargetFeatures(
            center_u=320.0,
            center_v=240.0,
            area_ratio=0.04,
            angle_rad=0.0,
        )

        error = compute_feature_error(measurement, target, image_width=640, image_height=480)

        self.assertAlmostEqual(error.ex, 0.2)
        self.assertAlmostEqual(error.ey, -0.1)
        self.assertAlmostEqual(error.e_area, math.log(0.04 / 0.01))
        self.assertAlmostEqual(error.e_angle, 0.25)
        self.assertTrue(error.visible)

    def test_controller_outputs_all_six_wrench_components(self):
        gains = IBVSWrenchGains(
            fx_kp=0.3,
            fy_kp=0.2,
            fz_kp=0.4,
            mx_kp=0.5,
            my_kp=0.6,
            mz_kp=0.7,
        )
        controller = IBVSWrenchController(gains)
        measurement = TagMeasurement(
            timestamp=1.0,
            tag_id=1,
            center_u=384.0,
            center_v=216.0,
            corners=[],
            area_px=3072.0,
            angle_rad=0.25,
            decision_margin=50.0,
        )
        target = TargetFeatures(center_u=320.0, center_v=240.0, area_ratio=0.04)
        error = compute_feature_error(measurement, target, image_width=640, image_height=480)

        wrench = controller.update(error, dt=0.1)

        self.assertIsInstance(wrench, Wrench6D)
        self.assertAlmostEqual(wrench.fx, 0.3 * error.e_area)
        self.assertAlmostEqual(wrench.fy, 0.2 * error.ex)
        self.assertAlmostEqual(wrench.fz, 0.4 * error.ey)
        self.assertAlmostEqual(wrench.mx, 0.5 * error.e_angle)
        self.assertAlmostEqual(wrench.my, 0.6 * error.ey)
        self.assertAlmostEqual(wrench.mz, 0.7 * error.ex)

    def test_lost_target_decays_previous_wrench(self):
        controller = IBVSWrenchController(IBVSWrenchGains(fx_kp=1.0, lost_decay=0.5))
        visible_error = compute_feature_error(
            TagMeasurement(0.0, 1, 320.0, 240.0, [], 100.0, 0.0, 10.0),
            TargetFeatures(320.0, 240.0, area_ratio=0.04),
            image_width=640,
            image_height=480,
        )
        controller.update(visible_error, dt=0.1)

        lost_wrench = controller.update(visible_error.as_lost(), dt=0.1)

        self.assertAlmostEqual(lost_wrench.fx, controller.previous_wrench.fx)
        self.assertLess(abs(lost_wrench.fx), abs(visible_error.e_area))


if __name__ == "__main__":
    unittest.main()
