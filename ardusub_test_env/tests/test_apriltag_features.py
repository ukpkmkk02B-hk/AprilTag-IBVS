import math
import unittest

from ardusub_test_env.vision_apriltag import (
    corners_to_measurement,
    polygon_area,
    tag_angle_from_corners,
)


class AprilTagFeatureTests(unittest.TestCase):
    def test_computes_area_center_and_angle_from_corners(self):
        corners = [(10.0, 20.0), (30.0, 20.0), (30.0, 40.0), (10.0, 40.0)]

        measurement = corners_to_measurement(
            tag_id=7,
            corners=corners,
            timestamp=12.5,
            decision_margin=83.0,
        )

        self.assertEqual(measurement.tag_id, 7)
        self.assertEqual(measurement.center_u, 20.0)
        self.assertEqual(measurement.center_v, 30.0)
        self.assertEqual(measurement.area_px, 400.0)
        self.assertAlmostEqual(measurement.angle_rad, 0.0)
        self.assertEqual(measurement.timestamp, 12.5)
        self.assertEqual(measurement.decision_margin, 83.0)

    def test_polygon_area_is_positive_for_clockwise_or_counterclockwise(self):
        clockwise = [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0), (2.0, 0.0)]
        counterclockwise = list(reversed(clockwise))

        self.assertEqual(polygon_area(clockwise), 4.0)
        self.assertEqual(polygon_area(counterclockwise), 4.0)

    def test_tag_angle_uses_top_edge_direction(self):
        corners = [(0.0, 0.0), (1.0, 1.0), (1.0, 2.0), (0.0, 1.0)]

        self.assertAlmostEqual(tag_angle_from_corners(corners), math.pi / 4)


if __name__ == "__main__":
    unittest.main()
