import unittest

from ardusub_test_env.wrench import Wrench6D, wrench6d_to_rc_channels


class Wrench6DMappingTests(unittest.TestCase):
    def test_maps_clamped_wrench_to_rc_channels(self):
        wrench = Wrench6D(
            fx=2.0,
            fy=-2.0,
            fz=0.25,
            mx=-0.25,
            my=0.5,
            mz=-0.5,
        )

        channels = wrench6d_to_rc_channels(wrench, channel_span=400)

        self.assertEqual(channels, (1100, 1900, 1600, 1300, 1400, 1700, 0, 0))


if __name__ == "__main__":
    unittest.main()
