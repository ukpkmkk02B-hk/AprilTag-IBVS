import importlib.util
import sys
import types
import unittest
from pathlib import Path


def load_test_runner():
    fake_pymavlink = types.ModuleType("pymavlink")
    fake_pymavlink.mavutil = types.SimpleNamespace(
        mavlink=types.SimpleNamespace(
            MAV_MODE_FLAG_SAFETY_ARMED=128,
            MAV_CMD_COMPONENT_ARM_DISARM=400,
        ),
        mavlink_connection=lambda *_args, **_kwargs: None,
    )
    sys.modules["pymavlink"] = fake_pymavlink

    module_path = Path(__file__).resolve().parents[1] / "test_runner.py"
    spec = importlib.util.spec_from_file_location("test_runner_under_test", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Wrench6DMappingTests(unittest.TestCase):
    def test_maps_clamped_wrench_to_rc_channels(self):
        module = load_test_runner()
        wrench = module.Wrench6D(
            fx=2.0,
            fy=-2.0,
            fz=0.25,
            mx=-0.25,
            my=0.5,
            mz=-0.5,
        )

        channels = module.wrench6d_to_rc_channels(wrench, channel_span=400)

        self.assertEqual(channels, (1100, 1900, 1600, 1300, 1400, 1700, 0, 0))


if __name__ == "__main__":
    unittest.main()
