import unittest

from ardusub_test_env.track_runner import TrackRuntimeState, TrackStatus


class TrackRunnerStateTests(unittest.TestCase):
    def test_transitions_from_tracking_to_predicting_to_recovering(self):
        state = TrackRuntimeState(predict_timeout_s=0.5, recover_timeout_s=2.0)

        self.assertEqual(state.update(visible=True, now_s=10.0), TrackStatus.TRACKING)
        self.assertEqual(state.update(visible=False, now_s=10.25), TrackStatus.PREDICTING)
        self.assertEqual(state.update(visible=False, now_s=11.0), TrackStatus.RECOVERING)

    def test_starts_detecting_before_first_detection(self):
        state = TrackRuntimeState(predict_timeout_s=0.5, recover_timeout_s=2.0)

        self.assertEqual(state.update(visible=False, now_s=10.0), TrackStatus.DETECTING)


if __name__ == "__main__":
    unittest.main()
