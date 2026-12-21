import unittest
from unittest.mock import Mock

import numpy as np
from lightnav_worker import BODY, Observations


class HistoryTests(unittest.TestCase):
    def test_default_keeps_episode(self):
        agent = Mock()
        observations = Observations(agent)
        observations.observe("left", np.arange(2))
        self.assertEqual(observations.observe("right", np.arange(2, 5)), 3)
        agent.reset.assert_called_once_with("", embodiment=BODY, camera="pinhole")
        self.assertEqual(agent.instruction, "right")
        self.assertEqual([call.args[0] for call in agent.observe.call_args_list], list(range(5)))

    def test_window_replays_latest_in_order(self):
        agent = Mock()
        observations = Observations(agent, 3)
        frames = np.arange(2).reshape(2, 1)
        self.assertEqual(observations.observe("first", frames), 2)
        frames.fill(9)
        agent.reset_mock()
        self.assertEqual(observations.observe("next", np.array([[2], [3]])), 3)
        agent.reset.assert_called_once_with("next", embodiment=BODY, camera="pinhole")
        self.assertEqual([int(x.args[0][0]) for x in agent.observe.call_args_list], [1, 2, 3])

    def test_single_frame_and_invalid_limit(self):
        agent = Mock()
        self.assertEqual(Observations(agent, 1).observe("go", np.arange(10)), 1)
        agent.observe.assert_called_once_with(9)
        with self.assertRaises(ValueError):
            Observations(agent, -1)


if __name__ == "__main__":
    unittest.main()
