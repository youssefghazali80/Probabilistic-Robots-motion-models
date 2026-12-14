import unittest
import numpy as np
from ex3 import (evaluate_sample_odometry, inverse_motion_model, probability_density,
                 sample_motion_model)


class MotionModelChecks(unittest.TestCase):
    def test_inverse_motion(self):
        r1, t, r2 = inverse_motion_model([0, 0, 0], [4, 3, 0])
        np.testing.assert_allclose([r1, t, r2], [np.arctan2(3, 4), 5, -np.arctan2(3, 4)])

    def test_in_place_turn(self):
        np.testing.assert_allclose(inverse_motion_model([1, 2, 0.5], [1, 2, 1.0]),
                                   [0., 0., 0.5])

    def test_zero_noise_and_nonzero_heading(self):
        pose = sample_motion_model([2, 3, np.pi / 2], [[0, 0, 0], [1, 0, 0]], [0]*4)
        np.testing.assert_allclose(pose, [2, 4, np.pi / 2], atol=1e-12)

    def test_trajectory_preserves_initial_heading(self):
        odometry = np.array([[0, 0, 0], [1, 0, 0]])
        truth, estimate = evaluate_sample_odometry([0]*4, [2, 3, np.pi / 2], odometry, ret=True)
        np.testing.assert_allclose(truth, estimate, atol=1e-10)

    def test_gaussian_at_zero(self):
        self.assertAlmostEqual(probability_density(0, 1), 1 / np.sqrt(2 * np.pi))


if __name__ == "__main__":
    unittest.main()
