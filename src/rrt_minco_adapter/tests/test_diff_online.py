#!/usr/bin/env python3
"""No master, sensors or flight controller required."""
from pathlib import Path
import sys
import unittest

import numpy as np
from traj_utils.msg import PolyTraj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from diff_online import Curve


def line(vx=.4, vz=.05):
    return PolyTraj(order=5, duration=[2., 1.],
                    coef_x=[0., 0., 0., 0., vx, 0., 0., 0., 0., 0., vx, 2*vx],
                    coef_y=[0.]*12,
                    coef_z=[0., 0., 0., 0., vz, .5, 0., 0., 0., 0., vz, .5+2*vz])


class DiffOnlineTest(unittest.TestCase):
    def test_xyz_local_time(self):
        curve = Curve(line())
        np.testing.assert_allclose(curve.sample(2.5), [1., 0., .625])
        np.testing.assert_allclose(curve.sample(1., 1), [.4, 0., .05])
        np.testing.assert_allclose(curve.sample(4., 1), 0.)

    def test_bounds(self):
        for msg in [line(.51, 0.), line(0., .16), line(0., -.05), line(float('nan'))]:
            with self.assertRaises(ValueError):
                Curve(msg)

    def test_observation_only(self):
        self.assertTrue(Curve(line(0., .16), preview=True).violation)
        self.assertTrue(Curve(line(0., 0.)).hold)
        with self.assertRaises(ValueError):
            Curve(line(float('nan')), preview=True)

    def test_invalid_piece(self):
        msg = line()
        msg.duration[1] = 0.
        with self.assertRaises(ValueError):
            Curve(msg)


if __name__ == '__main__':
    unittest.main()
