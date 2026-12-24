#!/usr/bin/env python3
"""Offline SUPER order, timing, heartbeat and command-bridge checks."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from diff_online import Curve
from super_online import position_segment


def native():
    # x(t) = .001*t^7 on the first piece, linear on the second.
    return SimpleNamespace(type=3, POSITION_TRAJ=2, start_WT_pos=123, trajectory_id=9,
                           order_pos=7, piece_num_pos=2, time_pos=[1., 2.],
                           coef_pos_x=[.001]+[0.]*7+[0.]*6+[.007, .001],
                           coef_pos_y=[0.]*16, coef_pos_z=([0.]*7+[.5])*2)


class SuperOnlineTest(unittest.TestCase):
    def test_physical_time_and_derivatives(self):
        msg = position_segment(native())
        curve = Curve(msg, degree=7)
        self.assertEqual(curve.start, 123)
        for k, factor in enumerate([1, 7, 42, 210]):
            self.assertAlmostEqual(curve.sample(.7, k)[0], factor*.001*.7**(7-k))
        np.testing.assert_allclose(curve.sample(2.5), [.0115, 0., .5])
        np.testing.assert_allclose(curve.sample(3., 1), 0.)
        np.testing.assert_allclose(curve.limits, [.007, 0., .042], atol=1.e-10)

    def test_heartbeat_and_shape(self):
        m = native()
        m.type = 1
        self.assertIsNone(position_segment(m))
        m.type, m.piece_num_pos = 3, 1
        with self.assertRaises(ValueError):
            position_segment(m)
        m = native()
        m.coef_pos_z.pop()
        with self.assertRaises(ValueError):
            Curve(position_segment(m), degree=7)

    def test_preview_only(self):
        m = native()
        m.coef_pos_z[-2] = .16
        self.assertTrue(Curve(position_segment(m), preview=True, degree=7).violation)
        with self.assertRaises(ValueError):
            Curve(position_segment(m), degree=7)
        m.coef_pos_z[-2] = float('nan')
        with self.assertRaises(ValueError):
            Curve(position_segment(m), preview=True, degree=7)


if __name__ == '__main__':
    unittest.main()
