"""Fixed-waypoint MINCO-S3 refit preserving physical derivatives at handover."""
import numpy as np
from minco_trajectory import (MincoTrajectory, coefficient_map, bernstein_map,
                              piece_norm_bounds, basis)


class MovingTrajectory:
    derivative = MincoTrajectory.derivative

    def __init__(self, guide, scene, velocity, acceleration):
        boundary = np.vstack((guide.optimized_knots, velocity, acceleration))
        # Retiming a polynomial directly changes its starting derivatives. Solve
        # the boundary equations anew for every trial, including the first span.
        for head in (.55, 1., .35, 1.25):
            dt = guide.durations.copy()
            dt[0] *= head
            for _ in range(7):
                coeff = (coefficient_map(dt, moving_start=True)@boundary).reshape(-1, 6, 3)
                controls = bernstein_map()@coeff
                if not np.isfinite(controls).all():
                    continue
                v = 5*np.diff(controls, axis=1)/dt[:, None, None]
                a = 4*np.diff(v, axis=1)/dt[:, None, None]
                speeds = piece_norm_bounds(v)
                climb = piece_norm_bounds(v[:, :, 2:])
                accel = piece_norm_bounds(a)
                need = np.maximum.reduce((speeds/.2, climb/scene.vertical_limit, np.sqrt(accel/.8)))
                if need.max() > 1.:
                    # Increase only overloaded spans, preserving timing elsewhere.
                    dt *= np.where(need > 1., np.minimum(need*1.015, 1.35), 1.)
                    continue
                if not all(scene.certified(c) for c in controls):
                    break
                self.acceleration_bound = accel.max()
                self.velocity_bound = speeds.max()
                self.coefficients, self.control_points = coeff, controls
                self.durations = dt
                self.times = np.r_[0., np.cumsum(dt)]
                self.total_time = self.times[-1]
                samples = np.array([basis(u) for u in np.linspace(0, 1, 32)])
                self.points = (samples@coeff).reshape(-1, 3)
                return
        raise ValueError('No certified moving-start MINCO timing')
