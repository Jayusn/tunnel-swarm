"""Fixed-waypoint MINCO-S3 refit preserving physical derivatives at handover."""
import numpy as np
from minco_trajectory import (MincoTrajectory, coefficient_map, bernstein_map,
                              piece_norm_bounds, basis)


class MovingTrajectory:
    derivative = MincoTrajectory.derivative

    def __init__(self, guide, scene, velocity, acceleration, end_va=None, heads=None):
        boundary = np.vstack((guide.optimized_knots, velocity, acceleration))
        if end_va is not None:
            boundary = np.vstack((boundary, *end_va))
        # Retiming a polynomial directly changes its starting derivatives. Solve
        # the boundary equations anew for every trial, including the first span.
        for head in heads or (.55, 1., .35, 1.25):
            dt = guide.durations.copy()
            dt[0] *= head
            if end_va is not None:
                dt[-1] *= head
            for _ in range(7):
                coeff = (coefficient_map(dt, moving_start=True, moving_end=end_va is not None)@boundary).reshape(-1, 6, 3)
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


def splice(patch, original, index):
    """Append untouched polynomial pieces at the original knot, checking C2."""
    t = original.times[index]
    errors = [np.linalg.norm(patch.derivative(patch.total_time, d)-original.derivative(t, d))
              for d in range(3)]
    if max(errors) > 1e-6:
        raise ValueError('Discontinuous MINCO rejoin')
    patch.rejoin = dict(rejoin_s=float(t), patch_s=float(patch.total_time),
                        rejoin_errors=list(map(float, errors)))
    for attr in ('control_points', 'coefficients', 'durations'):
        setattr(patch, attr, np.concatenate((getattr(patch, attr), getattr(original, attr)[index:])))
    patch.times = np.r_[0., np.cumsum(patch.durations)]
    patch.total_time = patch.times[-1]
    samples = np.array([basis(u) for u in np.linspace(0, 1, 32)])
    patch.points = (samples@patch.coefficients).reshape(-1, 3)
    patch.velocity_bound = max(patch.velocity_bound, original.velocity_bound)
    patch.acceleration_bound = max(patch.acceleration_bound, original.acceleration_bound)
    return patch
