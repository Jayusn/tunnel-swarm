"""Independent 10 Hz obstacle observations. Linear motion between frames."""
from collections import namedtuple

import numpy as np

CASES = ('clear', 'crossing', 'opposite', 'accelerate', 'stop', 'turn', 'leave',
         'offset', 'multi', 'successive', 'random', 'blocked', 'circle')
DT = .1
# Keep the (centre, bounding dimensions) interface for the legacy box planner.
Sphere = namedtuple('Sphere', 'center size')


def orbit(t):
    angle = 1.2 + 2*np.pi*(t-6.)/10.
    return [1.6+.75*np.cos(angle), .95+.75*np.sin(angle), 1.05]


def observations(case, seed):
    if case not in CASES:
        raise ValueError(case)
    rng = np.random.default_rng(seed)
    # Ground truth uses only fixed world coordinates, never a planner's trajectory.
    normal = np.array([-1., 0.])
    centre = np.array([1.56, 1.53])
    velocity = .48*normal
    random_xy = centre - 5.1*velocity
    for tick in range(651):
        t = tick*DT
        xy = centre + velocity*(t-5.1)
        if case == 'circle':
            yield {0: Sphere(orbit(t), [.24]*3)}
            continue
        if case == 'clear':
            yield {}
            continue
        if case == 'blocked':
            yield {0: ([1.65, 2., .75], [.3, 8., 1.5])} if t >= 1. else {}
            continue
        if case == 'offset':
            xy += 3.4*velocity
        elif case == 'leave':
            xy -= 2*velocity*max(0., t-1.85)
        elif case == 'stop':
            xy -= velocity*max(0., t-4.95)
        elif case == 'accelerate':
            u = np.clip(t-1., 0., 4.)
            xy = centre + normal*(.3*(t-5.1)+.08*(u*(2*(t-1.)-u)-4.*(2*4.1-4.)))
        elif case == 'opposite':
            xy = np.array([3.38, 3.26]) - np.array([.24, .27])*np.clip(t-10.7,-4.,2.)
        elif case == 'turn':
            u = max(t-1.5, 0.)
            angle = min(1.6, u*1.6)
            tangent = np.array([normal[1], -normal[0]])
            xy += .48*(normal*(np.sin(angle)/1.6-u)+tangent*(1-np.cos(angle))/1.6
                       +max(0., u-1.)*(normal*np.cos(angle)+tangent*np.sin(angle)))
        elif case == 'random':
            if tick and tick % 6 == 0:
                velocity = np.clip(velocity+rng.normal(0., .07, 2), -.65, .65)
            xy = np.clip(random_xy, [-.45,1.45], [4.05,1.82])
            random_xy += DT*velocity
        xy = np.clip(xy, [-.45,1.45], [4.05,3.55])
        boxes = {0: ([*xy, .4], [.2, .2, .8])}
        if case in ('multi', 'successive'):
            second = np.array([3.38, 3.35]) - .27*normal*(t-12.8)
            if case == 'multi' or t >= 8.:
                boxes[1] = ([*np.clip(second, -.45, 4.85), .4], [.2, .2, .8])
        yield boxes
