"""Independent 10 Hz obstacle observations. Linear motion between frames."""
from collections import namedtuple

import numpy as np
from scipy.special import ellipj

CASES = ('clear', 'crossing', 'opposite', 'accelerate', 'stop', 'turn', 'leave',
         'offset', 'multi', 'successive', 'random', 'blocked', 'circle', 'circles', 'pendulum', 'mixed6', 'mixed8')
DT = .1
# Keep the (centre, bounding dimensions) interface for the legacy box planner.
Sphere = namedtuple('Sphere', 'center size')


Pendulum = namedtuple('Pendulum', 'center size pivot')
# x, y, z, radius, signed period, angle at reference time, reference time
ORBITS = ((1.6,.95,1.05,.75,10.,1.2,6.),
          (.17,1.1,.75,.65,-9.,-.55,3.),
          (3.28,3.28,1.,.68,-11.,-2.2,9.))
# Separate lanes for the combined scene, clear of the pendulum sweeps on site.json.
MIXED_ORBITS = ((1.6,.95,.8,.68,10.,1.2,6.),
                (.07,1.1,.75,.57,-9.,-.55,3.),
                (3.28,3.28,.75,.68,-11.,-2.2,9.),
                (1.45,2.38,1.,.42,8.,-.7,7.),
                (3.3,1.15,.95,.6,-7.,2.,8.))
MIXED_CASES = {"mixed6": MIXED_ORBITS[:3], "mixed8": MIXED_ORBITS}
MIXED_CASES["large6"] = ((1.45,.55,.8,.68,10.,2.35,4.),
                         (3.70,2.70,1.,.65,-9.,2.35,10.),
                         (6.95,5.85,.8,.68,-11.,2.35,20.))
MIXED_CASES["large9"] = MIXED_CASES["large6"] + (
    (5.95,3.72,.72,.44,8.,1.57,23.),
    (8.60,6.66,.68,.45,-9.,-1.57,34.),
    (10.12,5.52,.70,.50,11.,1.57,38.))
LARGE_CASES = ('large6', 'large9')
# Fixed pivot, rope length, maximum angle, time of a downward vertical crossing.
SWINGS = (((1.17,1.03,2.17),1.10,.54,4.),
          ((2.23,1.97,2.42),1.20,.48,7.),
          ((3.17,3.02,2.15),1.05,.55,10.))


LARGE_SWINGS = (((2.10,2.10,2.17),1.10,.54,6.),
                ((5.85,5.85,2.42),1.20,.48,17.),
                ((7.25,7.25,2.15),1.05,.55,22.))


def large_map(data):
    """Double XY around the origin; subdivide each footprint at original resolution."""
    meta = data['scene']
    r = meta['resolution']
    points = np.asarray(data['voxels'])
    inside = ((points[:,:2] >= -2) & (points[:,:2] < 6)).all(axis=1)
    centers = points[inside]*[2,2,1]
    offsets = [[x,y,0.] for x in (-r/2,r/2) for y in (-r/2,r/2)]
    return dict(scene=dict(meta,bounds=[-4.,12.,-4.,12.]),
                voxels=(centers[:,None,:]+offsets).reshape(-1,3))


def orbit(t, key=0, orbits=ORBITS):
    x,y,z,r,period,phase,t0 = orbits[key]
    angle = phase + 2*np.pi*(t-t0)/period
    return [x+r*np.cos(angle), y+r*np.sin(angle), z]


def swing(t, key, swings=SWINGS):
    # Exact undamped planar pendulum, theta'' = -(g/L) sin(theta).
    pivot,length,amplitude,t0 = swings[key]
    k = np.sin(amplitude/2)
    sn = ellipj(np.sqrt(9.81/length)*(t-t0), k*k)[0]
    angle = 2*np.arcsin(k*sn)
    offset = length*np.sin(angle)/np.sqrt(2)
    return [pivot[0]+offset, pivot[1]-offset, pivot[2]-length*np.cos(angle)]


def observations(case, seed):
    if case not in CASES and case not in LARGE_CASES:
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
        if case in ('circle','circles','pendulum') or case in MIXED_CASES:
            orbits = {'circle': ORBITS[:1], 'circles': ORBITS,
                      'pendulum': (), **MIXED_CASES}[case]
            frame = {i: Sphere(orbit(t,i,orbits), [.24]*3) for i in range(len(orbits))}
            if case == 'pendulum' or case in MIXED_CASES:
                swings = LARGE_SWINGS if case in LARGE_CASES else SWINGS
                for i,spec in enumerate(swings):
                    frame[len(orbits)+i] = Pendulum(swing(t,i,swings), [.24]*3, spec[0])
            yield frame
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
