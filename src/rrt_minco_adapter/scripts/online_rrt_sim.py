#!/usr/bin/env python3
"""Isolated RViz experiment. Only visualization and experiment telemetry."""
import colorsys
import json
import sys
from pathlib import Path
from threading import Event

import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Empty, EmptyResponse
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(rospkg.RosPack().get_path('rrt_minco_adapter'))/'rrt_core'))
from online_sim import DT, HORIZON, Simulation
from local_repair import peak_curvature

FRAME = 'rrt_sim_map'


def marker(index, kind, pos, size, color):
    m = Marker(id=index, type=kind, ns='simulation')
    m.header.frame_id = FRAME
    m.pose.position = Point(*pos)
    m.pose.orientation.w = 1.
    m.scale.x, m.scale.y, m.scale.z = size
    m.color = ColorRGBA(*color)
    return m


def line(index, points, width, rgb):
    m = marker(index, Marker.LINE_STRIP, (0,0,0), (width,0,0), (*rgb, 1.))
    m.points = [Point(*p) for p in points]
    if len(points) < 2:
        m.action = Marker.DELETE
    return m


def draw_map(data):
    r = data['scene']['resolution']
    m = marker(0, Marker.CUBE_LIST, (0,0,0), (r,r,r), (1,1,1,.55))
    xmin, xmax, ymin, ymax = data['scene']['bounds']
    for x,y,z in data['voxels']:
        if xmin-.5 <= x <= xmax+.5 and ymin-.5 <= y <= ymax+.5:
            m.points.append(Point(x,y,z))
            m.colors.append(ColorRGBA(*colorsys.hsv_to_rgb(.5+np.clip(z/1.5,0,1)/3,.72,.78),1.))
    return m


def view(s):
    pos = s.trace[-1]
    objects = [line(1, s.initial.points, .045, (.95,.08,.06)),
               line(2, s.current.points if s.switches or s.escapes else [], .055, (.02,.8,.18)),
               line(3, s.trace, .027, (.62,.05,.95))]
    for i, p in enumerate((s.trace[0], s.initial.points[-1])):
        objects.append(marker(4+i, Marker.SPHERE, p, (.17,)*3, (1.,.73,.04,1.)))
    objects.append(marker(6, Marker.CUBE, pos, (.22,.22,.13), (.03,.20,.95,1.)))
    for i, (dx,dy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        objects.append(marker(7+i, Marker.CYLINDER, pos+[.11*dx,.11*dy,.07],
                              (.15,.15,.035), (.03,.45,1.,1.)))
    for key in range(5):
        track = s.tracks.get(key)
        sweep = s.reserved[key] if track and track.moving else None
        future = track.box[0]+track.offset(np.linspace(0., HORIZON, 61)) if sweep else []
        objects.append(line(30+key, future, .025, (.04, .25, .85)))
        for i, box in enumerate((s.visible.get(key), sweep)):
            center, size = box or ((0,0,0), (1,1,1))
            m = marker(20+2*key+i, Marker.CUBE, center, size, (1.,.33,.01,.85 if i == 0 else .16))
            if not box:
                m.action = Marker.DELETE
            objects.append(m)
    status = marker(13, Marker.TEXT_VIEW_FACING, (-1.25,2.,2.15), (0,0,.16), (.08,.12,.2,1.))
    status.text = '%s   |   %s   |   %.1f s   |   Z %.2f m\nReplans %d   |   Switched %d' % (
        s.case.upper(), s.phase, DT*s.tick, pos[2], s.attempts, s.switches)
    if s.random_world:
        status.text += '   |   Obstacle seed %d' % s.obstacle_seed
    if s.tracks:
        status.text += '\n'+'   '.join('#%d %.2f m/s %s' % (key, np.linalg.norm(p.velocity),
                                                                  'CA' if p.arc else 'CV')
                                       for key, p in s.tracks.items())
    if s.phase == 'REPLAN':
        status.text += '\nTrigger #%d   %.1f s' % (s.threat, s.window)
    if s.phase == 'CONFLICT':
        status.text += '\nSTOP: '+s.error
    elif s.phase in ('HOLD', 'WAIT'):
        status.text += '\nHolding position, checking clearance'
    elif s.phase == 'ESCAPE':
        status.text += '\nLeaving threatened hover'
    elif s.phase == 'BRAKE':
        status.text += '\nBraking %.1f s' % s.brake_time
    elif s.handovers and s.handovers[-1]['backup_index']:
        status.text += '\nFollowing backup RRT route'
    objects.append(status)
    return MarkerArray(markers=objects)


def summary(s):
    points = np.asarray(s.trace)
    steps = np.diff(points, axis=0)
    # Euclidean distance from the reference point to occupied cube surfaces.
    r = s.data['scene']['resolution']/2
    gap = margin = float('inf')
    for tick, p in enumerate(points):
        nearest = s.base.tree.query(p)[0]
        ids = s.base.tree.query_ball_point(p, nearest+np.sqrt(3)*r)
        delta = np.abs(s.base.points[ids]-p)-r
        gap = min(gap, np.linalg.norm(np.maximum(delta, 0), axis=1).min())
        for box in s.frame(tick).values():
            delta = abs(p-box[0])-np.asarray(box[1])/2
            gap = min(gap, np.linalg.norm(np.maximum(delta, 0)))
            margin = min(margin, (delta-s.half).max())
    jerk = np.diff(points, n=3, axis=0)/DT**3
    return dict(scenario=s.case, phase=s.phase, sim_seconds=round(s.tick*DT, 2),
                replans=s.attempts, switches=s.switches, planning_seconds=s.costs,
                events=s.events, escapes=s.escapes, handovers=s.handovers, brakes=s.brakes, peak_obstacle_speed_mps=s.peak_obstacle_speed,
                sampled_box_margin_m=float(margin) if np.isfinite(margin) else None,
                length_m=float(np.linalg.norm(steps, axis=1).sum()),
                sampled_peak_curvature=peak_curvature(points),
                z_max_m=float(points[:,2].max()), min_sampled_center_gap_m=float(gap),
                sampled_jerk_rms=float(np.sqrt(np.mean(np.sum(jerk**2, axis=1)))) if len(jerk) else None,
                error=s.error)


def main():
    rospy.init_node('rrt_online_sim')
    path = Path(rospy.get_param('~map_file')).expanduser()
    data = json.loads(path.read_text())
    cloud = rospy.Publisher('~map', Marker, queue_size=1, latch=True)
    display = rospy.Publisher('~display', MarkerArray, queue_size=1, latch=True)
    results = rospy.Publisher('~result', String, queue_size=1, latch=True)
    cloud.publish(draw_map(data))
    s = Simulation(data, rospy.get_param('~scenario'), rospy.get_param('~seed'),
                   rospy.get_param('~obstacle_seed', 42), rospy.get_param('~obstacle_count', 3))
    reset = Event()

    def restart(_):
        reset.set()
        return EmptyResponse()
    rospy.Service('~restart', Empty, restart)
    rate = rospy.Rate(1/DT)
    previous = None
    output = Path.home()/'.ros'/'rrt_online_sim'
    output.mkdir(parents=True, exist_ok=True)
    while not rospy.is_shutdown():
        if reset.is_set():
            reset.clear()
            s.reset()
            previous = None
            results.publish(String(data='{}'))
        changed = previous != s.phase
        if changed:
            rospy.loginfo('%s t=%.1f s %s %s', s.case, s.tick*DT, s.phase, s.error)
            if s.phase in ('HOLD', 'GOAL', 'CONFLICT'):
                report = summary(s)
                report.update(seed=s.seed, map_file=str(path))
                if s.random_world:
                    report.update(obstacle_seed=s.obstacle_seed, obstacle_count=len(s.visible))
                    if report['sampled_box_margin_m'] <= 0:
                        rospy.logwarn('Random obstacle clearance violated: %.4f m',
                                      report['sampled_box_margin_m'])
                payload = json.dumps(report, indent=2)
                results.publish(String(data=payload))
                rospy.loginfo('%s', payload)
                file = output/(s.case+'_'+s.phase)
                file.with_suffix('.json').write_text(payload)
                np.savetxt(str(file)+'.csv', np.column_stack((np.arange(len(s.trace))*DT, s.trace)),
                           delimiter=',', header='time_s,x,y,z', comments='')
            previous = s.phase
        if changed or s.phase not in ('GOAL', 'CONFLICT', 'HOLD'):
            display.publish(view(s))
        rate.sleep()
        changing = s.random_world is not None or (s.case in (
            'remove', 'moving', 'multi', 'successive', 'accelerate', 'stop', 'turn', 'variable'
        ) and bool(s.reserved))
        if s.phase not in ('GOAL', 'CONFLICT') and (s.phase != 'HOLD' or changing):
            s.advance()


if __name__ == '__main__':
    main()
