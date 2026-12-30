#!/usr/bin/env python3
"""Local RViz and batch entry point. Only visualization topics are published."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import rospy
from visualization_msgs.msg import Marker, MarkerArray
from online_rrt_sim import draw_map, marker, line
from predictive_rrt import Experiment, positions
from predictive_world import DT, CASES, observations, orbit, ORBITS, MIXED_CASES, swing
from predictive_world import LARGE_CASES, large_map, LARGE_SWINGS, SWINGS
from predictive_eval import Log, batch
from preview_3d import VoxelScene, plan_trajectory

ROOT = Path.home()/'.ros'/'predictive_rrt'
RED, GREEN, GOLD = (.95,.04,.04), (.02,.73,.22), (1.,.72,.02)


def dashed(i, points, color, width):
    m = line(i, points[:len(points)//2*2], width, color)
    m.type = Marker.LINE_LIST
    return m


def view(sim, case, log):
    pos = sim.trace[-1]
    # Clear transient predictions and pending routes even when a track disappears.
    items = [Marker(action=Marker.DELETEALL),
             line(1,sim.initial.points,.045,(.03,.22,.95)),
             line(2,sim.trace,.039,(.64,.03,.88))]
    if sim.phase == 'GOAL':
        items[1] = line(1,sim.initial.points,.028,(.03,.22,.95))
    if sim.switches or sim.brakes:
        remaining = positions(sim.tr,np.linspace(sim.elapsed,sim.tr.total_time,120))
        items.append(line(3,remaining,.063,GREEN))
    if not sim.done and sim.phase not in ('BRAKING','WAITING'):
        end = sim.tr.derivative(sim.window.end)
        items.append(marker(15,Marker.SPHERE,end,(.105,)*3,(.02,.1,.23,1.)))
        if len(sim.window.guide) >= 2:
            items.append(line(16,sim.window.guide,.073,(.02,.74,.85)))
        if sim.backup is not None:
            items.append(line(17,sim.backup.points,.085,(.88,.12,.56)))
            items.append(marker(18,Marker.CUBE,sim.backup.points[-1],(.11,)*3,(.88,.12,.56,1.)))
    if sim.pending and sim.phase != 'WAITING':
        curve = sim.pending[0][2]
        points = positions(curve,np.linspace(0.,curve.total_time,70))
        items.append(dashed(4,points,(1.,.36,.0),.085))
    if (sim.pending or sim.future) and sim.phase != 'WAITING':
        items.append(marker(5,Marker.SPHERE,sim.tr.derivative(sim.join),(.18,)*3,(1.,)*4))
    if sim.ttc is not None and sim.phase not in ('SWITCHING','BRAKING'):
        items.append(marker(6,Marker.SPHERE,sim.tr.derivative(sim.elapsed+sim.ttc),
                            (.22,)*3,(*RED,.9)))
    for i,color in enumerate((GREEN,RED)):
        items.append(marker(7+i,Marker.SPHERE,(sim.initial.points[0],sim.initial.points[-1])[i],(.22,)*3,(*color,1.)))
    items.append(marker(10,Marker.CUBE,pos,(.22,.22,.13),(.05,.1,.24,1.)))
    for i,(dx,dy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        items.append(marker(11+i,Marker.CYLINDER,pos+[.11*dx,.11*dy,.07],
                            (.15,.15,.035),(.04,.45,.95,1.)))
    mixed = case in MIXED_CASES
    orbits = MIXED_CASES.get(case, ORBITS)
    if mixed or case in ('circle','circles'):
        # Ground truth is available to the viewer only.
        for key in range(min(len(sim.tracks),len(orbits))):
            times = np.linspace(0.,abs(orbits[key][4]),121)
            items.append(line(30+key, [orbit(t,key,orbits) for t in times], .018, (.75,.14,.14)))
    for key,obj in sim.tracks.items():
        n = 100*(key+1)
        if hasattr(obj,'pivot'):
            items.append(line(n+40, [obj.pivot,obj.path[0]], .02, (.06,.09,.17)))
            items.append(marker(n+41,Marker.CUBE,obj.pivot,(.10,)*3,(.1,.14,.23,1.)))
            swing_id = key-len(orbits) if mixed else key
            swings = LARGE_SWINGS if case in LARGE_CASES else SWINGS
            arc = [swing(t,swing_id,swings) for t in np.linspace(0.,2.5,70)]
            items.append(line(n+42,arc,.012,(.8,.27,.22)))
        shape = Marker.SPHERE if obj.sphere else Marker.CUBE
        color = (.58,.08,.82) if mixed and hasattr(obj,'pivot') else RED
        items.append(marker(n,shape,obj.path[0],obj.size,(*color,.95)))
        items.append(dashed(n+1,obj.path[:11] if hasattr(obj,"pivot") else obj.path,GOLD,.035))
        for j in range(5,min(len(obj.path), 11 if hasattr(obj,"pivot") else 31),5):
            items.append(marker(n+j,shape,obj.path[j],obj.size,(*GOLD,.25)))
            items.append(marker(n+j+1,shape,obj.path[j],obj.size+2*obj.sigma[j],(1.,.4,.0,.09)))
    label = marker(20,Marker.TEXT_VIEW_FACING,(-1.1,2.,2.45),(0.,0.,.145),(.02,.04,.14,1.))
    if case in LARGE_CASES:
        label.pose.position.x, label.pose.position.y = -2.2, 4.
        label.scale.z = .27
        items.append(line(19,[(-4,-4,0),(12,-4,0),(12,12,0),(-4,12,0),(-4,-4,0)],
                          .04,(.22,.32,.38)))
    tracks = '  '.join('#%d %s %.2f m/s' % (k,p.model,np.linalg.norm(p.v))
                       for k,p in sim.tracks.items())
    if mixed:
        tracks = f'{len(orbits)} orbit + {len(sim.tracks)-len(orbits)} pendulum'
    ttc = '---' if sim.ttc is None else '%.2fs' % sim.ttc
    ms = '---' if not sim.costs else '%.1fms' % sim.costs[-1]
    label.text = (f'Predictive RRT* + MINCO   {case}   {sim.phase}   {sim.tick*DT:.1f}s\n'
                  f'UAV {np.linalg.norm(sim.tr.derivative(sim.elapsed,1)):.2f} m/s   {tracks}   TTC {ttc}   '
                  f'Horizon {sim.steps*DT:.1f}s   Brake {"READY" if sim.backup else "---"}\n'
                  f'{sim.selected}  {ms}   Candidates {len(sim.pending)}   Plans {sim.attempts}   '
                  f'Switch {sim.switches}   Cancel {sim.cancels}   Min gap {log.closest:.2f}m')
    items.append(label)
    return MarkerArray(items)


def main():
    out = ROOT/str(time.time_ns())
    if sys.argv[1:2] == ['batch']:
        parser = argparse.ArgumentParser()
        parser.add_argument('--seed',type=int,default=7)
        parser.add_argument('--obstacle-seed',type=int,default=42)
        parser.add_argument('--horizon',type=float,default=3.)
        parser.add_argument('--map-file',type=Path,default=Path.home()/'rrt_maps/site.json')
        args = parser.parse_args(sys.argv[2:])
        print(out, flush=True)
        batch(json.loads(args.map_file.read_text()),args.seed,args.obstacle_seed,args.horizon,out)
        return
    if os.environ.get('ROS_MASTER_URI','').rstrip('/') != 'http://127.0.0.1:14330':
        raise RuntimeError('Run run_predictive_rrt_sim.sh')
    rospy.init_node('rrt_online_sim')
    case,seed,obs,horizon = [rospy.get_param('~'+p) for p in ('scenario','seed','obstacle_seed','horizon')]
    if case not in CASES + LARGE_CASES:
        raise ValueError(str(CASES + LARGE_CASES))
    data = json.loads(Path(rospy.get_param('~map_file')).expanduser().read_text())
    goal = (4.,4.,.5)
    if case in LARGE_CASES:
        data = large_map(data)
        goal = (11.,6.,.5)
    scene = VoxelScene(data)
    world = rospy.Publisher('~map',Marker,queue_size=1,latch=True)
    display = rospy.Publisher('~display',MarkerArray,queue_size=1,latch=True)
    voxels = draw_map(data)
    voxels.colors = []
    voxels.color.r,voxels.color.g,voxels.color.b,voxels.color.a = .56,.59,.64,.38
    world.publish(voxels)
    initial = plan_trajectory(data, seed=seed, scene=scene, max_speed=.5, goal=goal)
    rviz = rospy.get_param('~rviz')
    if rviz:
        until = time.monotonic()+10
        while not rospy.is_shutdown() and not display.get_num_connections() and time.monotonic()<until:
            rospy.sleep(.1)
    sim = Experiment(scene,initial,seed,horizon)
    log = Log()
    rate = rospy.Rate(rospy.get_param('~playback')/DT)
    try:
        for frame in observations(case,obs):
            if rospy.is_shutdown():
                return
            events = len(sim.events)
            sim.step(frame)
            log.record(sim,frame)
            display.publish(view(sim,case,log))
            for event in sim.events[events:]:
                rospy.loginfo('%.1fs %s %s',event['t'],event['state'],event.get('route',''))
            if sim.done:
                break
            rate.sleep()
    finally:
        sim.pool.shutdown()
    report = log.save(sim,out,case,seed,obs)
    rospy.loginfo('Result %s %s',out,report)
    if rviz:
        rospy.spin()


if __name__ == '__main__':
    main()
