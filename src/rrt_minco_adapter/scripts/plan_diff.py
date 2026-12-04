#!/usr/bin/env python3
"""Official Diff-Planner 5f855120 with explicit fixed-height comparison adapters."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import numpy as np
import rospy
from plan_super import Scene, validate_and_scale

REVISION = '5f8551203426b371c22de55e5961d04cf7639c60'


def solve(data, start=None, goal=None, speed=.2, acceleration=.8, clearance=.2,
          reserve=.1, height=.5):
    began = time.monotonic()
    start = list(data['start'] if start is None else start)
    goal = list(data['goal'] if goal is None else goal)
    margin = clearance + reserve
    if not all(math.isfinite(v) and v > 0 for v in (speed, acceleration, margin)) or not math.isfinite(height):
        raise ValueError('Invalid Diff limits')
    scene = Scene(data, clearance=margin)
    if not scene.free(start, start) or not scene.free(goal, goal):
        raise ValueError('Start/goal in obstacle clearance or outside scene')
    bundle = Path(rospy.get_param('~diff_bundle', str(Path.home()/'diff_official_bundle'))).expanduser()
    workspace = bundle/'adapter_ws'
    binary = workspace/'devel/lib/diff_planner/diff_static_planner'
    if not binary.is_file() or (workspace/'UPSTREAM_COMMIT').read_text().strip() != REVISION:
        raise RuntimeError('Build official Diff: bash ~/match_ws/src/rrt_minco_adapter/official_diff/build.sh')
    ident = 'diff_' + uuid.uuid4().hex
    ns = '/rrt_comparison/' + ident
    directory = Path.home()/'.ros/diff_matchws'/ident
    directory.mkdir(parents=True)
    request = dict(data, start=start, goal=goal)
    (directory/'scene.json').write_text(json.dumps(request))
    output = directory/'trajectory.json'
    params = {
        'input':str(directory/'scene.json'), 'output':str(output),
        'margin':margin, 'boundary':float(data.get('boundary_clearance', margin)),
        'comparison':{'fixed_height':True, 'height':height},
        'manager':{'max_vel':speed, 'max_acc':acceleration, 'feasibility_tolerance':.05,
                   'polyTraj_piece_length':1.5, 'planning_horizon':100.,
                   'use_multitopology_trajs':False, 'drone_id':0},
        'grid_map':{'resolution':.1, 'local_update_range_x':5., 'local_update_range_y':5.,
                    'local_update_range_z':1., 'obstacles_inflation':0.,
                    'enable_virtual_wall':False, 'skip_pixel':2, 'fx':400., 'fy':400.,
                    'cx':320., 'cy':240., 'k_depth_scaling_factor':1000., 'depth_filter_margin':0},
        'optimization':{'constraint_points_perPiece':5, 'weight_obstacle':10000.,
            'weight_obstacle_soft':5000., 'weight_swarm':10000., 'weight_feasibility':10000.,
            'weight_sqrvariance':10000., 'weight_time':10., 'obstacle_clearance':.1,
            'obstacle_clearance_soft':.5, 'swarm_clearance':.15, 'max_vel':speed,
            'vel_tolerance':1., 'max_acc':acceleration, 'acc_tolerance':1., 'max_jer':4.}}
    (directory/'parameters.json').write_text(json.dumps(params, indent=2))
    rospy.set_param(ns, params)
    env = dict(os.environ)
    for key in ('CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH'):
        env.pop(key, None)
    proc = None
    try:
        with (directory/'native.log').open('w') as log:
            proc = subprocess.Popen(['bash','-c','source "$1/devel/setup.bash"; exec "$2" "$3" "$4"',
                'diff-worker',str(workspace),str(binary),'__name:='+ident,'__ns:=/rrt_comparison'],
                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+60
            while proc.poll() is None:
                if rospy.is_shutdown() or time.monotonic()>deadline:
                    raise RuntimeError('Diff timeout/shutdown; see '+str(directory/'native.log'))
                time.sleep(.05)
            if proc.returncode or not output.exists():
                raise RuntimeError('Diff native planning failed; see '+str(directory/'native.log'))
        result = json.loads(output.read_text())
        if result.get('order') != 5:
            raise ValueError('Unexpected native Diff polynomial order')
        # Zero-pad quintics for the existing common seventh-order certification interface.
        # This changes neither positions nor derivatives nor timing.
        for axis in 'xyz':
            c = np.asarray(result['coef_'+axis]).reshape(-1,6)
            result['coef_'+axis] = np.pad(c, ((0,0),(2,0))).ravel().tolist()
        result['order'] = 7
        try:
            trajectory = validate_and_scale(result, data, start, goal, height, speed, acceleration, margin)
        except ValueError as error:
            raise ValueError(str(error).replace('SUPER', 'Diff')) from error
        result.update(planner='diff', upstream_revision=REVISION, native_order=5,
            adaptation='official fixed-height static-map comparison', start=start, goal=goal,
            planning_clearance_m=margin, evaluation_clearance_m=clearance, tracking_margin_m=reserve,
            native_log=str(directory/'native.log'), total_wall_s=time.monotonic()-began)
        return trajectory, result
    finally:
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try: proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL); proc.wait()
        if rospy.has_param(ns): rospy.delete_param(ns)
