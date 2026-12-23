#!/usr/bin/env python3
"""Real RRT/node chain with simulated command-following odometry and MAVROS services."""
import argparse
import numpy as np
from copy import deepcopy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client
from ros_smoke import wait_for


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mpc-ch10", action="store_true", help="真实MPC接收RRT参考并验证CH10中断，模拟传感器")
    parser.add_argument("--mpc-land", action="store_true", help="验证到点MPC降落及落地后停发")
    parser.add_argument('--planner', choices=['rrt', 'rrt3d', 'super'], default='rrt')
    parser.add_argument('--stationary', choices=['preview', 'flight', 'lost', 'blocked', 'brake_conflict'])
    args = parser.parse_args()
    preview = args.stationary == 'preview'
    if args.stationary and (args.planner != 'rrt3d' or (preview and (args.mpc_land or args.mpc_ch10))):
        parser.error('Use --planner rrt3d and no MPC in preview')
    xyz = args.planner == 'rrt3d'
    if xyz:
        map_file = Path.home()/'rrt_maps/site.json'
        scans = json.loads(map_file.read_text())['localization_points'][::10]
    use_mpc = args.mpc_ch10 or args.mpc_land
    if xyz and args.mpc_ch10:
        # 模拟本地原点与保存地图存在垂直偏移。
        scans = [(x, y, z + .04) for x, y, z in scans]
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % port
    os.environ.pop('ROS_HOSTNAME', None)
    os.environ['ROS_IP'] = '127.0.0.1'
    directory = Path(tempfile.mkdtemp(prefix='rrt_mission_test_'))
    os.environ['ROS_LOG_DIR'] = str(directory / 'ros_logs')
    processes, files = [], []
    timer = scanner = None
    try:
        def spawn(command, filename):
            output = open(directory / filename, 'w')
            files.append(output)
            processes.append(subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                              start_new_session=True))
        spawn(['roscore', '-p', str(port)], 'master.log')

        def ready():
            try:
                return xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/test')[0] == 1
            except OSError:
                return False
        wait_for(ready)
        import rospy
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import State, ExtendedState, RCIn, AttitudeTarget, ESCStatus, ESCStatusItem
        from mavros_msgs.srv import SetMode, SetModeResponse
        from nav_msgs.msg import Odometry, Path as RosPath
        from quadrotor_msgs.msg import PositionCommand
        from sensor_msgs.msg import PointCloud2, Imu
        from sensor_msgs import point_cloud2
        from std_msgs.msg import String, Header, Bool
        from rosgraph_msgs.msg import Log
        from std_srvs.srv import Trigger, TriggerResponse
        rospy.init_node('rrt_mission_test', anonymous=True, disable_signals=True)
        state = State(connected=True, armed=False, mode='POSCTL')
        extended = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
        odom = Odometry()
        odom.header.frame_id = 'UAV0/camera_init'
        odom.pose.pose.position.x = odom.pose.pose.position.y = .01
        odom.pose.pose.orientation.w = 1.
        rc = RCIn(channels=[1500]*7+[1000,1500,1000])
        rc_pub = rospy.Publisher('/UAV0/mavros/rc/in', RCIn, queue_size=1)
        state_pub = rospy.Publisher('/UAV0/mavros/state', State, queue_size=1)
        ext_pub = rospy.Publisher('/UAV0/mavros/extended_state', ExtendedState, queue_size=1)
        odom_pub = rospy.Publisher('/UAV0/fast_lio/Odom_high_freq', Odometry, queue_size=1)
        map_odom_pub = rospy.Publisher('/UAV0/fast_lio/Odometry', Odometry, queue_size=1)
        cloud_pub = rospy.Publisher('/UAV0/fast_lio/cloud_registered', PointCloud2, queue_size=1)
        goals, phases, mode_requests, trajectories = [], [], [], []
        commands, attitudes, rc_lands, mpc_logs = [], [], [], []
        imu = Imu()
        imu.orientation.w = 1.
        imu.linear_acceleration.z = 9.795
        esc = ESCStatus(esc_status=[ESCStatusItem(rpm=15788) for _ in range(4)])
        imu_pub = rospy.Publisher('/UAV0/livox/imu_mps2', Imu, queue_size=1)
        esc_pub = rospy.Publisher('/UAV0/mavros/esc_status', ESCStatus, queue_size=1)
        local_pub = rospy.Publisher('/UAV0/mavros/local_position/pose', PoseStamped, queue_size=1)

        def command(msg):
            commands.append(msg)
            if state.mode == 'OFFBOARD':
                odom.pose.pose.position = deepcopy(msg.position)
                odom.twist.twist.linear = deepcopy(msg.velocity)

        def request_mode(req):
            assert req.custom_mode == 'AUTO.LAND'
            mode_requests.append((time.monotonic(), req.custom_mode))
            state.mode = 'AUTO.LAND'
            return SetModeResponse(mode_sent=True)

        service = rospy.Service('/UAV0/mavros/set_mode', SetMode, request_mode)
        landing_pub = rospy.Publisher('/UAV0/mission/rc_land_active', Bool, queue_size=1, latch=True)
        if not use_mpc:
            def fake_mpc_land(_):
                landing_pub.publish(Bool(data=True))
                mode_requests.append((time.monotonic(), 'AUTO.LAND'))
                state.mode = 'AUTO.LAND'
                return TriggerResponse(success=True, message='test MPC landing')
            landing_service = rospy.Service('/mpc_controller_node/request_land', Trigger, fake_mpc_land)
        subscribers = [
            rospy.Subscriber('/UAV0/planning/pos_cmd' if xyz else '/UAV0/rrt/test_pos_cmd', PositionCommand, command),
            rospy.Subscriber('/UAV0/rrt/mission_goal', PoseStamped, lambda m: goals.append((time.monotonic(), m))),
            rospy.Subscriber('/UAV0/rrt/polynomial', String, lambda m: trajectories.append(json.loads(m.data))),
            rospy.Subscriber('/UAV0/rrt/mission_status', String, lambda m: phases.append(json.loads(m.data)['phase'])),
            rospy.Subscriber('/UAV0/mavros/setpoint_raw/attitude', AttitudeTarget, attitudes.append),
            rospy.Subscriber('/UAV0/mission/rc_land_active', Bool, lambda m: rc_lands.append(m.data)),
            rospy.Subscriber('/rosout_agg', Log, lambda m: mpc_logs.append(m.msg) if m.name == '/mpc_controller_node' else None)]

        references = []
        if xyz and use_mpc:
            subscribers.append(rospy.Subscriber('/mpc_controller_node/mpc/reference_trajectory', RosPath,
                lambda m: references.append(m.poses[0].pose.position.z) if m.poses else None))
        last_state_time = [0.]
        def heartbeat(_):
            if args.mpc_land and True in rc_lands and state.mode == 'OFFBOARD':
                odom.pose.pose.position.z = max(.04, odom.pose.pose.position.z - .004)
            odom.header.stamp = rospy.Time.now()
            if time.monotonic() - last_state_time[0] >= .2:
                state_pub.publish(state)
                ext_pub.publish(extended)
                last_state_time[0] = time.monotonic()
            rc.header.stamp = rospy.Time.now()
            rc_pub.publish(rc)
            odom_pub.publish(odom)
            map_odom_pub.publish(odom)
            if use_mpc:
                imu.header.stamp = esc.header.stamp = rospy.Time.now()
                imu_pub.publish(imu)
                esc_pub.publish(esc)
                local_pub.publish(PoseStamped(header=odom.header, pose=odom.pose.pose))
        timer = rospy.Timer(rospy.Duration(.02), heartbeat)
        if use_mpc:
            spawn(['roslaunch', 'rrt_minco_adapter', 'autotrans_controller.launch'], 'mpc.log')
        if use_mpc and not xyz:
            # MPC现有参考接口重映射到测试专用话题，无实际飞控。
            mpc_cmd_pub = rospy.Publisher('/UAV0/planning/pos_cmd', PositionCommand, queue_size=1)
            subscribers.append(rospy.Subscriber('/UAV0/rrt/test_pos_cmd', PositionCommand,
                                                lambda m: mpc_cmd_pub.publish(m)))
        events, routes, markers = [], [], []
        if args.stationary:
            from visualization_msgs.msg import Marker
            subscribers.extend([
                rospy.Subscriber('/UAV0/rrt/blocking_voxels', Marker, markers.append),
                rospy.Subscriber('/UAV0/rrt/replan_status', String, lambda m: events.append(m.data)),
                rospy.Subscriber('/UAV0/rrt/path', RosPath, routes.append)])
        spawn(['rosrun', 'rrt_minco_adapter', 'start_flight.sh',
               'online_static:='+str(bool(args.stationary)).lower(), 'preview_only:='+str(preview).lower(),
               'map_file:='+str(map_file) if xyz else 'command_topic:=/UAV0/rrt/test_pos_cmd',
               'planner:='+args.planner], 'mission.log')
        rospy.wait_for_service('/UAV0/rrt/freeze_map', timeout=15)
        wait_for(lambda: cloud_pub.get_num_connections() > 0 and (preview or 'WAIT_START' in phases))
        for _ in range(12):
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                Header(stamp=rospy.Time.now(), frame_id='UAV0/camera_init'), scans if xyz else [(2., 1., .5)]))
            time.sleep(.15)
        freeze = rospy.ServiceProxy('/UAV0/rrt/freeze_map', Trigger)()
        assert freeze.success, freeze.message
        if args.stationary:
            returns = [(5., -1., .65)]
            def scan(_):
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=rospy.Time.now(), frame_id='UAV0/camera_init'), returns))
            scanner = rospy.Timer(rospy.Duration(.1), scan)

            def obstruct():
                wait_for(lambda: routes and trajectories)
                assert trajectories[0]['order'] == 5, trajectories
                p = routes[0].poses[len(routes[0].poses)//2].pose.position
                if args.stationary == 'blocked':
                    returns.append((4., 4., .5))
                    wait_for(lambda: any(e.startswith('BLOCKED') for e in events))
                    return
                # A fixed 0.8 m box can already be below the new overflight.
                # Extend the synthetic obstruction through the actual path.
                layers = max(8, int(np.ceil(p.z*10)))
                returns.extend([(p.x+x, p.y+y, z/10+.05) for x in (-.05,.05)
                                for y in (-.05,.05) for z in range(layers)])
                if args.stationary == 'brake_conflict':
                    wait_for(lambda: any(e.startswith('BRAKING') for e in events))
                    stop = commands[-1].position
                    returns.append((stop.x, stop.y, stop.z))
                    wait_for(lambda: any(e.startswith('CONFLICT') for e in events))
                    time.sleep(2.)
                    assert len(trajectories) == 1 and commands[-1].trajectory_id == 1
                    assert commands[-1].velocity.x == commands[-1].velocity.y == commands[-1].velocity.z == 0.
                    print('PASS: conflict invalidates pending backups and holds')
                    return
                wait_for(lambda: (len(routes)>1 and len(trajectories)>1 and
                                  any(e.startswith('READY trajectory=2') for e in events))
                         or any(e.startswith('BLOCKED') for e in events))
                print('Stationary events:', events, flush=True)
                assert len(trajectories)==2 and trajectories[1]['trajectory_id']==2, events
                assert min(((q.pose.position.x-p.x)**2+(q.pose.position.y-p.y)**2)**.5
                           for q in routes[-1].poses if q.pose.position.z < layers/10+.15) > .35
        time.sleep(2.2)
        if preview:
            rospy.wait_for_service('/UAV0/rrt/preview', timeout=10)
            assert rospy.ServiceProxy('/UAV0/rrt/preview', Trigger)().success
            obstruct()
            # A return inside goal clearance invalidates the route. A nearer
            # return cannot clear it. Re-observe beyond it without another service call.
            returns.append((4.05,4.05,.55))
            wait_for(lambda: markers and markers[-1].points and events[-1].startswith('BLOCKED'))
            assert any(abs(p.x-4.)<.15 and abs(p.y-4.)<.15 for p in markers[-1].points)
            returns[-1] = (2.02,2.02,.30)
            time.sleep(1.3)
            assert events[-1].startswith('BLOCKED')
            returns[-1] = (5.05,5.05,.675)
            wait_for(lambda: events[-1].startswith('READY trajectory=3') and markers[-1].action==Marker.DELETE)
            print('PASS: goal marked, occlusion preserved, rays cleared and preview retried')
            assert not commands and not mode_requests and not goals and not attitudes
            assert not dict(rospy.get_published_topics()).keys() & {
                '/UAV0/planning/pos_cmd', '/UAV0/rrt/map_pos_cmd'}
            print('PASS: disarmed preview replans without command publishers')
            return
        assert not goals and not mode_requests, 'Must wait for manual arming/OFFBOARD'
        state.armed, state.mode = True, 'OFFBOARD'
        if xyz and use_mpc:
            wait_for(lambda: any('开始起飞' in m for m in mpc_logs))
            extended.landed_state = ExtendedState.LANDED_STATE_IN_AIR
            for i in range(1, 34):
                odom.pose.pose.position.z = .473 * i / 33
                time.sleep(.1)
            wait_for(lambda: references and abs(references[-1] - .5) < .001)
            assert rospy.get_param('/mpc_controller_node/force_estimator/max_applied_force_rate_z') == 0.
            references.clear()
            if args.mpc_ch10:
                rc.channels[7] = 1500
                time.sleep(.12)
        else:
            extended.landed_state = ExtendedState.LANDED_STATE_IN_AIR
            odom.pose.pose.position.z = .5
            time.sleep(2.3)
        assert not goals, "CH8 low must not start RRT execution clock"
        rc.channels[7] = 2000
        ready_at = time.monotonic()
        wait_for(lambda: goals, timeout=8)
        assert len(goals) == 1 and goals[0][0] - ready_at < 2.
        goal = goals[0][1].pose.position
        assert (goal.x, goal.y, goal.z) == (4., 4., .5)
        wait_for(lambda: trajectories, timeout=15)
        result = trajectories[-1]
        assert result['order'] == (7 if args.planner=='super' else 5), result
        if xyz:
            expected_z = .46 if args.mpc_ch10 else .5
            np.testing.assert_allclose(result['start'], [.01, .01, expected_z], atol=.01)
            if use_mpc:
                assert references and min(references) > .499, references
                wait_for(lambda: commands)
                assert abs(commands[0].position.z - .5) < .001
                print('Handoff: hover min', min(references), 'map start', result['start'][2],
                      'local first command', commands[0].position.z)
            assert result['goal'] == [4., 4., .5]
            assert result['frame_id'] == 'UAV0/saved_map'
            assert np.any(np.asarray(result['coef_z']).reshape(-1, 6)[:, :-1])
        else:
            assert result['start'] == [.01, .01]
            assert result['goal'] == [4., 4.]
        if args.stationary:
            wait_for(lambda: commands and len(commands)>80)
            if args.stationary == 'lost':
                scanner.shutdown()
                wait_for(lambda: any(e.startswith('BLOCKED') for e in events))
                time.sleep(3.5)
                assert len(trajectories)==1 and commands[-1].velocity.x==commands[-1].velocity.y==0.
                print('PASS: scan loss stops reference, no automatic restart')
                return
            obstruct()
            if args.stationary == 'brake_conflict':
                return
            if args.stationary == 'blocked':
                time.sleep(.5)
                assert len(trajectories)==1 and not mode_requests
                assert commands[-1].velocity.x==commands[-1].velocity.y==commands[-1].velocity.z==0.
                print('PASS: blocked goal holds at stop, no fallback to old trajectory')
                return
            wait_for(lambda: commands[-1].trajectory_id==2)
            i = next(i for i,c in enumerate(commands) if c.trajectory_id==2)
            assert commands[i-1].velocity.x == commands[i-1].velocity.y == commands[i-1].velocity.z == 0.
            assert abs(commands[i].position.x-commands[i-1].position.x)<.001
            assert any(e.startswith('BRAKING') for e in events)
            result = trajectories[-1]
            if args.mpc_ch10:
                assert result['selection']['selected'] in ('local_left', 'local_right')
        print('Trajectory ready; testing full %.2fs flight without goal dwell' % sum(result['duration']), flush=True)
        if args.mpc_ch10:
            wait_for(lambda: any('收到 PositionCommand' in m for m in mpc_logs), timeout=15)
            time.sleep(1.)
            assert attitudes and 0. < attitudes[-1].thrust < 1.
            assert commands[-1].position.x > .01 or commands[-1].position.y > .01
            rc.channels[9] = 2000
            wait_for(lambda: True in rc_lands and 'CANCELLED' in phases)
            time.sleep(.3)
            count = len(commands)
            time.sleep(.7)
            assert len(commands) == count, 'RRT output continued after MPC CH10 latch'
            assert not mode_requests, 'Mission must not request automatic landing after CH10 cancellation'
            rc.channels[9] = 1000
            time.sleep(.3)
            assert phases[-1] == 'CANCELLED' and len(commands) == count
            print('PASS: actual MPC consumes RRT PositionCommand, publishes attitude, CH10 latches landing and cancels RRT output; no automatic resume')
            return
        wait_for(lambda: mode_requests, timeout=sum(result['duration']) + 15)
        if xyz:
            assert all(m.header.frame_id == 'UAV0/camera_init' for m in commands)
            z = np.array([m.position.z for m in commands])
            assert np.ptp(z) > .001 and z.min() >= .39 and z.max() <= 1.500001
            assert abs(z[-1]-.5) < .01
            for field in ('velocity', 'acceleration', 'jerk'):
                assert any(abs(getattr(m, field).z) > 1e-5 for m in commands)
            assert max(abs(m.velocity.z) for m in commands) <= .150001
            print('XYZ commands:', len(commands), 'z range:', min(m.position.z for m in commands),
                  max(m.position.z for m in commands))
        assert len(mode_requests) == 1
        elapsed = rospy.Time.now().to_sec() - int(result['execution_start_ns']) / 1e9
        assert elapsed >= sum(result['duration'])
        wait_for(lambda: 'LANDING' in phases)
        assert 'DONE' not in phases
        extended.landed_state = ExtendedState.LANDED_STATE_ON_GROUND
        state.armed = False
        wait_for(lambda: 'DONE' in phases)
        assert len(goals) == 1
        assert phases == ['WAIT_START', 'PLANNING', 'FLYING', 'LAND_REQUESTED', 'LANDING', 'DONE'], phases
        time.sleep(.4)
        stopped_commands = len(commands)
        time.sleep(.5)
        assert len(commands) == stopped_commands, 'RRT still publishes after landing'
        if args.mpc_land:
            # 模拟实包中的落地后OFFBOARD/未解锁，以及拨低再拨高。
            state.mode = 'OFFBOARD'
            time.sleep(1.3)
            n = len(attitudes)
            rc.channels[7] = 1000
            time.sleep(.4)
            rc.channels[7] = 2000
            time.sleep(.6)
            assert len(attitudes) == n, 'MPC resumed output after disarm'
            assert True in rc_lands
            assert mode_requests[0][0] - ready_at > sum(result['duration']) + 1.
            print('PASS: MPC slow descent, RRT stops on latch, no post-landing attitude output or RC resume')
        timer.shutdown()
        rospy.signal_shutdown('test finished')
        print('PASS: manual takeoff gate, no start dwell, actual RRT trajectory, no arrival dwell, AUTO.LAND, grounded/disarmed completion')
    finally:
        for worker in (scanner, timer):
            if worker is not None:
                worker.shutdown()
                worker.join(timeout=1.)
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for output in files:
            output.close()
        print('Mission test logs:', directory)


if __name__ == '__main__':
    main()
