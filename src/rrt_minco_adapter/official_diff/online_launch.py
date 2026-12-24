"""Derive only the planner node from the pinned upstream LiDAR experiment."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

workspace = Path(sys.argv[1])
root = workspace/'src/diff_planner/plan_manage/launch'
experiment = ET.parse(root/'exp/run_exp_single_lio.launch')
values = {a.get('name'): a.get('value') for a in experiment.findall('include/arg')}
values.update(drone_id='0', odom_topic='/UAV0/diff/odom', cloud_topic='/UAV0/fast_lio/cloud_registered',
              map_resolution='0.1', inflation_size='0.3', virtual_ground='0.4', virtual_ceil='1.5',
              max_vel='0.5', max_acc='0.8', max_jer='4.0', planning_horizon='3.5')
node = ET.parse(root/'include/advanced_param_exp.xml').find('node')
node.attrib.update(name='diff_online_native', pkg='rrt_minco_adapter', type='diff_online.sh',
                   required='true', clear_params='true')
for item in node:
    for key, text in item.attrib.items():
        for name, value in values.items():
            text = text.replace('$(arg '+name+')', value)
        if '$(arg ' in text:
            raise ValueError(text)
        item.set(key, text)
# The upstream feasibility cost is soft. Check the output separately.
overrides = {'grid_map/frame_id':'UAV0/camera_init', 'fsm/mondify_final_goal':'false',
             'manager/polyTraj_piece_length':'1.0',
             'optimization/weight_feasibility':'1000000.0'}
for name, value in overrides.items():
    node.find("param[@name='%s']" % name).set('value', value)
# Keep the real sensor origin even when the preview uses a virtual hover height.
for remap in node.findall('remap'):
    if remap.get('from') == '~grid_map/odom':
        remap.set('to', '/UAV0/fast_lio/Odom_high_freq')
    elif remap.get('from') in ('~planning/trajectory', '~planning/heartbeat'):
        remap.set('to', '/UAV0/diff/'+remap.get('from').split('/')[-1])
    elif remap.get('from').startswith('~planning/broadcast'):
        remap.set('to', '/UAV0/diff/'+remap.get('from').split('/')[-1])
ET.SubElement(node, 'remap', {'from':'/goal', 'to':'/UAV0/diff/goal'})
launch = ET.Element('launch')
launch.append(node)
ET.ElementTree(launch).write(workspace/'native.launch')
