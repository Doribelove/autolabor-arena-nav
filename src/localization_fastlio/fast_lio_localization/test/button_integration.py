#!/usr/bin/env python3
"""Run in a network-isolated ROS master with recorded cloud fixtures only."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:11525'
root = Path(sys.argv[1]); workspace = Path.cwd()
fixture = workspace/'validation/auto_initial_pose_20261107'
capture = json.loads((fixture/'capture.json').read_text())
cloud = np.load(fixture/'live_cloud.npy')
# One coherent registered accumulation is replayed at new test timestamps.
cloud = cloud[::3]
prior = np.load(fixture/'prior.npy')
pcd = root/'prior.pcd'
with pcd.open('wb') as f:
    f.write(('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%(len(prior),len(prior))).encode())
    f.write(np.column_stack((prior,np.zeros(len(prior)))).astype('<f4').tobytes())
rospy.init_node('button_integration_fixture')
cp = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
op = rospy.Publisher('/Odometry', Odometry, queue_size=1)
manual = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
seeds = []; states = []; auto_states = []
rospy.Subscriber('/fast_lio/automatic_initial_transform',TransformStamped,lambda m:seeds.append(m))
rospy.Subscriber('/fast_lio/localization_status',String,lambda m:states.append(m.data))
rospy.Subscriber('/fast_lio/auto_initialization_status',String,lambda m:auto_states.append(json.loads(m.data)))
stop = threading.Event(); fixture_mode = ['valid']
unrelated = np.random.default_rng(18).uniform(-8,8,(400,3))
def feed():
    while not stop.wait(.1) and not rospy.is_shutdown():
        if fixture_mode[0] == 'stale': continue
        now = rospy.Time.now(); h = Header(stamp=now,frame_id='camera_init')
        cp.publish(point_cloud2.create_cloud_xyz32(h, cloud if fixture_mode[0]=='valid' else unrelated))
        odom = Odometry();odom.header=h;odom.child_frame_id='body'
        odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=capture['xyz']
        q=odom.pose.pose.orientation;q.x,q.y,q.z,q.w=capture['quaternion'];op.publish(odom)
threading.Thread(target=feed,daemon=True).start()
children=[]
try:
    log=(root/'localizer.log').open('w')
    children.append(subprocess.Popen([str(workspace/'runtime/auto_pose_devel/lib/fast_lio_localization/fast_lio_map_localizer'),
        '_map_file:='+str(pcd),'_good_matches_required:=2'],stdout=log,stderr=subprocess.STDOUT))
    log=(root/'initializer.log').open('w')
    children.append(subprocess.Popen([sys.executable,'-B',str(workspace/'src/localization_fastlio/fast_lio_localization/scripts/automatic_initial_pose.py'),
        '_output:='+str(root/'initializer')],stdout=log,stderr=subprocess.STDOUT))
    rospy.wait_for_service('/fast_lio/auto_initialize',timeout=15)
    trigger=rospy.ServiceProxy('/fast_lio/auto_initialize',Trigger)
    time.sleep(3.)
    assert not seeds and auto_states[-1]['state']=='IDLE','startup must not perform matching'
    first=trigger();second=trigger()
    assert first.success and not second.success,'one request accepted; duplicate rejected'
    deadline=time.monotonic()+65
    while time.monotonic()<deadline and (not auto_states or auto_states[-1]['state']!='LOCALIZED'):time.sleep(.1)
    assert auto_states[-1]['state']=='LOCALIZED',str(auto_states[-1])
    assert len(seeds)==1, len(seeds)
    success=auto_states[-1]
    fixture_mode[0]='unrelated';time.sleep(3.)
    assert trigger().success
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        if auto_states[-1].get('attempt')==2 and not auto_states[-1]['busy']:break
        time.sleep(.1)
    assert auto_states[-1].get('attempt')==2 and not auto_states[-1]['busy']
    assert len(seeds)==1,'unmatched cloud must not reseed localization'
    failure=auto_states[-1]
    time.sleep(2.);assert auto_states[-1]['attempt']==2,'failure must not automatically retry'
    fixture_mode[0]='stale';time.sleep(1.5)
    assert not trigger().success,'stale data must not launch a search'
    fixture_mode[0]='valid';time.sleep(3.)
    assert trigger().success
    time.sleep(.2)
    pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp=rospy.Time.now()
    pose.pose.pose.position.x=-1.7;pose.pose.pose.position.y=-1.95;pose.pose.pose.orientation.w=1.
    manual.publish(pose)
    deadline=time.monotonic()+65
    while time.monotonic()<deadline:
        if auto_states[-1].get('attempt')==3 and not auto_states[-1]['busy']:break
        time.sleep(.1)
    assert auto_states[-1]['state']=='MANUAL_OVERRIDE',str(auto_states[-1])
    assert len(seeds)==1,'manual override must discard the pending automatic result'
    report=dict(idle_without_seed=True, duplicate_rejected=True, localized=success,
        unmatched_input=failure, seed_messages=len(seeds), failure_no_retry=True, stale_request_rejected=True,
        manual_override_preserved=True,
        isolated_ros_master=os.environ['ROS_MASTER_URI'], used_real_captured_cloud=True, physical_control=False)
    (root/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
finally:
    stop.set()
    for p in children:p.terminate()
    for p in children:
        try:p.wait(timeout=10)
        except subprocess.TimeoutExpired:p.kill();p.wait()
