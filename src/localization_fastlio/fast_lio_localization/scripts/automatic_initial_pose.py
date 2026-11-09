#!/usr/bin/env python3
"""Button-triggered global initialization; never publish motion or TF."""
from collections import deque
import json
from pathlib import Path
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from scipy.spatial.transform import Rotation

from global_pose_search import GlobalPoseSearch, voxel


def matrix(pose):
    t = np.eye(4)
    q, p = pose.orientation, pose.position
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = [p.x, p.y, p.z]
    return t


def points(message):
    return np.asarray(list(point_cloud2.read_points(message,
        field_names=('x', 'y', 'z'), skip_nans=True)), dtype=np.float64).reshape(-1, 3)


class Initializer:
    def __init__(self):
        self.lock = threading.RLock()
        self.scans = deque(maxlen=20)
        self.odoms = deque(maxlen=120)
        self.prior = None
        self.localizer_state = ''
        self.busy = False
        self.requested = threading.Event()
        self.manual_revision = 0
        self.request_revision = 0
        self.attempt = 0
        self.output = Path(rospy.get_param('~output', '/tmp/automatic_initial_pose'))
        self.output.mkdir(parents=True, exist_ok=True)
        self.status = rospy.Publisher('/fast_lio/auto_initialization_status', String, queue_size=1, latch=True)
        self.seed = rospy.Publisher('/fast_lio/automatic_initial_transform', TransformStamped, queue_size=1)
        self.subscriptions = [
            rospy.Subscriber('/fast_lio_localization/prior_map', PointCloud2, self.map_received, queue_size=1),
            rospy.Subscriber('/cloud_registered', PointCloud2, self.scan_received, queue_size=2),
            rospy.Subscriber('/Odometry', Odometry, self.odom_received, queue_size=30),
            rospy.Subscriber('/fast_lio/localization_status', String, self.state_received, queue_size=1),
            rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.manual_received, queue_size=1)]
        self.service = rospy.Service('/fast_lio/auto_initialize', Trigger, self.request)

    def request(self, _):
        with self.lock:
            if self.busy:
                return TriggerResponse(False, '正在匹配，请等待本次结果')
            if self.prior is None or len(self.scans) < 10 or not self.odoms:
                return TriggerResponse(False, '需要旧地图、实时点云和里程计')
            age = (rospy.Time.now()-self.scans[-1].header.stamp).to_sec()
            if not 0 <= age < 1.:
                return TriggerResponse(False, '当前雷达数据未更新，请先恢复数据连接')
            self.busy = True
            self.request_revision = self.manual_revision
            self.requested.set()
        return TriggerResponse(True, '已开始本次自动匹配；失败后不会自动重试')

    def manual_received(self, _):
        with self.lock: self.manual_revision += 1

    def map_received(self, m):
        if m.header.frame_id != 'map': return
        with self.lock: self.prior = m

    def scan_received(self, m):
        if m.header.frame_id != 'camera_init': return
        with self.lock: self.scans.append(m)

    def odom_received(self, m):
        if m.header.frame_id != 'camera_init' or m.child_frame_id != 'body': return
        with self.lock: self.odoms.append(m)

    def state_received(self, m):
        with self.lock: self.localizer_state = m.data

    def report(self, state, details=None):
        value = dict(state=state, busy=self.busy, attempt=self.attempt,
                     stamp=rospy.Time.now().to_sec(), details=details or {})
        text = json.dumps(value, default=lambda v: v.tolist() if isinstance(v, np.ndarray) else str(v))
        self.status.publish(String(data=text))
        (self.output/'status.json').write_text(text+'\n')
        rospy.loginfo('Automatic initial pose: %s %s', state, text[:220])

    def capture(self, count=10):
        with self.lock:
            if len(self.scans) < count or not self.odoms: return None
            scans = list(self.scans)[-count:]; odoms = list(self.odoms)
        last = scans[-1]
        age = (rospy.Time.now()-last.header.stamp).to_sec()
        if not 0 <= age < 1.: return None
        odom = min(odoms, key=lambda m: abs((m.header.stamp-last.header.stamp).to_sec()))
        if abs((odom.header.stamp-last.header.stamp).to_sec()) > .1: return None
        t = matrix(odom.pose.pose)
        world = voxel(np.concatenate([points(m) for m in scans]), .1)
        body = (world-t[:3, 3])@t[:3, :3]
        return body, t, last.header.stamp

    def run(self):
        self.report('IDLE')
        search = None
        while not rospy.is_shutdown():
            if not self.requested.wait(.2): continue
            self.requested.clear()
            self.attempt += 1
            final_state, details = 'ERROR', {}
            try:
                with self.lock: prior, revision = self.prior, self.request_revision
                capture = self.capture()
                if prior is None or capture is None:
                    raise ValueError('实时点云或同步里程计不可用')
                if search is None:
                    search = GlobalPoseSearch(points(prior))
                body, odom_body, stamp = capture
                self.report('SEARCHING', dict(points=len(body)))
                result = search.search(body, self.report)
                path = self.output/('attempt_%03d_%d.json'%(self.attempt, time.time_ns()))
                path.write_text(json.dumps(result, default=lambda v: v.tolist(), indent=2)+'\n')
                best = result['best']
                details = dict(overlap=best['overlap'], rmse=best['rmse'], score=best['score'], margin=best['margin'])
                if not best['accepted']:
                    final_state = 'AMBIGUOUS_OR_NO_MATCH'
                    continue
                map_odom = best['transform']@np.linalg.inv(odom_body)
                current = self.capture(1)
                if current is None: raise ValueError('搜索完成后雷达数据不新鲜')
                fresh_body, fresh_odom_body, fresh_stamp = current
                fresh = voxel(fresh_body, .2)
                fresh = fresh[(np.linalg.norm(fresh[:, :2], axis=1) < 30.) & (np.linalg.norm(fresh, axis=1) > .6)]
                t = map_odom@fresh_odom_body
                dist, _ = search.tree.query(fresh@t[:3, :3].T+t[:3, 3])
                good = dist < .5
                overlap = float(good.mean()) if len(good) else 0.
                rmse = float(np.sqrt(np.mean(dist[good]**2))) if good.any() else 1e9
                if overlap < .65 or rmse > .28:
                    final_state = 'FRESH_SCAN_REJECTED'; details = dict(overlap=overlap, rmse=rmse)
                    continue
                with self.lock:
                    if self.manual_revision != revision:
                        final_state = 'MANUAL_OVERRIDE'; continue
                    if self.prior is not prior:
                        final_state = 'ERROR'; details = dict(reason='搜索期间旧地图发生变化，请重新点击匹配')
                        search = None; continue
                if self.seed.get_num_connections() == 0:
                    raise ValueError('定位器尚未连接自动初值接口')
                msg = TransformStamped()
                msg.header.frame_id = 'map'; msg.child_frame_id = 'camera_init'
                # Use the board-origin acquisition time, avoiding a tiny
                # cross-host clock skew making a fresh seed appear future-dated.
                msg.header.stamp = fresh_stamp
                msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map_odom[:3, 3]
                q = Rotation.from_matrix(map_odom[:3, :3]).as_quat()
                msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = q
                self.seed.publish(msg)
                self.report('HANDED_TO_LOCALIZER', dict(overlap=overlap, rmse=rmse, margin=best['margin'],
                    map_to_odom=map_odom, map_to_body=t, search_elapsed_s=result['elapsed_s']))
                deadline = time.monotonic()+15.
                seen_aligning = False
                final_state = 'LOCALIZER_NOT_CONFIRMED'
                while not rospy.is_shutdown() and time.monotonic() < deadline:
                    with self.lock: state, manual = self.localizer_state, self.manual_revision
                    if manual != revision:
                        final_state = 'MANUAL_OVERRIDE'; break
                    seen_aligning |= state.startswith('state=ALIGNING;')
                    if seen_aligning and state.startswith('state=LOCALIZED;'):
                        final_state = 'LOCALIZED'; details['localizer_status'] = state; break
                    rospy.sleep(.05)
            except Exception as exc:
                details = dict(reason=str(exc))
                final_state = 'AMBIGUOUS_OR_NO_MATCH' if str(exc).startswith('insufficient') else 'ERROR'
            finally:
                with self.lock: self.busy = False
                self.report(final_state, details)


if __name__ == '__main__':
    rospy.init_node('automatic_initial_pose')
    initializer = Initializer()
    try:
        initializer.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        initializer.report('ERROR', dict(reason=str(exc)))
        raise
