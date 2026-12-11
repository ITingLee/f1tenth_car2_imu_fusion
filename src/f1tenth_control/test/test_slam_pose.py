"""Exercise adapter callbacks/watchdog without requiring ROS/DDS on the test host."""
import ast
import copy
import math
from pathlib import Path
import time
from types import SimpleNamespace as NS


SOURCE = Path(__file__).resolve().parents[1]/'f1tenth_control/slam_pose.py'
tree = ast.parse(SOURCE.read_text())
tree.body = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SlamPose']


def pose_message():
    return NS(header=NS(frame_id='', stamp=NS(sec=0, nanosec=0)),
              pose=NS(position=NS(x=0., y=0., z=0.), orientation=None))


env = dict(Node=object, math=math, time=time, copy=copy,
           PoseStamped=pose_message, Bool=lambda **kw: NS(**kw),
           Time=lambda: None, TransformException=LookupError)
exec(compile(tree, str(SOURCE), 'exec'), env)
SlamPose = env['SlamPose']


def odom(sec=10, nanosec=0, frame='odom', child='base_link'):
    return NS(header=NS(frame_id=frame, stamp=NS(sec=sec, nanosec=nanosec)),
              child_frame_id=child)


def adapter():
    node = SlamPose.__new__(SlamPose)
    node.p = dict(odom_timeout=.3, fusion_timeout=.5, scan_timeout=.5)
    node.require_initial_pose = False
    node.initial_pose_ns = None
    node.initial_pose_matched = True
    node.map_tf_advanced = False
    node.odom = None
    node.odom_arrival = None
    node.fusion_arrival = None
    node.fusion_ok = False
    node.scan_stamp_ns = 10_000_000_000
    node.scan_arrival = time.monotonic()
    node.last_status = None
    node.last_published_stamp = None
    node.messages = []
    node.readiness = []
    node.pose_pub = NS(publish=node.messages.append)
    node.ready_pub = NS(publish=lambda msg: node.readiness.append(msg.data))
    node.get_logger = lambda: NS(info=lambda *a, **k: None, warning=lambda *a, **k: None)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    # Deliberately not the odometry pose: output must use SLAM's map transform.
    node.transform = NS(header=NS(stamp=NS(sec=9, nanosec=950_000_000)), transform=NS(
        translation=NS(x=4., y=-2., z=0.),
        rotation=NS(x=0., y=0., z=math.sin(.25), w=math.cos(.25))))
    node.lookups = []

    def lookup(*args):
        node.lookups.append(args)
        return node.transform

    node.tf = NS(lookup_transform=lookup)
    node.odom_cb(odom())
    node.fusion_cb(NS(data=True))
    return node


def assert_not_ready(node):
    node.tick()
    assert node.readiness[-1] is False
    assert not node.messages


def test_map_pose_uses_slam_transform_and_preserves_tf_timestamp():
    node = adapter()
    node.tick()
    msg = node.messages[-1]
    assert node.lookups[-1][:2] == ('map', 'base_link')
    assert msg.header.frame_id == 'map'
    assert (msg.pose.position.x, msg.pose.position.y) == (4., -2.)
    assert msg.pose.orientation.z == math.sin(.25)
    assert msg.header.stamp.sec == 9 and msg.header.stamp.nanosec == 950_000_000
    assert node.readiness[-1] is True
    # Publishing must not alias TF objects that later callbacks may change.
    node.transform.transform.rotation.z = 0.
    node.transform.header.stamp.sec = 11
    assert msg.pose.orientation.z == math.sin(.25)
    assert msg.header.stamp.sec == 9


def test_missing_or_stale_fusion_disables_pose_output():
    for state in ('false', 'missing', 'stale'):
        node = adapter()
        if state == 'false':
            node.fusion_cb(NS(data=False))
        elif state == 'missing':
            node.fusion_arrival = None
        else:
            node.fusion_arrival -= 1.
        assert_not_ready(node)


def test_stale_odom_arrival_disables_pose_output():
    node = adapter()
    node.odom_arrival -= 1.
    assert_not_ready(node)


def test_missing_stale_or_bad_scan_disables_pose_output():
    for state in ('missing', 'stale_arrival', 'zero', 'old', 'future'):
        node = adapter()
        if state == 'missing':
            node.scan_arrival = None
        elif state == 'stale_arrival':
            node.scan_arrival -= 1.
        else:
            node.scan_stamp_ns = {'zero': 0, 'old': 9_000_000_000,
                                  'future': 11_000_000_000}[state]
        assert_not_ready(node)


def test_repeated_scans_cannot_refresh_watchdog():
    node = adapter()
    before = node.scan_arrival
    msg = NS(header=NS(frame_id='laser', stamp=NS(sec=10, nanosec=0)), ranges=[1.])
    node.scan_cb(msg)
    assert node.scan_arrival == before
    msg.header.stamp.nanosec = 1
    node.scan_cb(msg)
    assert node.scan_stamp_ns == 10_000_000_001
    msg.ranges = []
    node.scan_cb(msg)
    assert node.scan_arrival is None


def test_zero_old_future_odom_stamps_rejected():
    for sec in (0, 9, 11):
        node = adapter()
        node.odom = odom(sec=sec)
        assert_not_ready(node)


def test_fresh_odom_cannot_hide_stale_or_invalid_tf_stamp():
    for sec in (0, 9, 11):
        node = adapter()
        node.transform.header.stamp = NS(sec=sec, nanosec=0)
        assert_not_ready(node)


def test_missing_tf_disables_pose_output_and_can_recover():
    node = adapter()
    original = node.tf.lookup_transform

    def missing(*args):
        raise LookupError('No map transform')

    node.tf.lookup_transform = missing
    assert_not_ready(node)
    node.tf.lookup_transform = original
    node.tick()
    assert node.readiness[-1] is True


def test_invalid_translation_or_quaternion_rejected():
    for field in ('nan', 'zero_quaternion'):
        node = adapter()
        if field == 'nan':
            node.transform.transform.translation.x = float('nan')
        else:
            node.transform.transform.rotation = NS(x=0., y=0., z=0., w=0.)
        assert_not_ready(node)


def test_duplicate_tf_not_republished_as_new_measurement():
    node = adapter()
    node.tick()
    node.tick()
    assert len(node.messages) == 1
    assert node.readiness[-1] is True


def test_bad_odom_frame_clears_readiness():
    for frame, child in (('map', 'base_link'), ('odom', 'wrong')):
        node = adapter()
        node.odom_cb(odom(frame=frame, child=child))
        assert_not_ready(node)


def test_duplicate_and_reordered_odom_do_not_refresh_arrival():
    node = adapter()
    before = node.odom_arrival
    node.odom_cb(odom())
    node.odom_cb(odom(sec=9))
    assert node.odom_arrival == before


def test_loss_after_ready_marks_not_ready_without_new_pose():
    node = adapter()
    node.tick()
    node.fusion_cb(NS(data=False))
    node.tick()
    assert node.readiness == [True, False]
    assert len(node.messages) == 1


def test_saved_localization_publishes_from_a_scan_without_moving():
    node = adapter()
    node.require_initial_pose = True
    node.initial_pose_matched = False
    assert_not_ready(node)
    request = NS(header=NS(frame_id='map'), pose=NS(pose=NS(
        position=NS(x=0., y=0.), orientation=NS(x=0., y=0., z=0., w=1.))))
    node.initial_cb(request)
    # The scan that was already in hand is not newer than the origin request.
    assert_not_ready(node)
    node.scan_stamp_ns = 10_000_000_001
    node.tick()
    assert node.readiness[-1] is True
    assert node.messages[-1].header.stamp.nanosec == 1
    # A later frozen map TF must not keep the pose alive once SLAM has advanced it.
    node.map_tf_advanced = True
    node.transform.header.stamp = NS(sec=9, nanosec=0)
    node.scan_stamp_ns = 10_000_000_002
    node.tick()
    assert node.readiness[-1] is False
    assert len(node.messages) == 1


def test_initial_pose_in_wrong_frame_does_not_arm_saved_localization():
    node = adapter()
    node.require_initial_pose = True
    node.initial_pose_matched = False
    request = NS(header=NS(frame_id='odom'), pose=NS(pose=NS(
        position=NS(x=3., y=2.), orientation=NS(x=0., y=0., z=0., w=1.))))
    node.initial_cb(request)
    assert node.initial_pose_ns is None
    assert_not_ready(node)


def test_manual_reposition_resets_previous_map_tf_progress():
    node = adapter()
    node.require_initial_pose = True
    node.map_tf_advanced = True
    node.last_published_stamp = 9_950_000_000
    request = NS(header=NS(frame_id='map'), pose=NS(pose=NS(
        position=NS(x=1., y=-2.), orientation=NS(x=0., y=0., z=0., w=1.))))
    node.initial_cb(request)
    assert node.initial_pose_ns == 10_000_000_000
    assert node.map_tf_advanced is False
    assert node.last_published_stamp is None
    assert_not_ready(node)  # needs a scan newer than this positioning request
