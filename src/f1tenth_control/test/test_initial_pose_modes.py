"""Exercise both startup modes and launch wiring without ROS/DDS."""
import ast
import math
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'f1tenth_control/localization_startup.py'
LAUNCH = ROOT/'launch/car_saved_localization.launch.py'


def pose(frame='map'):
    return NS(header=NS(frame_id=frame, stamp=None), pose=NS(pose=NS(
        position=NS(x=1., y=2., z=0.),
        orientation=NS(x=0., y=0., z=0., w=1.)), covariance=[0.]*36))


def startup(automatic):
    tree = ast.parse(SOURCE.read_text())
    tree.body = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))]
    env = dict(Node=object, math=math, time=time, _RVIZ_YAW_VARIANCE=.06853891909122467,
               PoseWithCovarianceStamped=pose)
    exec(compile(tree, str(SOURCE), 'exec'), env)
    node = env['LocalizationStartup'].__new__(env['LocalizationStartup'])
    node.auto_initial_pose = automatic
    node.pose = env['startup_pose'](0., 0., 0.)
    node.stage = 'publish'
    node.pose_sent = False
    node.announced = False
    node.sent = []
    node.messages = []
    node.pose_pub = NS(publish=node.sent.append)
    node.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: NS(sec=10, nanosec=0)))
    node.get_parameter = lambda key: NS(value=0.)
    node.get_logger = lambda: NS(info=lambda msg, **kw: node.messages.append(msg),
                                 warning=lambda msg, **kw: node.messages.append(msg))
    return node


def test_origin_mode_publishes_identity_once_and_finishes():
    node = startup(True)
    node.tick()
    assert node.stage == 'done' and node.pose_sent
    node.tick()
    assert len(node.sent) == 1
    msg = node.sent[0]
    assert msg.header.frame_id == 'map'
    assert (msg.pose.pose.position.x, msg.pose.pose.position.y) == (0., 0.)
    assert (msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) == (0., 1.)


def test_manual_mode_never_publishes_an_automatic_origin():
    node = startup(False)
    node.tick()
    assert node.stage == 'wait_initial' and not node.pose_sent
    node.tick()
    assert not node.sent
    node.initial_cb(pose())
    assert node.stage == 'done' and node.pose_sent
    assert not node.sent  # the user's message is handled directly by SLAM
    node.pose_cb(NS(header=NS(frame_id='map')))
    assert node.announced


def test_manual_mode_ignores_early_and_invalid_pose_requests():
    node = startup(False)
    node.stage = 'fusion'
    node.initial_cb(pose())
    assert not node.pose_sent and node.stage == 'fusion'
    node.stage = 'wait_initial'
    for msg in (pose('odom'), pose()):
        if msg.header.frame_id == 'map':
            msg.pose.pose.orientation.w = 0.
        node.initial_cb(msg)
        assert not node.pose_sent and node.stage == 'wait_initial'
    msg = pose()
    msg.pose.pose.position.x = float('nan')
    node.initial_cb(msg)
    assert not node.pose_sent


def test_automatic_mode_preserves_custom_numeric_pose():
    node = startup(True)
    node.pose.update(x=2.5, y=-.4, qz=math.sin(.3), qw=math.cos(.3))
    node.tick()
    msg = node.sent[0]
    assert (msg.pose.pose.position.x, msg.pose.pose.position.y) == (2.5, -.4)
    assert msg.pose.pose.orientation.z == math.sin(.3)


def test_tf_history_is_relative_to_latest_sample_not_computer_now():
    node = startup(True)
    node.scan_period = .05
    latest_ns = 9_927_000_000  # a legitimate 73 ms delay at a 20 Hz EKF
    lookups = []

    class FakeTime:
        def __init__(self, nanoseconds=0):
            self.nanoseconds = nanoseconds

        def __sub__(self, duration):
            return FakeTime(self.nanoseconds-int(duration.seconds*1e9))

    def lookup(parent, child, stamp):
        lookups.append(stamp.nanoseconds)
        if stamp.nanoseconds > latest_ns:
            raise LookupError('extrapolation into the future')
        return NS(header=NS(stamp=NS(sec=9, nanosec=927_000_000)))

    namespace = node.transform_covers_scan.__func__.__globals__
    namespace.update(Time=FakeTime, Duration=lambda **kw: NS(**kw), TransformException=LookupError)
    node.tf = NS(lookup_transform=lookup)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    assert node.transform_covers_scan()
    assert lookups == [0, latest_ns-50_000_000]


def configure_launch(tmp_path, monkeypatch, automatic, require):
    tree = ast.parse(LAUNCH.read_text())
    tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'configure']
    monkeypatch.setenv('ROS_DOMAIN_ID', '51')
    options = dict(car='car1', graph='graph', auto_initial_pose=automatic,
                   require_initial_pose=require, initial_x='1.', initial_y='-2.', initial_yaw='.5',
                   imu_topic='/sensors/imu/raw', odom_topic='/odom', imu_frame_override='base_link',
                   gyro_units='deg_s', wheel_vx_sign='-1.', ekf_frequency='20.')
    wrap = lambda *a, **kw: kw
    env = dict(os=os, Path=Path, yaml=yaml,
               tempfile=NS(NamedTemporaryFile=lambda **kw: tempfile.NamedTemporaryFile(dir=tmp_path, **kw)),
               LaunchConfiguration=lambda key: NS(perform=lambda context: context[key]),
               get_profile=lambda car: {'domain': 51},
               get_package_share_directory=lambda package: str(tmp_path),
               localization_params=lambda *args: {'slam_toolbox': {'ros__parameters': {}}},
               LogInfo=wrap, RegisterEventHandler=wrap, OnShutdown=wrap,
               OpaqueFunction=wrap, IncludeLaunchDescription=wrap,
               PythonLaunchDescriptionSource=lambda path: path, Node=wrap)
    exec(compile(tree, str(LAUNCH), 'exec'), env)
    nodes = env['configure'](options)
    return {node['executable']: node for node in nodes if 'executable' in node}


@pytest.mark.parametrize('automatic,require,expected', [('true', 'true', True),
                                                       ('true', 'false', False),
                                                       ('false', 'false', True)])
def test_launch_passes_modes_and_manual_requires_an_initial_pose(tmp_path, monkeypatch, automatic, require, expected):
    nodes = configure_launch(tmp_path, monkeypatch, automatic, require)
    assert nodes['slam_pose']['parameters'][0]['require_initial_pose'] is expected
    settings = nodes['localization_startup']['parameters'][0]
    assert settings['auto_initial_pose'] is (automatic == 'true')
    assert (settings['initial_x'], settings['initial_y'], settings['initial_yaw']) == (1., -2., .5)
