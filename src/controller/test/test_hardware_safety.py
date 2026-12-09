"""Controller callback tests without ROS or the PyTorch optimizer."""
import ast
import time
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

SOURCE = Path(__file__).resolve().parents[1]/'controller/hardware_controller.py'
tree = ast.parse(SOURCE.read_text())
tree.body = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ControllerNode']

def message():
    return NS(header=NS(stamp=None, frame_id=''), drive=NS(speed=0., steering_angle=0.))

env = dict(Node=object, R=R, np=np, time=time, AckermannDriveStamped=message)
exec(compile(tree, str(SOURCE), 'exec'), env)
C = env['ControllerNode']

def controller(mode='waypoint'):
    c=C.__new__(C)
    c.received={};c.stamps={};c.health={'fusion':False,'localization':False};c.reset_stamp=0
    c.timeouts={'scan':.3,'state':.3,'fusion':.5,'localization':.5}
    c.commands=[];c.states=[];c.calls=[]
    c.ctrl_pub=NS(publish=lambda msg:c.commands.append((msg.drive.speed,msg.drive.steering_angle)))
    c.get_clock=lambda:NS(now=lambda:NS(nanoseconds=10_000_000_000,to_msg=lambda:stamp()))
    c.mppi_ctrl=NS(mode=mode,v_lim=4.,delta_lim=.52,save_scan=lambda msg:None,
                   reset_state=c.states.append,execute=lambda:(c.calls.append(1) or (.8,.1)))
    return c

def stamp(ns=10_000_000_000):return NS(sec=ns//1_000_000_000,nanosec=ns%1_000_000_000)
def pose(frame='map',ns=10_000_000_000):
    return NS(header=NS(frame_id=frame,stamp=stamp(ns)),pose=NS(position=NS(x=4.,y=-2.,z=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
def scan(ns=10_000_000_000):
    return NS(header=NS(frame_id='laser',stamp=stamp(ns)),ranges=[1.,2.,3.],
              angle_min=-1.,angle_increment=.1,range_min=.05,range_max=10.)
def healthy():
    c=controller();c.process_scan(scan());c.process_pose(pose())
    c.fusion_ready(NS(data=True));c.localization_ready(NS(data=True));return c

def test_startup_no_inputs_only_stops():
    c=controller();c.controller_execute();assert c.commands==[(0.,0.)];assert not c.calls

def test_good_map_pose_and_inputs_allow_unchanged_command():
    c=healthy();c.controller_execute();assert c.commands[-1]==(.8,.1);assert c.states[-1]==[4.,-2.,0.]

@pytest.mark.parametrize('key',['scan','state','fusion','localization'])
def test_stale_input_stops(key):
    c=healthy();c.received[key]-=1.;c.controller_execute();assert c.commands[-1]==(0.,0.);assert not c.calls

@pytest.mark.parametrize('frame',['odom',''])
def test_waypoint_rejects_non_map_pose(frame):
    c=healthy();c.process_pose(pose(frame));c.controller_execute();assert c.commands[-1]==(0.,0.)

@pytest.mark.parametrize('ns',[0,9_000_000_000,11_000_000_000])
def test_scan_zero_stale_future_stops(ns):
    c=healthy();c.process_scan(scan(ns));c.controller_execute();assert c.commands[-1]==(0.,0.)

def test_duplicate_scan_does_not_keep_controller_alive():
    c=healthy();c.process_scan(scan());assert not c.data_available()

def test_reset_guess_does_not_overwrite_map_state_or_use_missing_point_field():
    c=healthy();old=list(c.states)
    request=pose();request.pose=NS(pose=request.pose)
    c.reset_pose(request);assert c.states==old;assert not c.data_available()
    c.process_pose(pose(ns=10_000_000_001));c.localization_ready(NS(data=True))
    assert c.data_available()

def test_nonfinite_pose_stops():
    c=healthy();m=pose(ns=10_000_000_001);m.pose.position.x=float('nan');c.process_pose(m)
    assert not c.data_available();assert c.commands[-1]==(0.,0.)

@pytest.mark.parametrize('answer',[(float('nan'),0.),(.8,float('inf')),(5.,0.),(.8,.7)])
def test_invalid_optimizer_result_stops(answer):
    c=healthy();c.mppi_ctrl.execute=lambda:answer;c.controller_execute();assert c.commands[-1]==(0.,0.)

def test_compute_exception_stops_before_propagating():
    c=healthy()
    def fail():raise RuntimeError('optimizer failed')
    c.mppi_ctrl.execute=fail
    with pytest.raises(RuntimeError):c.controller_execute()
    assert c.commands[-1]==(0.,0.)

def test_inputs_expiring_during_computation_stop():
    c=healthy()
    def slow():c.received['scan']-=1.;return .8,.1
    c.mppi_ctrl.execute=slow;c.controller_execute();assert c.commands[-1]==(0.,0.)

def test_reactive_uses_odom_without_localization_ready():
    c=controller('reactive');c.process_scan(scan());c.fusion_ready(NS(data=True))
    m=pose('odom');m.child_frame_id='base_link';m.pose=NS(pose=m.pose)
    c.process_odom(m);c.controller_execute();assert c.commands[-1]==(.8,.1)
