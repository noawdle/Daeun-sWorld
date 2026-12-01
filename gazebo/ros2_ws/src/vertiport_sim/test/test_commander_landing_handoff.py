"""AUTO_LAND must own trajectory; a revoked lease must still retake HOLD."""
import os
import sys
import time
from types import SimpleNamespace

sys.path[:0] = [os.path.join(os.path.dirname(__file__), 'fake_ros'),
                os.path.join(os.path.dirname(__file__), '..')]
from vertiport_sim.commander_core import CommanderCore, VehicleState
from vertiport_sim.commander_node import CommanderNode


def make_node(allowed):
    vs=VehicleState(connected=True, pos=(0,0,.3), armed=True, landed=False, auto_land=True)
    core=CommanderCore()
    core.state='TOUCHDOWN'
    core.sp=vs.pos
    core.observe(vs)
    published=[]
    node=SimpleNamespace(core=core, px4=SimpleNamespace(vehicle_state=lambda:vs),
        _last_t=time.monotonic(), _landing_allowed=lambda:allowed,
        _publish_offboard=lambda *args:published.append(args), _vehicle_command=lambda *args:None,
        _last_logged_state='TOUCHDOWN', _tick_n=0, _state_div=10,
        get_logger=lambda:SimpleNamespace(info=lambda *args:None), _publish_state=lambda:None)
    return node,published


def test_px4_auto_land_not_overwritten_by_offboard_nan_velocity():
    node,published=make_node(True)
    CommanderNode._tick(node)
    assert node.core.state=='TOUCHDOWN'
    assert published==[]


def test_revoked_permit_stops_auto_land_and_reenters_offboard_hold():
    node,published=make_node(False)
    CommanderNode._tick(node)
    assert node.core.state=='HOLD'
    assert published and published[0][0]==(0,0,.3)
