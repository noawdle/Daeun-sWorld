import copy
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from vertiport_sim.autoland_core import AutolandCore, ai_safety
from vertiport_sim.camera_geometry import pixel_to_ground, world_to_pixel
from vertiport_sim.judge_core import landing_gate

K = [400,0,320,0,400,240,0,0,1]
Q = {'w':1,'x':0,'y':0,'z':0}


def inputs():
    t = {'t_sample':100, 'connected':True, 'valid':True, 'source':'sim', 'state':'HOVER',
         'position_m':{'x':0.,'y':0.,'z':4.}, 'velocity_mps':{'x':0.,'y':0.,'z':0.},
         'px4':{'armed':True,'landed':False,'failsafe':False}}
    p = {'source':'AI','models_ready':True,'geometry_ready':True,'t':100,'capture_wall':100,'fod':[],
         'landing_pad':{'detected':True,'conf':.94,'position_valid':True,'position_m':{'x':0.,'y':0.,'z':0.}}}
    return t,p


def test_clear_approach_alignment_descent_touchdown():
    c = AutolandCore(); t,p = inputs()
    assert c.start(t,100)
    assert not c.start(t,100)
    history, commands = [], []
    for _ in range(8):
        command = c.tick(t,p,ai_safety(p,100),100)
        history.append(c.state)
        if command: commands.append(command['command'])
        if c.land_sent: t['state']='LANDING'
    assert history[:7] == ['SEARCH_PAD','PAD_DETECTED','SAFETY_CHECK','APPROACH_PAD','ALIGN_PAD','SAFETY_CHECK','DESCEND']
    assert commands == ['HOLD','GOTO','LAND']
    t['px4']['landed']=True
    c.tick(t,p,ai_safety(p,100),100)
    assert c.state=='TOUCHDOWN'


@pytest.mark.parametrize('kind', ['person','vehicle','fod','mixed'])
def test_hazard_start_enabled_then_hold_no_land(kind):
    c=AutolandCore();t,p=inputs()
    assert c.start(t,100)
    objects=[{'id':kind,'type': k,'x':0.,'y':0.} for k in (['person','vehicle','fod'] if kind=='mixed' else [kind])]
    safety=landing_gate({'t':100,'frame':'ENU','world_ready':True,'scene_valid':True,
                         'pad':{'x':0,'y':0,'size_m':3},'objects':objects},t,gt_age=0,telemetry_age=0,now=100)
    commands=[c.tick(t,p,safety,100) for _ in range(8)]
    assert safety['decision']=='NO_LAND' and c.state=='HOLD'
    assert not any(x and x['command']=='LAND' for x in commands)


@pytest.mark.parametrize('failure',['fod','stale','model','geometry','pad','override'])
def test_descent_stops(failure):
    c=AutolandCore();t,p=inputs();c.start(t,100)
    for _ in range(7):c.tick(t,p,ai_safety(p,100),100)
    assert c.state=='DESCEND'
    t['state']='LANDING'
    if failure=='fod':p['fod']=[{'class':'FOD','position_valid':False}]
    if failure=='stale':p['capture_wall']=90
    if failure=='model':p['models_ready']=False
    if failure=='geometry':p['geometry_ready']=False
    if failure=='pad':p['landing_pad']['position_valid']=False
    if failure=='override':t['state']='OVERRIDE'
    cmd=c.tick(t,p,ai_safety(p,100),100)
    assert c.state==('ABORTED' if failure=='override' else 'HOLD')
    assert cmd is None if failure=='override' else cmd['command']=='HOLD'
    assert c.tick(t,p,{'decision':'LAND_OK'},100) is None  # never auto-resume


def test_no_pad_timeout():
    c=AutolandCore();t,p=inputs();c.start(t,100)
    c.tick(t,p,ai_safety(p,100),100)
    p['landing_pad']={'detected':False}
    t['t_sample']=p['t']=p['capture_wall']=109
    assert c.tick(t,p,ai_safety(p,109),109)['command']=='HOLD'
    assert 'timeout' in c.reason


@pytest.mark.parametrize('rpy,expected', [((0,math.pi/2,0),(0,0,0)),((0,math.pi/4,0),(4,0,0))])
def test_camera_center_down_and_forward_45(rpy, expected):
    pos=(0,0,4)
    point=pixel_to_ground(320,240,K,pos,Q,mount_xyz=(0,0,0),mount_rpy=rpy)
    assert point==pytest.approx(expected,abs=1e-6)
    uv=world_to_pixel(point,K,pos,Q,mount_xyz=(0,0,0),mount_rpy=rpy)
    assert uv==pytest.approx((320,240))


def test_forward45_rotates_with_yaw_and_mount_translation():
    q={'w':math.sqrt(.5),'z':math.sqrt(.5),'x':0,'y':0}
    point=pixel_to_ground(320,240,K,(1,2,4),q,mount_xyz=(.2,0,-.1),mount_rpy=(0,math.pi/4,0))
    assert point==pytest.approx((1,6.1,0))
    assert pixel_to_ground(320,240,K,(0,0,4),Q,mount_rpy=(0,0,0)) is None
    assert pixel_to_ground(320,240,[0]*9,(0,0,4),Q) is None
    assert pixel_to_ground(float('nan'),240,K,(0,0,4),Q) is None
    assert pixel_to_ground(320,240,K,(0,0,4),{'w':0,'x':0,'y':0,'z':0}) is None


def test_fod_detection_world_object_and_unprojectable():
    from vertiport_sim.perception_core import detection
    tel={'position_m':{'x':1.,'y':2.,'z':4.},'orientation_q':Q}
    d=detection('FOD',[310,230,330,250],.91,1,100,K,tel,(0,0,0),(0,math.pi/4,0),0)
    assert d['id']=='fod-ai-1' and d['confidence']==.91 and d['source']=='AI'
    assert d['position_valid'] and d['x']==pytest.approx(5) and d['y']==pytest.approx(2)
    bad=detection('FOD',[310,230,330,250],.91,1,100,K,tel,(0,0,0),(0,0,0),0)
    assert not bad['position_valid'] and bad['position_m'] is None and 'x' not in bad


def test_sim_gt_policy_does_not_leak_into_real():
    t,p=inputs();p['fod']=[{'class':'FOD','position_valid':False}]
    for source,expected in [('sim','SAFETY_CHECK'),('real','HOLD')]:
        c=AutolandCore(sim_fod_from_ground_truth=True);t['source']=source;c.start(t,100)
        for _ in range(3):c.tick(t,p,{'decision':'LAND_OK'},100)
        assert c.state==expected
    assert ai_safety(p,100)['decision']=='NO_LAND'
    assert ai_safety(p,100,check_fod=False)['decision']=='LAND_OK'


def test_terminal_pad_track_is_bounded_and_still_checks_fod():
    c=AutolandCore();t,p=inputs();c.start(t,100)
    for _ in range(7):c.tick(t,p,ai_safety(p,100),100)
    t['state']='TOUCHDOWN';t['px4']['mode']='AUTO_LAND';t['position_m']['z']=.3
    p['landing_pad']={'detected':False,'position_valid':False}
    assert c.terminal_track_valid(t,100.5)
    assert ai_safety(p,100.5,allow_tracked_pad=True)['decision']=='LAND_OK'
    c.tick(t,p,ai_safety(p,100.5,allow_tracked_pad=True),100.5)
    assert c.state=='DESCEND'
    p['fod']=[{'position_valid':False}]
    assert ai_safety(p,100.5,allow_tracked_pad=True)['decision']=='NO_LAND'
    assert not c.terminal_track_valid(t,102.1)
    t['position_m']['z']=1
    assert not c.terminal_track_valid(t,100.5)
    t['position_m']['z']=.3;t['position_m']['x']=1
    assert not c.terminal_track_valid(t,100.5)
    t['position_m']['x']=0;t['state']='LANDING';t['px4']['mode']='OFFBOARD'
    assert not c.terminal_track_valid(t,100.5)


def test_camera_sim_epoch_maps_to_wall_without_comparing_px4_epoch():
    from vertiport_sim.perception_core import image_wall_stamp
    assert image_wall_stamp(20.1,'sim',(20.2,1796100000.2),1796100000.25)==pytest.approx(1796100000.1)
    assert image_wall_stamp(20.1,'sim',None,1796100000.25) is None
    assert image_wall_stamp(19.,'sim',(20.2,1796100000.2),1796100000.25) is None
    assert image_wall_stamp(20.1,'sim',(20.2,1796100000.2),1796100002.25) is None
    assert image_wall_stamp(1796100000.1,'real',None,1796100000.25)==1796100000.1
    assert image_wall_stamp(20.1,'real',None,1796100000.25) is None


def test_explicit_request_can_take_over_stationary_manual_position_hold():
    c=AutolandCore();t,p=inputs();t['source']='real';t['state']='OVERRIDE';t['px4']['mode']='POSCTL'
    assert c.start(t,100)
    action=c.tick(t,p,ai_safety(p,100),100)
    assert action=={'command':'GOTO','x':0.,'y':0.,'z':4.}
    assert c.state=='SEARCH_PAD'
    # Once running, a later pilot override must abort rather than fight the pilot.
    c.tick(t,p,ai_safety(p,100),100)
    assert c.state=='ABORTED'
    t['velocity_mps']['x']=1
    assert not AutolandCore().start(t,100)
