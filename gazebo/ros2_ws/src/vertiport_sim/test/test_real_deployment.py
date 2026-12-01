import copy
import os
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vertiport_sim.real_config import load_config, ros_parameters
from vertiport_sim.real_readiness import real_readiness
from vertiport_sim.inference_backend import load_models
from vertiport_sim.perception_core import detection

ROOT=Path(__file__).resolve().parents[5]


def calibrated():
    return {'camera': {'source':'/dev/video0', 'calibrated':True,
        'intrinsics':{'width':640,'height':480,'fx':400.,'fy':400.,'cx':320.,'cy':240.},
        'extrinsics':{'translation_m':[0.,0.,0.],'roll_deg':0.,'pitch_deg':45.,'yaw_deg':0.}},
        'frame':{'origin_offset_enu':[0.,0.,0.],'ground_z':0.,'gear_height_m':0.24}}


def read(tmp_path,data):
    path=tmp_path/'camera.yaml';path.write_text(yaml.safe_dump(data))
    return load_config(path)


@pytest.mark.parametrize('source,backend',[('/dev/video2','auto'),('rtsp://camera/live','auto'),('nvarguscamerasrc ! appsink','gstreamer')])
def test_camera_config_and_projection(tmp_path,source,backend):
    data=calibrated();data['camera'].update(source=source,backend=backend)
    c=read(tmp_path,data)
    assert c['camera']['source']==source and c['calibrated']
    obj=detection('FOD',[310,230,330,250],.91,1,100,c['K'],
        {'position_m':{'x':0.,'y':0.,'z':4.},'orientation_q':{'w':1.,'x':0.,'y':0.,'z':0.}},c['mount_xyz'],c['mount_rpy'],0)
    assert obj['x']==pytest.approx(4) and obj['z']==0


@pytest.mark.parametrize('field',['fx','fy','width','height'])
def test_claimed_calibration_requires_valid_intrinsics(tmp_path,field):
    data=calibrated();data['camera']['intrinsics'][field]=None
    with pytest.raises(ValueError):read(tmp_path,data)


def test_unmeasured_example_preview_only():
    c=load_config(ROOT/'deploy/jetson/real_camera.example.yaml')
    assert not c['calibrated'] and c['K'] is None
    params=ros_parameters(c)['/**']['ros__parameters']
    assert not params['real_camera_calibrated'] and not params['commands_enabled']
    obj=detection('FOD',[1,2,3,4],.9,1,100,None,None,c['mount_xyz'],c['mount_rpy'],0)
    assert not obj['position_valid'] and 'x' not in obj


def test_env_camera_override(tmp_path,monkeypatch):
    monkeypatch.setenv('VERTIPORT_CAMERA_SOURCE','/dev/video7')
    assert read(tmp_path,calibrated())['camera']['source']=='/dev/video7'


def test_calibrated_requires_origin(tmp_path):
    d=calibrated();d['frame']['origin_offset_enu']=None
    with pytest.raises(ValueError):read(tmp_path,d)


def readiness_inputs():
    return ({'source':'real','connected':True,'valid':True,'t_sample':100},
            {'source':'AI','t':100,'capture_wall':100,'models_ready':True,'camera_calibrated':True,'geometry_ready':True,'fod':[]})


def ready(t,p,**kw):
    return real_readiness(t,p,100,**({'camera_age':0.1,'calibrated':True,'commands':True}|kw))


def test_fod_does_not_disable_start_readiness():
    t,p=readiness_inputs();p['fod']=[{'class':'FOD','position_valid':False}]
    assert ready(t,p)['real_ready']


@pytest.mark.parametrize('fault',['sim','stale','disconnected','invalid','models','image','calibration','commands','camera','geometry'])
def test_real_fail_closed(fault):
    t,p=readiness_inputs();kwargs={}
    if fault=='sim':t['source']='sim'
    if fault=='stale':t['t_sample']=98
    if fault=='disconnected':t['connected']=False
    if fault=='invalid':t['valid']=False
    if fault=='models':p['models_ready']=False
    if fault=='image':p['capture_wall']=98
    if fault=='calibration':kwargs['calibrated']=False
    if fault=='commands':kwargs['commands']=False
    if fault=='camera':kwargs['camera_age']=2
    if fault=='geometry':p['geometry_ready']=False
    assert not ready(t,p,**kwargs)['real_ready']


def test_missing_models_never_download(tmp_path):
    with pytest.raises(ValueError,match='Missing local'):load_models(str(tmp_path/'pad.pt'),str(tmp_path/'fod.pt'))


def test_world_preflight_from_unrelated_directory(tmp_path):
    result=subprocess.run(['bash',str(ROOT/'gazebo/scripts/run_sim.sh'),'--check'],cwd=tmp_path,text=True,capture_output=True)
    assert result.returncode==0 and str(ROOT/'gazebo/sim/worlds/vertiport.sdf') in result.stdout


def test_missing_world_fails_before_px4(tmp_path):
    scripts=tmp_path/'scripts';scripts.mkdir()
    for name in ('run_sim.sh',): (scripts/name).write_text((ROOT/'gazebo/scripts'/name).read_text())
    (tmp_path/'versions.env').write_text((ROOT/'gazebo/versions.env').read_text())
    result=subprocess.run(['bash',str(scripts/'run_sim.sh'),'--check'],text=True,capture_output=True)
    assert result.returncode==1 and 'ERROR: vertiport world file not found:' in result.stderr


def test_nonzero_ground_sets_commander_and_altitude_reference(tmp_path):
    data=calibrated();data['frame']['ground_z']=5.
    params=ros_parameters(read(tmp_path,data))['/**']['ros__parameters']
    assert params['pad_z']==5. and params['touchdown_alt']==5.5
    assert params['z_min']==6. and params['gear_height_m']==.24
