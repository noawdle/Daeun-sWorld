"""Explicit SITL-only flight regression. Run after run_sim.sh; never accepts REAL source."""
import json
import os
from pathlib import Path
import time
import urllib.request

BASE='http://127.0.0.1:8080/api/'


def get(path,body=None):
    request=urllib.request.Request(BASE+path,data=None if body is None else json.dumps(body).encode(),
                                   headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(request,timeout=4) as response:return json.load(response)


def wait(check,seconds=30):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        value=check()
        if value:return value
        time.sleep(.2)
    raise AssertionError('Runtime condition timed out')


def command(name,**params):
    assert get('telemetry').get('ext',{}).get('source')=='sim','SITL source required'
    response=get('command',{'command':name,'request_id':f'validation-{time.time()}', 'parameters':params})
    assert response['accepted'],response


def scenario(name):
    get('scenario',{'op':'apply','name':name})
    wait(lambda:(s:=get('scene')).get('scenario')==name and s.get('objects_valid'))


if __name__=='__main__':
    assert get('health')['simulation_ready']
    command('set_target',x=.6,y=.3,z=4.24,yaw=15,frame='GAZEBO_WORLD_ENU')
    wait(lambda:get('telemetry')['flight_mode']=='HOVER',40)
    wait(lambda:get('autoland')['perception']['landing_pad'].get('position_valid'))
    results=[]
    for name in ('S1_person','S2_vehicle','S3_fod','S5_mixed'):
        scenario(name)
        assert get('autoland')['start_ready']
        command('start_autoland')
        wait(lambda:get('autoland')['state']=='HOLD')
        a,t=get('autoland'),get('telemetry')
        assert a['safety']['decision']=='NO_LAND' and t['ext']['last_command']['command']=='HOLD'
        results.append({'scenario':name,'state':a['state'],'safety':a['safety']})
        print('PASS',name,'NO_LAND -> HOLD',flush=True)
    scenario('S0_clear')
    command('start_autoland')
    trace=[]
    deadline=time.monotonic()+45
    while time.monotonic()<deadline:
        a,t=get('autoland'),get('telemetry')
        trace.append({'state':a['state'],'altitude':t['altitude_m'],'timestamp':t['timestamp']})
        if a['state'] in ('TOUCHDOWN','HOLD','ABORTED'):break
        time.sleep(.2)
    assert a['state']=='TOUCHDOWN',a['reason']
    wait(lambda:get('telemetry')['armed'] is False,10)
    samples=[];start=time.monotonic()
    for _ in range(50):
        scheduled=start+len(samples)*.1
        time.sleep(max(0,scheduled-time.monotonic()))
        s=get('scene');p=get('perception')
        samples.append({'at':time.monotonic(),'timestamp':s['drone']['timestamp'],'perception_t':p.get('t')})
    duration=samples[-1]['at']-samples[0]['at']
    rates={'scene_poll_hz':(len(samples)-1)/duration,
           'unique_telemetry_hz':(len({s['timestamp'] for s in samples})-1)/duration,
           'unique_ai_hz':(len({s['perception_t'] for s in samples})-1)/duration}
    result={'startup':'bash scripts/run_sim.sh','health':get('health'),'hazards':results,
            'clear_trace':trace,'final_telemetry':get('telemetry'),'rates':rates,
            'real_hardware_verified':False}
    destination=Path(os.environ.get('VERTIPORT_VALIDATION_OUTPUT', Path(__file__).resolve().parents[1]/'docs/startup_onboard_validation_2026-12-01.json'))
    destination.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print('PASS CLEAR -> TOUCHDOWN, disarmed',rates,flush=True)
    print(destination,flush=True)
