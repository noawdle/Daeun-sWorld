"""REAL Bridge readiness/command gate with fake ROS, no hardware or simulation fallback."""
import copy
import json
import os
import sys
import time
HERE=os.path.dirname(os.path.abspath(__file__))
sys.path[:0]=[os.path.join(HERE,'fake_ros'),os.path.join(HERE,'..'),HERE]
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from fake_px4 import load_params
from vertiport_sim.http_bridge import HttpBridge

rclpy.reset();rclpy.init();rclpy.VT[0]=time.monotonic()
load_params(os.path.join(HERE,'..','config','vertiport.yaml'),{
    'vertiport_http_bridge':{'source':'real','http_port':18082,'commands_enabled':True,'real_camera_calibrated':True}})
bridge=HttpBridge()
listener=Node('real_command_sink')
commands=[]
listener.create_subscription(String,'/vertiport/command',lambda msg:commands.append(json.loads(msg.data)),10)
now=time.time()
t={'source':'real','t_sample':now,'connected':True,'valid':True,'state':'HOVER',
   'rpy_rad':{'roll':0.,'pitch':0.,'yaw':0.},'velocity_mps':{'x':0.,'y':0.,'z':0.},
   'position_m':{'x':0.,'y':0.,'z':4.},'px4':{'armed':True,'landed':False,'failsafe':False}}
p={'source':'AI','t':now,'capture_wall':now,'models_ready':True,'geometry_ready':True,'camera_calibrated':True,
   'landing_pad':{'detected':True,'conf':.94,'position_valid':True,'position_m':{'x':0.,'y':0.,'z':0.}},
   'fod':[{'class':'FOD','position_valid':False}]}
bridge._on_tel(String(data=json.dumps({**t,'source':'sim'})))
assert bridge.tel.data is None
bridge._on_tel(String(data=json.dumps(t)));bridge.perc.set(p)
image=Image();image.width=640;image.height=480;image.encoding='rgb8';image.step=1920;image.data=b''
bridge.streams['camera_down'].update(image)
bridge.gt.set({'objects':[{'id':'sim-fod','type':'fod','x':9.,'y':9.}]})
assert bridge.api_scene()[1]['scenario_objects']==[]
assert not bridge.api_scenario({'op':'apply','name':'S0_clear'})[1]['ok']
assert bridge.api_health()[1]['real_ready'] and not bridge.api_health()[1]['simulation_ready']
assert bridge.api_autoland()[1]['start_ready']  # FOD must not disable request
assert bridge.api_command({'command':'start_autoland'})[1]['accepted']
for _ in range(3):
    bridge._autoland_tick()
    rclpy.drain()
assert bridge.autoland.state=='HOLD' and bridge.autoland_safety()['decision']=='NO_LAND'
assert not any(c['command']=='LAND' for c in commands)
bridge.real_calibrated=False
assert not bridge.api_autoland()[1]['start_ready']
assert not bridge.api_command({'command':'start_autoland'})[1]['accepted']
assert bridge.safety_decision()['decision']=='HOLD'
bridge.real_calibrated=True
bridge.tel.set({**t,'t_sample':now-5})
assert not bridge.api_health()[1]['real_ready']
bridge.commands_enabled=False
assert bridge.api_command({'command':'hover'})[1]['code']=='COMMANDS_DISABLED'
bridge.httpd.shutdown();bridge.httpd.server_close();rclpy.shutdown()
print('PASS REAL readiness, FOD request -> HOLD/no LAND, calibration, stale telemetry, sim rejection, backend commands flag')
