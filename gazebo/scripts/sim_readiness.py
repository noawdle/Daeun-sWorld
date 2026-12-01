"""Bounded, actual sample readiness probes (not topic discovery alone)."""
import json
import sys
import time


def clock():
    from gz.transport13 import Node
    from gz.msgs10.clock_pb2 import Clock
    node=Node(); samples=[]
    def cb(msg):
        samples.append(msg.sim.sec+msg.sim.nsec/1e9)
    assert node.subscribe(Clock,'/world/vertiport/clock',cb)
    end=time.monotonic()+20
    while time.monotonic()<end:
        if len(samples)>2 and samples[-1]>samples[0]:
            node.unsubscribe('/world/vertiport/clock')
            print('Clock advancing:',samples[0],samples[-1],flush=True)
            return
        time.sleep(.1)
    raise RuntimeError('Gazebo simulation clock not advancing')


def receiving(samples, now):
    recent = [(at, stamp) for at, stamp in samples if now-at <= 3]
    return (len(recent) >= 5 and recent[-1][0]-recent[0][0] >= 2
            and now-recent[-1][0] < 1
            and all(b[1] > a[1] for a,b in zip(recent,recent[1:])))


def telemetry():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from px4_msgs.msg import VehicleLocalPosition,VehicleStatus
    rclpy.init(); node=rclpy.create_node('startup_telemetry_probe')
    samples={'vehicle_local_position':[],'vehicle_status':[]}; subscriptions={}
    end=time.monotonic()+35
    try:
        while time.monotonic()<end:
            for topic, types in node.get_topic_names_and_types():
                for key, cls in (('vehicle_local_position',VehicleLocalPosition),('vehicle_status',VehicleStatus)):
                    if topic in ('/fmu/out/'+key,'/fmu/out/'+key+'_v1') and topic not in subscriptions:
                        subscriptions[topic]=node.create_subscription(cls,topic,lambda msg,k=key:samples[k].append((time.monotonic(),msg.timestamp)),qos_profile_sensor_data)
            rclpy.spin_once(node,timeout_sec=.1)
            now=time.monotonic()
            if all(receiving(v, now) for v in samples.values()):
                print(json.dumps({k:{'messages':len(v),'hz':(len(v)-1)/(v[-1][0]-v[0][0]),'timestamp':v[-1][1]} for k,v in samples.items()}),flush=True)
                return
        raise RuntimeError('PX4 DDS telemetry did not become ready: '+json.dumps({k:len(v) for k,v in samples.items()}))
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    clock() if sys.argv[1]=='clock' else telemetry()
