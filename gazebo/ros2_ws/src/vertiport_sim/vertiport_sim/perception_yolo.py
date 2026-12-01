"""Actual YOLO inference in ROS Python backend, preserving perception schema 1.1.

Both weights must be explicit local files; never download or substitute models.
ROS camera Image + CameraInfo inputs also support a calibrated Jetson camera driver.
"""
from array import array
import json
import os
import threading
import time
from .inference_backend import load_models

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock

from . import frames
from .autoland_core import fresh


from .perception_core import detection, image_wall_stamp

class PerceptionYOLO(Node):
    def __init__(self):
        super().__init__('vertiport_perception_yolo')
        p = self.declare_parameter
        self.mode = p('source', 'sim').value
        self.xyz = list(p('camera_mount_xyz', list(frames.CAMERA_MOUNT_XYZ)).value)
        self.rpy = list(p('camera_mount_rpy', list(frames.CAMERA_MOUNT_RPY)).value)
        self.calibrated = bool(p('real_camera_calibrated', False).value)
        self.ground_z = float(p('pad_z', 0.0).value)
        self.rate = float(p('rate_hz', 5.0).value)
        self.pad_path = p('pad_model_path', os.getenv('VERTIPORT_PAD_MODEL_PATH', '')).value
        self.fod_path = p('fod_model_path', os.getenv('VERTIPORT_FOD_MODEL_PATH', '')).value
        self.info, self.tel = None, None
        self.sim_clock = None
        self.frames, self.poses = [], []
        self.lock = threading.Lock()
        self.error = 'Models loading'
        self.models = None
        self.logged_devices = set()
        self.pub = self.create_publisher(String, '/vertiport/perception', 10)
        self.pub_img = self.create_publisher(Image, '/vertiport/perception/image', 5)
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_subscription(Image, p('camera_topic', '/camera/down/image_raw').value, self._image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('camera_info_topic', '/camera/down/camera_info').value, self._info, qos_profile_sensor_data)
        self.create_subscription(String, '/vertiport/telemetry', self._tel, 10)
        self.stop_event = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _on_clock(self, m):
        self.sim_clock = (m.clock.sec + m.clock.nanosec*1e-9, time.time())

    def _info(self, m):
        self.info = m

    def _tel(self, m):
        try:
            t = json.loads(m.data)
            with self.lock:
                self.tel = t
                self.poses.append(t)
                self.poses = self.poses[-100:]
        except (ValueError, TypeError):
            pass

    def _image(self, m):
        with self.lock:
            self.frames[:] = [(m, time.time())]

    def _publish(self, **kw):
        out = {'type': 'perception', 'schema': '1.1', 'source': 'AI', 'frame': 'ENU',
               't': time.time(), 'capture_wall': None, 'models_ready': self.models is not None,
               'camera_calibrated': self.mode == 'sim' or self.calibrated, 'geometry_ready': False, 'landing_pad': {'detected': False}, 'fod': [], 'error': self.error}
        out.update(kw)
        self.pub.publish(String(data=json.dumps(out, allow_nan=False)))

    def _run(self):
        try:
            self.models = load_models(self.pad_path, self.fod_path, os.getenv('VERTIPORT_INFERENCE_BACKEND', 'ultralytics'))
            self.error = None
        except Exception as e:
            self.error = f'Model loading failed: {e}'
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                self._infer()
            except Exception as e:
                self.error = f'Inference unavailable: {e}'
                self._publish()
            self.stop_event.wait(max(0.001, 1/max(1, self.rate) - (time.monotonic()-started)))

    def _infer(self):
        with self.lock:
            item = self.frames.pop() if self.frames else None
            poses = list(self.poses)
        if self.models is None:
            self._publish()
            return
        if item is None:
            return  # Keep original timestamp; consumers expire the last sample after 1 s.
        img, captured = item
        stamp = img.header.stamp.sec + img.header.stamp.nanosec*1e-9
        # PX4 DDS time sync can change t_px4 from boot time to Unix time.
        # Map Gazebo image acquisition time using a fresh /clock receipt pair;
        # match to telemetry wall sample time, never compare incompatible epochs.
        acquisition = image_wall_stamp(stamp, self.mode, self.sim_clock, time.time())
        if acquisition is None:
            self.error = 'Camera clock unavailable or frame delayed'
            return  # Reject this frame; never refresh an older result's timestamp.
        poses = [t for t in poses if isinstance(t.get('t_sample'), (int, float))]
        tel = min(poses, key=lambda t: abs(t['t_sample']-acquisition)) if poses else None
        pose_ok = bool(tel and abs(tel['t_sample']-acquisition) <= 0.2
                       and fresh(tel.get('t_sample'), time.time()) and tel.get('valid')
                       and tel.get('connected') and tel.get('orientation_q')
                       and (self.mode == 'sim' or tel.get('source') == 'real'))
        geometry_ok = pose_ok and self.info is not None and (self.mode == 'sim' or self.calibrated)
        captured = acquisition
        import cv2
        import numpy as np
        if img.encoding not in ('rgb8', 'bgr8'):
            raise ValueError('Camera encoding or calibration resolution mismatch')
        frame = np.frombuffer(bytes(img.data), dtype=np.uint8).reshape(img.height, img.step)[:, :img.width*3].reshape(img.height,img.width,3).copy()
        if img.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        K = list(self.info.k) if self.info else None
        geometry_ok = bool(geometry_ok and (img.width, img.height) == (self.info.width, self.info.height)
                           and K[0] > 0 and K[4] > 0)
        if geometry_ok and any(self.info.d):
            if self.info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                raise ValueError('Unsupported camera distortion model')
            frame = cv2.undistort(frame, np.array(K).reshape(3,3), np.array(self.info.d))
        pad, fod = {'detected': False}, []
        t0 = time.time()
        for model, cls in zip(self.models, ('landing_pad', 'FOD')):
            result = model.predict(frame, conf=0.5, verbose=False)[0]
            if cls not in self.logged_devices:
                self.get_logger().info(f'{cls} inference succeeded on device={model.predictor.device}')
                self.logged_devices.add(cls)
            for box in result.boxes:
                if model.names[int(box.cls.item())] != cls:
                    continue
                bbox = [float(v) for v in box.xyxy[0].tolist()]
                conf = float(box.conf.item())
                obj = detection(cls, bbox, conf, len(fod)+1, captured, K, tel if geometry_ok else None, self.xyz, self.rpy, self.ground_z)
                if cls == 'landing_pad':
                    if conf > pad.get('conf', 0):
                        pad = {'detected': True, **obj}
                else:
                    fod.append(obj)
                a,b,c,d = map(int,bbox)
                cv2.rectangle(frame,(a,b),(c,d),(0,0,255) if cls=='FOD' else (0,255,0),2)
                cv2.putText(frame,f'{cls} {conf:.2f}',(a,max(15,b-4)),cv2.FONT_HERSHEY_SIMPLEX,0.5,(255,255,255),1)
        self.error = None if geometry_ok else 'Preview only: calibration/pose unavailable'
        self._publish(capture_wall=captured, t_img=stamp, geometry_ready=geometry_ok, landing_pad=pad, fod=fod,
                      latency_ms=(time.time()-t0)*1000, drone_pose=tel.get('position_m') if geometry_ok else None)
        out = Image()
        out.header = img.header
        out.width, out.height, out.encoding, out.step = img.width, img.height, 'bgr8', img.width*3
        out.data = array('B', frame.tobytes())
        self.pub_img.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionYOLO()
    try:
        rclpy.spin(node)
    finally:
        node.stop_event.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
