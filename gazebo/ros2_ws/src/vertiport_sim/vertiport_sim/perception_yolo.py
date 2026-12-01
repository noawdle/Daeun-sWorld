"""Actual YOLO inference in ROS Python backend, preserving perception schema 1.1.

Both weights must be explicit local files; never download or substitute models.
ROS camera Image + CameraInfo inputs also support a calibrated Jetson camera driver.
"""
from array import array
import json
import os
import threading
import time
from pathlib import Path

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
               'geometry_ready': False, 'landing_pad': {'detected': False}, 'fod': [], 'error': self.error}
        out.update(kw)
        self.pub.publish(String(data=json.dumps(out, allow_nan=False)))

    def _run(self):
        try:
            if not all(Path(p).is_file() for p in (self.pad_path, self.fod_path)):
                raise ValueError('Set VERTIPORT_PAD_MODEL_PATH and VERTIPORT_FOD_MODEL_PATH to local weights')
            from ultralytics import YOLO
            pad, fod = YOLO(self.pad_path), YOLO(self.fod_path)
            if 'landing_pad' not in pad.names.values() or 'FOD' not in fod.names.values():
                raise ValueError('Required classes landing_pad / FOD are missing')
            self.models = (pad, fod)
            self.error = None
        except Exception as e:
            self.error = f'Model loading failed: {e}'
        while not self.stop_event.wait(1/max(1, self.rate)):
            try:
                self._infer()
            except Exception as e:
                self.error = f'Inference unavailable: {e}'
                self._publish()

    def _infer(self):
        with self.lock:
            item = self.frames.pop() if self.frames else None
            poses = list(self.poses)
        if self.models is None or self.info is None:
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
        if (not tel or abs(tel['t_sample']-acquisition) > 0.2 or not fresh(tel.get('t_sample'), time.time())
                or not tel.get('valid') or not tel.get('orientation_q') or not fresh(acquisition, time.time())):
            self.error = f"Camera/telemetry pose synchronization unavailable (poses={len(poses)}, image_age={time.time()-acquisition:.3f}, pose_delta={None if tel is None else round(tel['t_sample']-acquisition, 3)})"
            return
        captured = acquisition
        if self.mode != 'sim' and not self.calibrated:
            self.error = 'REAL camera extrinsics/calibration not confirmed'
            self._publish(capture_wall=captured)
            return
        import cv2
        import numpy as np
        if img.encoding not in ('rgb8', 'bgr8') or (img.width, img.height) != (self.info.width, self.info.height):
            raise ValueError('Camera encoding or calibration resolution mismatch')
        frame = np.frombuffer(bytes(img.data), dtype=np.uint8).reshape(img.height, img.step)[:, :img.width*3].reshape(img.height,img.width,3).copy()
        if img.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        K = list(self.info.k)
        if any(self.info.d):
            if self.info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                raise ValueError('Unsupported camera distortion model')
            frame = cv2.undistort(frame, np.array(K).reshape(3,3), np.array(self.info.d))
        pad, fod = {'detected': False}, []
        t0 = time.time()
        for model, cls in zip(self.models, ('landing_pad', 'FOD')):
            result = model.predict(frame, conf=0.5, verbose=False)[0]
            for box in result.boxes:
                if model.names[int(box.cls.item())] != cls:
                    continue
                bbox = [float(v) for v in box.xyxy[0].tolist()]
                conf = float(box.conf.item())
                obj = detection(cls, bbox, conf, len(fod)+1, captured, K, tel, self.xyz, self.rpy, self.ground_z)
                if cls == 'landing_pad':
                    if conf > pad.get('conf', 0):
                        pad = {'detected': True, **obj}
                else:
                    fod.append(obj)
                a,b,c,d = map(int,bbox)
                cv2.rectangle(frame,(a,b),(c,d),(0,0,255) if cls=='FOD' else (0,255,0),2)
                cv2.putText(frame,f'{cls} {conf:.2f}',(a,max(15,b-4)),cv2.FONT_HERSHEY_SIMPLEX,0.5,(255,255,255),1)
        self.error = None
        self._publish(capture_wall=captured, t_img=stamp, geometry_ready=True, landing_pad=pad, fod=fod,
                      latency_ms=(time.time()-t0)*1000, drone_pose=tel.get('position_m'))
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
