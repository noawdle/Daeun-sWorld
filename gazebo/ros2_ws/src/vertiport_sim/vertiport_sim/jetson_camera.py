"""Optional Jetson OpenCV camera adapter. No default device or fake calibration.

VERTIPORT_JETSON_CAMERA_SOURCE: URL, /dev/videoN, or numeric device index.
VERTIPORT_CAMERA_CALIBRATION: JSON file {width,height,K,D,distortion_model}.
Alternatively use a ROS camera driver publishing calibrated Image/CameraInfo.
"""
from array import array
import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class JetsonCamera(Node):
    def __init__(self):
        super().__init__('vertiport_jetson_camera')
        p = self.declare_parameter
        from .real_config import load_config
        config_path = os.getenv('VERTIPORT_REAL_CONFIG')
        self.backend = 'auto'
        self.calibration = None
        if config_path:
            config = load_config(config_path)
            self.source = config['camera']['source']
            self.backend = config['camera'].get('backend', 'auto')
            if config['K'] is not None:
                intr = config['camera']['intrinsics']
                self.calibration = {'width': intr['width'], 'height': intr['height'],
                                    'K': config['K'], 'D': config['D'],
                                    'distortion_model': intr.get('distortion_model','plumb_bob')}
        else:
            self.source = str(p('camera_source', os.getenv('VERTIPORT_CAMERA_SOURCE') or os.getenv('VERTIPORT_JETSON_CAMERA_SOURCE', '')).value)
            calibration = p('calibration_file', os.getenv('VERTIPORT_CAMERA_CALIBRATION', '')).value
            if calibration:
                with open(calibration) as f:
                    self.calibration = json.load(f)
        if not self.source:
            raise ValueError('Jetson camera source is required')
        self.pub = self.create_publisher(Image, p('camera_topic', '/camera/down/image_raw').value, qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, p('camera_info_topic', '/camera/down/camera_info').value, qos_profile_sensor_data)
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import cv2
        source = int(self.source) if self.source.isdigit() else self.source
        cap = cv2.VideoCapture(source, cv2.CAP_GSTREAMER if self.backend == 'gstreamer' else cv2.CAP_ANY)
        if not cap.isOpened():
            self.get_logger().error('CAMERA DISCONNECTED: capture open failed')
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        try:
            while not self.stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    self.stop.wait(0.1)
                    continue
                c = self.calibration
                h, w = frame.shape[:2]
                if c and (w,h) != (c['width'],c['height']):
                    self.get_logger().error('Camera resolution does not match calibration')
                    self.stop.wait(1)
                    continue
                img = Image()
                img.header.stamp = self.get_clock().now().to_msg()
                img.header.frame_id = 'camera_optical_frame'
                img.width, img.height, img.step, img.encoding = w,h,w*3,'bgr8'
                img.data = array('B', frame.tobytes())
                info = CameraInfo()
                info.header = img.header
                info.width, info.height = w,h
                if c:
                    info.k = [float(x) for x in c['K']]
                    info.d = [float(x) for x in c['D']]
                    info.distortion_model = c['distortion_model']
                    self.info.publish(info)
                self.pub.publish(img)
        finally:
            cap.release()


def main(args=None):
    rclpy.init(args=args)
    node = JetsonCamera()
    try:
        rclpy.spin(node)
    finally:
        node.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
