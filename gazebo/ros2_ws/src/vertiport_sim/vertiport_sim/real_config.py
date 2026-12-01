"""Validated onboard configuration. No simulation origin or camera calibration fallback."""
import math
import os


def numbers(value, count):
    return isinstance(value, (list, tuple)) and len(value) == count and all(
        type(v) in (int, float) and math.isfinite(v) for v in value)


def load_config(path):
    import yaml
    with open(path) as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or not isinstance(data.get('camera'), dict):
        raise ValueError('Expected camera mapping in REAL config')
    cam = data['camera']
    cam['source'] = os.getenv('VERTIPORT_CAMERA_SOURCE') or os.getenv('VERTIPORT_JETSON_CAMERA_SOURCE') or cam.get('source', '')
    if not isinstance(cam['source'], (str, int)) or str(cam['source']) == '':
        raise ValueError('Camera source is required')
    cam['source'] = str(cam['source'])
    if cam.get('backend', 'auto') not in ('auto', 'gstreamer'):
        raise ValueError('camera.backend must be auto or gstreamer')
    intr = cam.get('intrinsics') or {}
    extr = cam.get('extrinsics') or {}
    K = [intr.get('fx'), 0, intr.get('cx'), 0, intr.get('fy'), intr.get('cy'), 0, 0, 1]
    rpy = [extr.get(k) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]
    xyz = extr.get('translation_m')
    dims = [intr.get('width'), intr.get('height')]
    intrinsic_ok = (numbers(K, 9) and K[0] > 0 and K[4] > 0
                    and all(type(v) is int and v > 0 for v in dims))
    D = intr.get('D', [])
    distortion_ok = (numbers(D, len(D)) if isinstance(D, list) else False) and intr.get('distortion_model', 'plumb_bob') in ('plumb_bob','rational_polynomial')
    frame = data.get('frame') or {}
    origin = frame.get('origin_offset_enu')
    ground = frame.get('ground_z')
    gear = frame.get('gear_height_m')
    frame_ok = (numbers(origin, 3) and type(ground) in (int,float) and math.isfinite(ground)
                and type(gear) in (int,float) and math.isfinite(gear) and 0 <= gear < 0.5)
    calibrated = cam.get('calibrated') is True
    complete = intrinsic_ok and distortion_ok and numbers(xyz,3) and numbers(rpy,3) and frame_ok
    if calibrated and not complete:
        raise ValueError('calibrated=true requires finite intrinsics, measured extrinsics and frame origin/ground_z')
    return {**data, 'camera': cam, 'calibrated': calibrated and complete,
            'K': K if intrinsic_ok else None, 'D': D if distortion_ok else [],
            'mount_xyz': [float(v) for v in xyz] if numbers(xyz,3) else [0.,0.,0.],
            'mount_rpy': [math.radians(x) for x in rpy] if numbers(rpy,3) else [0.,0.,0.],
            'gear_height_m': float(gear) if frame_ok else 0.,
            'origin': [float(v) for v in origin] if frame_ok else [0.,0.,0.], 'ground_z': float(ground) if frame_ok else 0.}


def ros_parameters(config, *, commands=False, host='0.0.0.0', port=8080):
    """Zero placeholders are preview-only; geometry remains explicitly invalid."""
    return {'/**': {'ros__parameters': {
        'source': 'real', 'vehicle_id': os.getenv('VERTIPORT_VEHICLE_ID','PX4-REAL-01'),
        'gear_height_m': config['gear_height_m'], 'touchdown_alt': config['ground_z'] + 0.5,
        'z_min': config['ground_z'] + 1.0, 'z_max': config['ground_z'] + 30.0,
        'require_complete_telemetry': True, 'origin_offset_enu': config['origin'], 'pad_z': config['ground_z'],
        'camera_mount_xyz': config['mount_xyz'], 'camera_mount_rpy': config['mount_rpy'],
        'real_camera_calibrated': config['calibrated'], 'http_host': host, 'http_port': int(port),
        'commands_enabled': commands, 'gazebo_safety_source': 'ai',
        'rate_hz': 20.0}},
        'vertiport_perception_yolo': {'ros__parameters': {'rate_hz': float(os.getenv('VERTIPORT_AI_HZ','5'))}}}
