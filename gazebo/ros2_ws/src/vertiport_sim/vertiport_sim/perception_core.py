"""Pure AI detection to common world-object schema conversion."""
from . import camera_geometry as cg


def detection(cls, bbox, conf, index, stamp, K, tel, xyz, rpy, ground_z):
    u, v = (bbox[0]+bbox[2])/2, (bbox[1]+bbox[3])/2
    point = cg.pixel_to_ground(u, v, K, tel['position_m'], tel['orientation_q'], ground_z,
                              mount_xyz=xyz, mount_rpy=rpy) if tel is not None and K is not None else None
    pos = dict(zip(('x','y','z'), point)) if point is not None else None
    return {'id': f'{cls.lower()}-ai-{index}', 'class': cls, 'conf': conf, 'confidence': conf,
            'bbox_xyxy': bbox, 'center_px': {'u': u, 'v': v}, 'timestamp': stamp,
            'source': 'AI', 'position_valid': pos is not None, 'position_m': pos,
            **(pos or {})}



def image_wall_stamp(stamp, source, clock, now):
    """Map image acquisition into telemetry wall time, rejecting delayed sim clocks."""
    from .autoland_core import fresh
    if source != 'sim':
        return stamp if fresh(stamp, now) else None
    if not clock or not fresh(clock[1], now, 0.5) or abs(stamp-clock[0]) > 0.3:
        return None
    result = clock[1] + stamp-clock[0]
    return result if fresh(result, now) else None
