"""Hardware/config readiness, independent of FOD or pad detection verdict."""
from .autoland_core import fresh


def real_readiness(tel, perception, now, *, camera_age=None, calibrated=False, commands=False):
    tel, p = tel or {}, perception or {}
    real = tel.get('source') == 'real'
    tfresh = real and fresh(tel.get('t_sample'), now)
    pfresh = p.get('source') == 'AI' and fresh(p.get('t'), now)
    result = {
        'camera': camera_age is not None,
        'camera_fresh': camera_age is not None and 0 <= camera_age < 1,
        'camera_calibrated': calibrated and p.get('camera_calibrated') is True,
        'pad_model': pfresh and p.get('models_ready') is True,
        'fod_model': pfresh and p.get('models_ready') is True,
        'telemetry': real and tel.get('valid') is True,
        'telemetry_fresh': tfresh,
        'pixhawk': tfresh and tel.get('connected') is True,
        'geometry': pfresh and p.get('geometry_ready') is True and fresh(p.get('capture_wall'), now),
        'commands_enabled': commands,
    }
    result['real_ready'] = all(result.values())
    result['reasons'] = [key for key, value in result.items() if value is False and key != 'real_ready']
    return result
