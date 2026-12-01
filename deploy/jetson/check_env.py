"""Read-only deployment diagnostics, including fresh LIVE backend readiness."""
import importlib
import json
import os
import platform
import shutil
import sys
import urllib.request
from pathlib import Path


checks = []

def report(ok, name, detail='', warn=False):
    checks.append(bool(ok))
    print(f"[{'OK' if ok else 'WARN' if warn else 'FAIL'}] {name}" + (f': {detail}' if detail else ''))
    return bool(ok)

report(platform.machine() == 'aarch64', 'architecture', platform.machine())
report('22.04' in Path('/etc/os-release').read_text(), 'Ubuntu 22.04')
report(Path('/etc/nv_tegra_release').exists(), 'JetPack/L4T')
report(sys.version_info[:2] == (3,10), 'Python', platform.python_version())
for package in ('rclpy','px4_msgs','numpy','cv2','yaml','PIL','torch','torchvision','ultralytics'):
    try:
        module = importlib.import_module(package)
        report(True, package, str(getattr(module,'__version__','available')))
        if package == 'torch': report(module.cuda.is_available(), 'CUDA Torch')
    except Exception as e:
        report(False, package, str(e))
report(bool(shutil.which('MicroXRCEAgent')), 'MicroXRCEAgent')
for key in ('VERTIPORT_PAD_MODEL_PATH','VERTIPORT_FOD_MODEL_PATH'):
    report(Path(os.getenv(key,'')).is_file(), key, os.getenv(key,'UNSET'))
try:
    from vertiport_sim.inference_backend import load_models
    models = load_models(os.getenv('VERTIPORT_PAD_MODEL_PATH',''),os.getenv('VERTIPORT_FOD_MODEL_PATH',''),os.getenv('VERTIPORT_INFERENCE_BACKEND','ultralytics'))
    report(True,'Model load/classes',str([m.names for m in models]))
except Exception as e: report(False,'Model load/classes',str(e))
try:
    from vertiport_sim.real_config import load_config
    config = load_config(os.environ['VERTIPORT_REAL_CONFIG'])
    report(config['calibrated'], 'Camera calibration', warn=True)
    source = config['camera']['source']
    report(not source.startswith('/dev/') or os.access(source,os.R_OK|os.W_OK),'Camera source',source)
    if config['camera'].get('backend') == 'gstreamer':
        import cv2
        report(any('GStreamer:' in line and 'YES' in line for line in cv2.getBuildInformation().splitlines()), 'OpenCV GStreamer')
except Exception as e: report(False,'Camera config',str(e))
if os.getenv('VERTIPORT_XRCE_TRANSPORT','serial') == 'serial':
    device=os.getenv('VERTIPORT_PIXHAWK_DEVICE','')
    report(bool(device) and os.access(device,os.R_OK|os.W_OK),'Pixhawk serial',device or 'UNSET')
try:
    url=f"http://127.0.0.1:{int(os.getenv('VERTIPORT_HTTP_PORT','8080'))}/api/health"
    with urllib.request.urlopen(url,timeout=3) as response: health=json.load(response)
    report(True,'Network/API',url)
    status=health.get('real_readiness') or {}
    for name,value in status.items():
        if isinstance(value,bool): report(value,name)
    ready=health.get('real_ready') is True
except Exception as e:
    report(False,'Pixhawk live telemetry / backend API',str(e))
    ready=False
ready = ready and all(checks)
print('\nREAL AUTOLAND READY: '+('YES' if ready else 'NO'))
sys.exit(0 if ready else 1)
