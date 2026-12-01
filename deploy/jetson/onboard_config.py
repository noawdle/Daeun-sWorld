"""Validate deployment inputs and generate ROS parameters before starting hardware I/O."""
import os
import sys
from pathlib import Path
import yaml
from vertiport_sim.real_config import load_config, ros_parameters

config = load_config(os.environ['VERTIPORT_REAL_CONFIG'])
backend = os.getenv('VERTIPORT_INFERENCE_BACKEND', 'ultralytics')
if backend not in ('ultralytics','tensorrt'):
    raise SystemExit('ERROR: invalid inference backend')
for name in ('VERTIPORT_PAD_MODEL_PATH','VERTIPORT_FOD_MODEL_PATH'):
    path = Path(os.getenv(name,''))
    if not path.is_file():
        raise SystemExit(f'ERROR: model missing: {name}={path}')
params = ros_parameters(config, commands=os.getenv('VERTIPORT_BRIDGE_ENABLE_COMMANDS') == '1',
                        host=os.getenv('VERTIPORT_HTTP_HOST','0.0.0.0'), port=os.getenv('VERTIPORT_HTTP_PORT','8080'))
Path(sys.argv[1]).write_text(yaml.safe_dump(params))
print('Camera calibration:', 'confirmed' if config['calibrated'] else 'PREVIEW ONLY — Autoland blocked')
