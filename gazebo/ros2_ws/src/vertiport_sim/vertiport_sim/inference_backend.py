"""Small inference adapter; local .pt now, device-built TensorRT .engine optionally."""
import os
from pathlib import Path


def load_models(pad_path, fod_path, backend='ultralytics'):
    if backend not in ('ultralytics', 'tensorrt'):
        raise ValueError('Unsupported VERTIPORT_INFERENCE_BACKEND')
    suffix = '.engine' if backend == 'tensorrt' else '.pt'
    for path in (pad_path, fod_path):
        if not Path(path).is_file() or Path(path).suffix != suffix:
            raise ValueError(f'Missing local {suffix} model: {path}')
    os.environ.setdefault('YOLO_AUTOINSTALL', 'false')
    from ultralytics import YOLO
    models = tuple(YOLO(path, task='detect') for path in (pad_path, fod_path))
    for model, required in zip(models, ('landing_pad','FOD')):
        if required not in model.names.values():
            raise ValueError(f'Model missing class {required}')
    return models
