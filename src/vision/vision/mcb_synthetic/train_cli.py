"""Ultralytics YOLO-OBB training CLI with strict local-weight guards."""

import argparse
import os
from pathlib import Path
import shutil

from .audit_cli import audit_dataset


class TrainingError(RuntimeError):
    def __init__(self, code, detail=''):
        self.code = str(code)
        self.detail = str(detail)
        super().__init__(self.code if not detail else '{0}: {1}'.format(self.code, self.detail))


def enforce_offline_training_environment():
    """Disable Ultralytics online integrations and AMP auxiliary downloads."""

    os.environ['YOLO_OFFLINE'] = 'true'
    os.environ['WANDB_MODE'] = 'disabled'
    return {'amp': False}


def require_local_weight(model_path):
    path = Path(model_path).expanduser().resolve()
    if not path.is_file():
        raise TrainingError('LOCAL_OBB_BASE_WEIGHT_REQUIRED', str(path))
    return path


def inspect_local_obb_model(model_path, yolo_factory=None):
    path = require_local_weight(model_path)
    if yolo_factory is None:
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise TrainingError('ULTRALYTICS_REQUIRED', str(exc)) from exc
        yolo_factory = YOLO
    model = yolo_factory(str(path))
    if str(getattr(model, 'task', '')).lower() != 'obb':
        raise TrainingError('MODEL_TASK_NOT_OBB', str(getattr(model, 'task', None)))
    return model


def _names_values(names):
    if isinstance(names, dict):
        return tuple(str(value) for value in names.values())
    return tuple(str(value) for value in names)


def install_verified_best(source, destination, yolo_factory=None):
    model = inspect_local_obb_model(source, yolo_factory)
    if 'mcb' not in _names_values(getattr(model, 'names', {})):
        raise TrainingError('MODEL_CLASS_MCB_REQUIRED')
    destination = Path(destination).expanduser().resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(str(Path(source).resolve()), str(destination))
    return destination


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--epochs', type=int, default=1)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--batch', type=int, default=8)
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--project', default='runs/mcb_obb')
    parser.add_argument('--name', default='smoke_20')
    parser.add_argument('--seed', type=int, default=20260805)
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--install-best', action='store_true')
    parser.add_argument('--install-destination', default='src/vision/models/mcb_obb_best.pt')
    parsed = parser.parse_args(args)
    try:
        offline_options = enforce_offline_training_environment()
        data = Path(parsed.data).expanduser().resolve()
        if not data.is_file():
            raise TrainingError('DATA_YAML_REQUIRED', str(data))
        report = audit_dataset(data.parent)
        if not report.valid:
            raise TrainingError('DATASET_AUDIT_FAILED', '; '.join(report.errors[:5]))
        model = inspect_local_obb_model(parsed.model)
        result = model.train(
            data=str(data), epochs=parsed.epochs, imgsz=parsed.imgsz,
            batch=parsed.batch, device=parsed.device, workers=parsed.workers,
            project=parsed.project, name=parsed.name, seed=parsed.seed,
            resume=parsed.resume, **offline_options,
        )
        save_dir = Path(getattr(result, 'save_dir', Path(parsed.project) / parsed.name))
        best = save_dir / 'weights' / 'best.pt'
        if not best.is_file():
            raise TrainingError('TRAINING_BEST_WEIGHT_MISSING', str(best))
        verified = inspect_local_obb_model(best)
        if 'mcb' not in _names_values(getattr(verified, 'names', {})):
            raise TrainingError('MODEL_CLASS_MCB_REQUIRED')
        print('OBB_TRAINING_COMPLETE {0}'.format(best.resolve()))
        if parsed.install_best:
            print('INSTALLED_BEST {0}'.format(install_verified_best(best, parsed.install_destination)))
    except TrainingError as exc:
        print(str(exc))
        raise SystemExit(2)
