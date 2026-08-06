"""Atomic YOLO-OBB sample writer with manifest-as-commit semantics."""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import shutil

from .labels import parse_yolo_obb_line


SAMPLE_ID_PATTERN = re.compile(r'^mcb_[0-9]{6}$')
SPLITS = ('train', 'val', 'test')


def ensure_json_finite(value, path='$'):
    if isinstance(value, bool) or value is None or isinstance(value, (str, int)):
        return
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError('metadata contains nonfinite value at {0}'.format(path))
        return
    if isinstance(value, dict):
        for key, child in value.items():
            ensure_json_finite(child, '{0}.{1}'.format(path, key))
        return
    if isinstance(value, (list, tuple)):
        for index, child in enumerate(value):
            ensure_json_finite(child, '{0}[{1}]'.format(path, index))
        return
    raise ValueError('metadata contains unsupported value at {0}: {1}'.format(path, type(value).__name__))


@dataclass(frozen=True)
class SamplePayload:
    sample_id: str
    split: str
    seed: int
    scene_group_id: str
    rgb_png: bytes
    depth_npy: bytes
    label_line: str
    metadata: dict
    preview_png: bytes
    sample_kind: str = 'positive'
    pose_mode: str | None = 'upright'
    negative_kind: str | None = None


class DatasetWriter:
    """Write a complete sample before appending its manifest record."""

    def __init__(self, dataset_root):
        self.root = Path(dataset_root).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        for category in ('images', 'labels', 'depth', 'metadata'):
            for split in SPLITS:
                (self.root / category / split).mkdir(parents=True, exist_ok=True)
        (self.root / 'previews').mkdir(parents=True, exist_ok=True)
        (self.root / 'manifests').mkdir(parents=True, exist_ok=True)
        (self.root / 'rejected').mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.root / 'manifests/samples.jsonl'
        self.rejections_path = self.root / 'rejected/rejections.jsonl'
        self._write_data_yaml()

    def _manifest_records(self):
        if not self.manifest_path.is_file():
            return ()
        raw = self.manifest_path.read_text(encoding='utf-8')
        lines = raw.splitlines()
        records = []
        for line_number, line in enumerate(lines, 1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                if line_number == len(lines) and not raw.endswith('\n'):
                    break
                raise ValueError('invalid manifest JSON at line {0}'.format(line_number)) from exc
            records.append(record)
        return tuple(records)

    def is_committed(self, sample_id):
        return any(record.get('sample_id') == str(sample_id) for record in self._manifest_records())

    def next_available_index(self):
        indices = []
        for record in self._manifest_records():
            sample_id = str(record.get('sample_id', ''))
            if SAMPLE_ID_PATTERN.fullmatch(sample_id):
                indices.append(int(sample_id.split('_')[1]))
        return max(indices, default=-1) + 1

    def find_incomplete_samples(self):
        committed = {record.get('sample_id') for record in self._manifest_records()}
        found = {}
        patterns = (
            self.root / 'images', self.root / 'labels', self.root / 'depth',
            self.root / 'metadata', self.root / 'previews',
        )
        for base in patterns:
            if not base.exists():
                continue
            for path in base.rglob('mcb_*.*'):
                sample_id = path.stem
                if SAMPLE_ID_PATTERN.fullmatch(sample_id) and sample_id not in committed:
                    found.setdefault(sample_id, []).append(path)
        return {sample_id: tuple(sorted(paths)) for sample_id, paths in found.items()}

    def quarantine_incomplete(self, sample_id):
        paths = self.find_incomplete_samples().get(str(sample_id), ())
        destination = self.root / 'rejected' / 'incomplete' / str(sample_id)
        destination.mkdir(parents=True, exist_ok=True)
        moved = []
        for index, path in enumerate(paths):
            target = destination / '{0:02d}_{1}'.format(index, path.name)
            shutil.move(str(path), str(target))
            moved.append(target)
        return tuple(moved)

    def record_rejection(self, record):
        ensure_json_finite(record)
        self.rejections_path.parent.mkdir(parents=True, exist_ok=True)
        with self.rejections_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False, sort_keys=True) + '\n')
            stream.flush()
            os.fsync(stream.fileno())

    def _write_data_yaml(self):
        path = self.root / 'data.yaml'
        if path.exists():
            return
        content = (
            'path: {0}\ntrain: images/train\nval: images/val\n'
            'test: images/test\nnames:\n  0: mcb\n'
        ).format(self.root.as_posix())
        self._atomic_write(path, content.encode('utf-8'))

    @staticmethod
    def _atomic_write(path, content):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name('.{0}.tmp'.format(path.name))
        with temporary.open('wb') as stream:
            stream.write(bytes(content))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(str(path.parent), os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)

    def _commit_manifest(self, record):
        records = list(self._manifest_records())
        records.append(record)
        content = ''.join(
            json.dumps(item, ensure_ascii=False, allow_nan=False, sort_keys=True) + '\n'
            for item in records
        )
        self._atomic_write(self.manifest_path, content.encode('utf-8'))

    def _validate(self, payload):
        if not SAMPLE_ID_PATTERN.fullmatch(str(payload.sample_id)):
            raise ValueError('invalid sample_id: {0}'.format(payload.sample_id))
        if payload.split not in SPLITS:
            raise ValueError('invalid split: {0}'.format(payload.split))

        if payload.sample_kind == 'positive':
            if payload.pose_mode not in ('upright', 'sideways', 'inverted'):
                raise ValueError('positive sample requires a valid pose_mode')
            if payload.negative_kind is not None:
                raise ValueError('positive sample cannot define negative_kind')
            if not payload.label_line.strip():
                raise ValueError('positive sample requires a nonempty label')
            parse_yolo_obb_line(payload.label_line)
        elif payload.sample_kind == 'hard_negative':
            if payload.pose_mode is not None:
                raise ValueError('hard_negative sample cannot define pose_mode')
            if payload.negative_kind not in (
                'empty_scene',
                'industrial_clutter',
                'similar_object',
                'extreme_occlusion',
            ):
                raise ValueError(
                    'hard_negative sample requires a valid negative_kind'
                )
            if payload.label_line.strip():
                raise ValueError('hard_negative label must be empty')
        else:
            raise ValueError(
                'invalid sample_kind: {0}'.format(payload.sample_kind)
            )

        ensure_json_finite(payload.metadata)
        if payload.metadata.get('sample_id') not in (None, payload.sample_id):
            raise ValueError('metadata sample_id does not match payload')
        for name in ('rgb_png', 'depth_npy', 'preview_png'):
            if not isinstance(getattr(payload, name), bytes) or not getattr(payload, name):
                raise ValueError('{0} must contain bytes'.format(name))

    def paths_for(self, sample_id, split):
        return {
            'image': self.root / 'images' / split / (sample_id + '.png'),
            'label': self.root / 'labels' / split / (sample_id + '.txt'),
            'depth': self.root / 'depth' / split / (sample_id + '.npy'),
            'metadata': self.root / 'metadata' / split / (sample_id + '.json'),
            'preview': self.root / 'previews' / (sample_id + '.png'),
        }

    def write_sample(self, payload):
        self._validate(payload)
        paths = self.paths_for(payload.sample_id, payload.split)
        if any(path.exists() for path in paths.values()):
            raise FileExistsError('sample already exists: {0}'.format(payload.sample_id))
        metadata_bytes = (json.dumps(payload.metadata, ensure_ascii=False, allow_nan=False, sort_keys=True, indent=2) + '\n').encode('utf-8')
        label_bytes = (
            (payload.label_line.rstrip() + '\n').encode('utf-8')
            if payload.sample_kind == 'positive'
            else b''
        )
        content = {
            'image': payload.rgb_png,
            'label': label_bytes,
            'depth': payload.depth_npy,
            'metadata': metadata_bytes,
            'preview': payload.preview_png,
        }
        written = []
        manifest_committed = False
        try:
            for name, path in paths.items():
                self._atomic_write(path, content[name])
                written.append(path)
            record = {
                'sample_id': payload.sample_id,
                'split': payload.split,
                'seed': int(payload.seed),
                'scene_group_id': str(payload.scene_group_id),
                'sample_kind': payload.sample_kind,
                'pose_mode': payload.pose_mode,
                'negative_kind': payload.negative_kind,
                'similar_object_source': payload.metadata.get(
                    'similar_object_source'
                ),
                'files': {
                    name: str(path.relative_to(self.root))
                    for name, path in paths.items()
                },
            }
            self._commit_manifest(record)
            manifest_committed = True
        except Exception:
            if not manifest_committed:
                for path in written:
                    try:
                        path.unlink()
                    except FileNotFoundError:
                        pass
            raise
        return paths
