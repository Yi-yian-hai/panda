"""Render a finite number of metadata-rich MCB OBB preview images."""

import argparse
import math
from pathlib import Path
import json


def generate_previews(dataset_root, output_dir, count=20):
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError('OpenCV and NumPy are required for previews') from exc
    count = int(count)
    if count < 1 or count > 200:
        raise ValueError('preview count must be in [1, 200]')
    root = Path(dataset_root).expanduser().resolve()
    output = Path(output_dir).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    metadata_paths = sorted((root / 'metadata').glob('*/*.json'))[:count]
    written = []
    for metadata_path in metadata_paths:
        metadata = json.loads(metadata_path.read_text(encoding='utf-8'))
        sample_id, split = metadata['sample_id'], metadata['split']
        image = cv2.imread(str(root / 'images' / split / (sample_id + '.png')), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError('RGB image missing or invalid for {0}'.format(sample_id))
        projection = metadata['projection']
        corners = np.asarray(projection['obb_corners_px'], dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [corners], True, (0, 255, 0), 2)
        center = tuple(int(round(value)) for value in projection['center_px'])
        cv2.circle(image, center, 4, (0, 0, 255), -1)
        angle = float(projection['angle_rad'])
        long_end = (
            int(round(center[0] + math.cos(angle) * float(projection['long_side_px']) * 0.5)),
            int(round(center[1] + math.sin(angle) * float(projection['long_side_px']) * 0.5)),
        )
        short_end = (
            int(round(center[0] - math.sin(angle) * float(projection['short_side_px']) * 0.5)),
            int(round(center[1] + math.cos(angle) * float(projection['short_side_px']) * 0.5)),
        )
        cv2.line(image, center, long_end, (255, 255, 0), 2)
        cv2.line(image, center, short_end, (0, 255, 255), 2)
        pose = metadata.get('entity_pose_world', {})
        truth = metadata.get('ground_truth_measurement', {})
        visible = metadata.get('visibility', {}).get('estimated_visible_fraction')
        visible_text = 'unknown' if visible is None else '{0:.2f}'.format(float(visible))
        lines = (
            '{0} mcb'.format(sample_id),
            'yaw={0:.3f} roll={1:.3f} pitch={2:.3f}'.format(
                float(pose.get('yaw_rad', 0.0)), float(pose.get('roll_rad', 0.0)),
                float(pose.get('pitch_rad', 0.0)),
            ),
            'distance={0:.3f}m visible={1}'.format(float(truth.get('distance_camera_m', 0.0)), visible_text),
        )
        for index, text in enumerate(lines):
            cv2.putText(image, text, (12, 24 + index * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(image, text, (12, 24 + index * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
        destination = output / (sample_id + '.png')
        if not cv2.imwrite(str(destination), image):
            raise RuntimeError('failed to write preview: {0}'.format(destination))
        written.append(destination)
    return tuple(written)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-root', required=True)
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--output-dir', required=True)
    parsed = parser.parse_args(args)
    paths = generate_previews(parsed.dataset_root, parsed.output_dir, parsed.count)
    for path in paths:
        print(path)
