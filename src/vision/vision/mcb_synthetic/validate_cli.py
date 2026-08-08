"""Validate an MCB OBB model and emit custom pixel-space OBB metrics."""

import argparse
import csv
import json
import math
from pathlib import Path

from .labels import angle_error_pi_equivalent, parse_yolo_obb_line, standardize_long_short
from .projection import minimum_area_rectangle, polygon_signed_area
from .train_cli import TrainingError, _names_values, inspect_local_obb_model


def _line_intersection(first, second, clip_first, clip_second):
    x1, y1 = first
    x2, y2 = second
    x3, y3 = clip_first
    x4, y4 = clip_second
    denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(denominator) <= 1e-12:
        return second
    determinant_a = x1 * y2 - y1 * x2
    determinant_b = x3 * y4 - y3 * x4
    return (
        (determinant_a * (x3 - x4) - (x1 - x2) * determinant_b) / denominator,
        (determinant_a * (y3 - y4) - (y1 - y2) * determinant_b) / denominator,
    )


def _convex_intersection(subject, clip):
    output = list(tuple(map(float, point)) for point in subject)
    clip = list(tuple(map(float, point)) for point in clip)
    if polygon_signed_area(clip) < 0.0:
        clip.reverse()
    for index, clip_first in enumerate(clip):
        clip_second = clip[(index + 1) % len(clip)]
        input_points, output = output, []
        if not input_points:
            break

        def inside(point):
            return (
                (clip_second[0] - clip_first[0]) * (point[1] - clip_first[1])
                - (clip_second[1] - clip_first[1]) * (point[0] - clip_first[0])
            ) >= -1e-12

        previous = input_points[-1]
        for current in input_points:
            if inside(current):
                if not inside(previous):
                    output.append(_line_intersection(previous, current, clip_first, clip_second))
                output.append(current)
            elif inside(previous):
                output.append(_line_intersection(previous, current, clip_first, clip_second))
            previous = current
    return tuple(output)


def convex_polygon_iou(first, second):
    first, second = tuple(first), tuple(second)
    area_first, area_second = abs(polygon_signed_area(first)), abs(polygon_signed_area(second))
    if area_first <= 1e-12 or area_second <= 1e-12:
        return 0.0
    intersection = _convex_intersection(first, second)
    intersection_area = abs(polygon_signed_area(intersection)) if len(intersection) >= 3 else 0.0
    union = area_first + area_second - intersection_area
    return intersection_area / union if union > 1e-12 else 0.0


def compare_obb_measurements(predicted, truth):
    pred_long, pred_short, pred_angle = standardize_long_short(*predicted)
    truth_long, truth_short, truth_angle = standardize_long_short(*truth)
    return {
        'long_side_error_px': abs(pred_long - truth_long),
        'short_side_error_px': abs(pred_short - truth_short),
        'angle_error_rad': angle_error_pi_equivalent(pred_angle, truth_angle),
    }


def match_single_truth_predictions(truth_class_id, predictions, iou_threshold=0.5):
    """Match one truth OBB and count every unmatched/wrong-class prediction."""

    predictions = tuple((int(class_id), float(iou)) for class_id, iou in predictions)
    matched = any(class_id == int(truth_class_id) and iou >= float(iou_threshold) for class_id, iou in predictions)
    return {'tp': int(matched), 'fp': len(predictions) - int(matched), 'fn': int(not matched)}


def _corners_measurement(corners):
    rectangle, unused_area = minimum_area_rectangle(corners)
    lengths = [math.dist(rectangle[index], rectangle[(index + 1) % 4]) for index in range(4)]
    index = max(range(4), key=lambda item: lengths[item])
    first, second = rectangle[index], rectangle[(index + 1) % 4]
    return max(lengths), min(lengths), math.atan2(second[1] - first[1], second[0] - first[0])


def _validation_call_kwargs(data_path, device, output):
    """Keep Ultralytics and custom validation artifacts in one requested run."""

    output = Path(output)
    return {
        'data': str(data_path),
        'device': device,
        'project': str(output.parent),
        'name': output.name,
        'exist_ok': True,
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--project', default='runs/mcb_obb')
    parser.add_argument('--name', default='validation')
    parsed = parser.parse_args(args)
    try:
        import cv2
        import yaml
        model = inspect_local_obb_model(parsed.model)
        if 'mcb' not in _names_values(getattr(model, 'names', {})):
            raise TrainingError('MODEL_CLASS_MCB_REQUIRED')
        data_path = Path(parsed.data).expanduser().resolve()
        with data_path.open(encoding='utf-8') as stream:
            data_config = yaml.safe_load(stream)
        dataset_root = Path(data_config.get('path', data_path.parent)).expanduser()
        if not dataset_root.is_absolute():
            dataset_root = (data_path.parent / dataset_root).resolve()
        test_images = dataset_root / str(data_config.get('test', 'images/test'))
        output = Path(parsed.project).expanduser().resolve() / parsed.name
        preview_dir = output / 'preview'
        preview_dir.mkdir(parents=True, exist_ok=True)
        model.val(**_validation_call_kwargs(data_path, parsed.device, output))
        rows = []
        total_tp = total_fp = total_fn = total_predictions = 0
        for image_path in sorted(test_images.glob('*')):
            if image_path.suffix.lower() not in ('.png', '.jpg', '.jpeg'):
                continue
            split = test_images.name
            label_path = dataset_root / 'labels' / split / (image_path.stem + '.txt')
            class_id, normalized = parse_yolo_obb_line(label_path.read_text(encoding='utf-8').strip())
            image = cv2.imread(str(image_path))
            height, width = image.shape[:2]
            truth_corners = tuple((point[0] * width, point[1] * height) for point in normalized)
            results = model.predict(source=str(image_path), device=parsed.device, verbose=False)
            result = results[0]
            predictions = [] if result.obb is None else result.obb
            if len(predictions) == 0:
                rows.append({'sample_id': image_path.stem, 'detected': 0, 'class_correct': 0})
                total_fn += 1
                continue
            confidences = result.obb.conf.cpu().tolist()
            all_corners = [
                tuple(tuple(map(float, point)) for point in result.obb.xyxyxyxy[index].cpu().tolist())
                for index in range(len(confidences))
            ]
            all_classes = [int(result.obb.cls[index].cpu().item()) for index in range(len(confidences))]
            all_ious = [convex_polygon_iou(corners, truth_corners) for corners in all_corners]
            counts = match_single_truth_predictions(class_id, zip(all_classes, all_ious))
            total_tp += counts['tp']
            total_fp += counts['fp']
            total_fn += counts['fn']
            total_predictions += len(confidences)
            eligible = [index for index in range(len(confidences)) if all_classes[index] == class_id]
            best_index = max(eligible or range(len(confidences)), key=lambda index: all_ious[index])
            pred_class = int(result.obb.cls[best_index].cpu().item())
            pred_corners = all_corners[best_index]
            pred_measurement = _corners_measurement(pred_corners)
            truth_measurement = _corners_measurement(truth_corners)
            errors = compare_obb_measurements(pred_measurement, truth_measurement)
            pred_center = tuple(sum(point[axis] for point in pred_corners) / 4.0 for axis in range(2))
            truth_center = tuple(sum(point[axis] for point in truth_corners) / 4.0 for axis in range(2))
            row = {
                'sample_id': image_path.stem, 'detected': 1,
                'class_correct': int(pred_class == class_id),
                'confidence': confidences[best_index],
                'obb_iou': convex_polygon_iou(pred_corners, truth_corners),
                'center_error_px': math.dist(pred_center, truth_center),
                **errors,
            }
            rows.append(row)
            for corners, color in ((truth_corners, (0, 255, 0)), (pred_corners, (0, 0, 255))):
                import numpy as np
                cv2.polylines(image, [np.asarray(corners, dtype=np.int32).reshape((-1, 1, 2))], True, color, 2)
            cv2.imwrite(str(preview_dir / image_path.name), image)
        fieldnames = ('sample_id', 'detected', 'class_correct', 'confidence', 'obb_iou', 'center_error_px', 'long_side_error_px', 'short_side_error_px', 'angle_error_rad')
        with (output / 'predictions.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(rows)
        detected = [row for row in rows if row.get('detected')]
        metrics = {
            'sample_count': len(rows),
            'true_positive_count': total_tp,
            'false_positive_count': total_fp,
            'false_negative_count': total_fn,
            'miss_rate': total_fn / max(1, total_tp + total_fn),
            'false_positive_rate': total_fp / max(1, total_predictions),
            'precision': total_tp / max(1, total_tp + total_fp),
            'recall': total_tp / max(1, total_tp + total_fn),
            'class_accuracy': sum(row.get('class_correct', 0) for row in detected) / max(1, len(detected)),
        }
        for key in ('obb_iou', 'center_error_px', 'long_side_error_px', 'short_side_error_px', 'angle_error_rad'):
            metrics['mean_' + key] = sum(row.get(key, 0.0) for row in detected) / max(1, len(detected))
        (output / 'custom_metrics.json').write_text(json.dumps(metrics, indent=2, sort_keys=True) + '\n', encoding='utf-8')
        print(json.dumps(metrics, indent=2, sort_keys=True))
    except (TrainingError, FileNotFoundError, ValueError) as exc:
        print(str(exc))
        raise SystemExit(2)
