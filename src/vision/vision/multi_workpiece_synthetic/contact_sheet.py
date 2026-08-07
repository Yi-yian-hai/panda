"""Deterministic annotated 5x6 contact sheet for a checked Pilot30."""

import json
from pathlib import Path

import cv2
import numpy as np

from vision.mcb_synthetic.labels import parse_yolo_obb_line


def _records(root):
    manifest = root / "manifests" / "samples.jsonl"
    try:
        records = [
            json.loads(line) for line in manifest.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError("MANIFEST_INVALID") from exc
    if len(records) != 30:
        raise ValueError("CONTACT_SHEET_REQUIRES_PILOT30")
    records.sort(key=lambda item: item["sample_id"])
    if [record["sample_id"] for record in records] != [
            f"mwv1_{index:06d}" for index in range(30)]:
        raise ValueError("CONTACT_SHEET_SAMPLE_SET_INVALID")
    return records


def write_contact_sheet(root, output_path):
    """Write a five-column, six-row preview in deterministic sample order."""
    root = Path(root).expanduser().resolve()
    output_path = Path(output_path).expanduser().resolve()
    cell_size = 256
    sheet = np.zeros((6 * cell_size, 5 * cell_size, 3), dtype=np.uint8)
    for index, record in enumerate(_records(root)):
        files = record.get("files", {})
        image_path = root / files.get("preview", "")
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"CONTACT_SHEET_IMAGE_INVALID: {record['sample_id']}")
        image = cv2.resize(image, (cell_size, cell_size))
        label_path = root / files.get("label", "")
        lines = [line for line in label_path.read_text(encoding="utf-8").splitlines()
                 if line.strip()]
        if len(lines) != 1:
            raise ValueError("LABEL_COUNT_INVALID")
        class_id, corners = parse_yolo_obb_line(lines[0])
        points = np.asarray([
            [round(x * cell_size), round(y * cell_size)] for x, y in corners
        ], dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [points], True, (0, 255, 0), 2)
        caption = f"{record['sample_id']} c{class_id} {record['workpiece_id']}"
        cv2.rectangle(image, (0, 0), (cell_size, 24), (0, 0, 0), -1)
        cv2.putText(
            image, caption, (5, 17), cv2.FONT_HERSHEY_SIMPLEX,
            .38, (255, 255, 255), 1, cv2.LINE_AA)
        row, column = divmod(index, 5)
        sheet[
            row * cell_size:(row + 1) * cell_size,
            column * cell_size:(column + 1) * cell_size,
        ] = image
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_path), sheet):
        raise ValueError(f"CONTACT_SHEET_WRITE_FAILED: {output_path}")
    return output_path


def main(args=None):
    """CLI entry point for deterministic Pilot30 contact-sheet creation."""
    import argparse
    parser = argparse.ArgumentParser(description="Write a Pilot30 contact sheet")
    parser.add_argument("root")
    parser.add_argument("output")
    options = parser.parse_args(args)
    print(write_contact_sheet(options.root, options.output))
    return 0
