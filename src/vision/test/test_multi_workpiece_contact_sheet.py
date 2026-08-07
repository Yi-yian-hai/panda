from pathlib import Path
import sys

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_multi_workpiece_checker import CATALOG, ROOT_SEED, complete_dataset
from vision.multi_workpiece_synthetic.checker import check_pilot_dataset
from vision.multi_workpiece_synthetic.contact_sheet import (
    main as contact_sheet_main, write_contact_sheet)


def test_contact_sheet_is_5_by_6_and_accepts_all_ids_in_order(tmp_path):
    root = complete_dataset(tmp_path / "dataset")
    summary = check_pilot_dataset(root, ROOT_SEED, CATALOG)
    output = write_contact_sheet(root, tmp_path / "pilot30.png")
    image = cv2.imread(str(output))
    assert output.is_file()
    assert image is not None and image.shape[0] > 0 and image.shape[1] > 0
    assert summary["sample_ids"] == [f"mwv1_{index:06d}" for index in range(30)]
    assert image.shape[1] * 6 == image.shape[0] * 5


def test_contact_sheet_console_target_is_callable():
    assert callable(contact_sheet_main)
