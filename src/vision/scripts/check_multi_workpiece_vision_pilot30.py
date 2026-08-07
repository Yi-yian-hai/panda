#!/usr/bin/env python3
"""Check one Pilot30 root using the fixed catalog and root seed."""
import argparse
import json
from pathlib import Path
import sys

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))
from vision.multi_workpiece_synthetic.checker import check_pilot_dataset
from vision.workpiece_profile import load_workpiece_catalog


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    options = parser.parse_args(args)
    catalog = load_workpiece_catalog(VISION / "config/workpiece_catalog.yaml")
    summary = check_pilot_dataset(options.root, 20260807, catalog)
    print(json.dumps(summary, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

