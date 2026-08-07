#!/usr/bin/env python3
"""Create the fixed Pilot30 contact sheet."""
import argparse
from pathlib import Path
import sys

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))
from vision.multi_workpiece_synthetic.contact_sheet import write_contact_sheet


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    parser.add_argument("output")
    options = parser.parse_args(args)
    print(write_contact_sheet(options.root, options.output))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
