#!/usr/bin/env python3
"""CLI for exact MCB V3 Matrix80 validation."""

import argparse
import json
from pathlib import Path
import sys


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from vision.mcb_synthetic.matrix80_check import (  # noqa: E402
    check_matrix80_dataset,
    load_matrix80_profile,
    validate_matrix80_sample,
)


PROFILE_PATH = (
    PACKAGE_ROOT
    / "config"
    / "mcb_synthetic_matrix80.yaml"
)


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="检查MCB V3 Matrix80数据集"
    )
    parser.add_argument(
        "dataset_root",
        help="Matrix80数据集根目录",
    )
    parser.add_argument(
        "--sample-id",
        help="只验证一个固定sample_id",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(
        sys.argv[1:] if argv is None else argv
    )
    root = Path(args.dataset_root).expanduser().resolve()
    profile = load_matrix80_profile(PROFILE_PATH)

    if args.sample_id:
        expected = next(
            (
                sample
                for sample in profile["samples"]
                if sample["sample_id"] == args.sample_id
            ),
            None,
        )

        if expected is None:
            result = {
                "valid": False,
                "sample_id": args.sample_id,
                "errors": [
                    "SAMPLE_ID_NOT_IN_PROFILE: {0}".format(
                        args.sample_id
                    )
                ],
            }
        else:
            result = validate_matrix80_sample(
                root,
                expected,
            )
    else:
        result = check_matrix80_dataset(
            root,
            profile,
        )

    print(
        json.dumps(
            result,
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
            sort_keys=True,
        )
    )

    return 0 if result["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
