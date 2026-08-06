#!/usr/bin/env python3
"""生成并验证固定的 MCB V3 Matrix80 配置。"""

from pathlib import Path
import sys

import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from vision.mcb_synthetic.matrix80_profile import (  # noqa: E402
    matrix80_profile_dict,
    validate_matrix80_profile,
)
from vision.mcb_synthetic.planning import build_trial_plans  # noqa: E402


def write_matrix80_config(output_path: Path) -> None:
    plans = build_trial_plans(20260805)
    profile = matrix80_profile_dict(plans, seed=20260805)
    validate_matrix80_profile(profile, plans)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(
            profile,
            stream,
            allow_unicode=True,
            sort_keys=False,
        )


def main() -> int:
    if len(sys.argv) != 2:
        print(
            '用法：{} OUTPUT_YAML'.format(Path(sys.argv[0]).name),
            file=sys.stderr,
        )
        return 2
    output_path = Path(sys.argv[1]).resolve()
    write_matrix80_config(output_path)
    print('✅ 已生成Matrix80配置：{}'.format(output_path))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
