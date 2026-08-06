#!/usr/bin/env bash
set +e

if [ "$#" -ne 1 ]; then
    echo "用法：$0 DATASET_ROOT"
    exit 2
fi

ROOT="$1"
WORKTREE="${MCB_V3_WORKTREE:-/root/ros2_ws/mcb_v3_worktree}"

INDICES=(
    4 5 6 1 3 24 12 37
    0 10 95 103 82 116 2 78
)

if [ ! -d "$WORKTREE" ]; then
    echo "[失败] worktree不存在：$WORKTREE"
    exit 2
fi

deactivate 2>/dev/null || true

source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh

MAIN_SETUP=/root/ros2_ws/ur5e_grasp_ws/install/setup.bash
WORKTREE_SETUP="$WORKTREE/install/setup.bash"

if [ -f "$MAIN_SETUP" ]; then
    source "$MAIN_SETUP"
fi

if [ ! -f "$WORKTREE_SETUP" ]; then
    echo "[失败] 缺少构建结果：$WORKTREE_SETUP"
    exit 2
fi

source "$WORKTREE_SETUP"

mkdir -p "$ROOT"
ROOT="$(cd "$ROOT" && pwd)"

PARAM_FILE="$WORKTREE/install/vision/share/vision/config/mcb_synthetic_dataset.yaml"
MATRIX_CONFIG="$WORKTREE/src/vision/config/mcb_synthetic_matrix16.yaml"
CHECKER="$WORKTREE/src/vision/scripts/check_mcb_v3_matrix16.py"

for required in \
    "$PARAM_FILE" \
    "$MATRIX_CONFIG" \
    "$CHECKER"
do
    if [ ! -f "$required" ]; then
        echo "[失败] 缺少文件：$required"
        exit 2
    fi
done

echo "===== Matrix16可靠运行环境 ====="
echo "WORKTREE=$WORKTREE"
echo "ROOT=$ROOT"
echo "索引=${INDICES[*]}"

rm -f "$ROOT/matrix16_finished_at.txt"

echo
echo "===== 1. Gazebo服务和话题预检 ====="

ros2 service list \
  > /tmp/mcb_matrix16_services.txt \
  2>/dev/null

ros2 topic list \
  > /tmp/mcb_matrix16_topics.txt \
  2>/dev/null

for service in \
    /spawn_entity \
    /delete_entity \
    /get_entity_state \
    /set_entity_state
do
    if ! grep -Fxq \
      "$service" \
      /tmp/mcb_matrix16_services.txt; then

        echo "[失败] Gazebo服务不存在：$service"
        exit 3
    fi
done

for topic in \
    /robot3_vision/color/image_raw \
    /robot3_vision/depth/image_raw \
    /robot3_vision/color/camera_info
do
    if ! grep -Fxq \
      "$topic" \
      /tmp/mcb_matrix16_topics.txt; then

        echo "[失败] 相机话题不存在：$topic"
        exit 3
    fi
done

echo "✅ Gazebo图预检通过"

echo
echo "===== 2. CAMERA_FRAME_GATE ====="

python3 - <<'PY'
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image


class CameraGate(Node):

    def __init__(self):
        super().__init__(
            "mcb_matrix16_camera_gate"
        )

        self.counts = {
            "camera_info": 0,
            "rgb": 0,
            "depth": 0,
        }

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscriptions = [
            self.create_subscription(
                CameraInfo,
                "/robot3_vision/color/camera_info",
                lambda message:
                    self.received("camera_info"),
                qos,
            ),
            self.create_subscription(
                Image,
                "/robot3_vision/color/image_raw",
                lambda message:
                    self.received("rgb"),
                qos,
            ),
            self.create_subscription(
                Image,
                "/robot3_vision/depth/image_raw",
                lambda message:
                    self.received("depth"),
                qos,
            ),
        ]

    def received(self, stream):
        self.counts[stream] += 1


rclpy.init()
node = CameraGate()
deadline = time.monotonic() + 40.0

while time.monotonic() < deadline:
    rclpy.spin_once(
        node,
        timeout_sec=0.5,
    )

    if all(
        count > 0
        for count in node.counts.values()
    ):
        break

success = all(
    count > 0
    for count in node.counts.values()
)

print(
    "[相机帧计数] {}".format(
        node.counts
    )
)

node.destroy_node()
rclpy.shutdown()

if not success:
    print(
        "[失败] CAMERA_FRAMES_UNAVAILABLE"
    )

sys.exit(0 if success else 1)
PY

CAMERA_STATUS=$?

if [ "$CAMERA_STATUS" -ne 0 ]; then
    exit 4
fi

echo "✅ 三路相机真实出帧"

verify_sample()
{
    sample_id="$1"

    # PER_SAMPLE_VALIDATION
    python3 - \
      "$ROOT" \
      "$MATRIX_CONFIG" \
      "$sample_id" <<'PY'
import json
from pathlib import Path
import sys

import yaml


root = Path(sys.argv[1]).resolve()
config_path = Path(sys.argv[2]).resolve()
sample_id = sys.argv[3]

manifest = root / "manifests" / "samples.jsonl"

if not manifest.is_file():
    print("MANIFEST_SAMPLE_MISSING")
    raise SystemExit(1)

config = yaml.safe_load(
    config_path.read_text(
        encoding="utf-8"
    )
)

expected_matches = [
    item
    for item in config.get("samples", [])
    if item.get("sample_id") == sample_id
]

if len(expected_matches) != 1:
    print(
        "MATRIX_EXPECTATION_MISSING: {}".format(
            sample_id
        )
    )
    raise SystemExit(1)

expected = expected_matches[0]

records = [
    json.loads(line)
    for line in manifest.read_text(
        encoding="utf-8"
    ).splitlines()
    if line.strip()
]

matches = [
    record
    for record in records
    if record.get("sample_id") == sample_id
]

if len(matches) != 1:
    print(
        "MANIFEST_SAMPLE_MISSING: {} count={}".format(
            sample_id,
            len(matches),
        )
    )
    raise SystemExit(1)

record = matches[0]

semantic_fields = (
    "split",
    "sample_kind",
    "pose_mode",
    "negative_kind",
    "similar_object_source",
)

for field in semantic_fields:
    expected_value = expected.get(field)
    actual_value = record.get(field)

    if actual_value != expected_value:
        print(
            "SAMPLE_SEMANTIC_MISMATCH: "
            "{} {} expected={!r} actual={!r}".format(
                sample_id,
                field,
                expected_value,
                actual_value,
            )
        )
        raise SystemExit(1)

required_files = (
    "image",
    "label",
    "depth",
    "metadata",
    "preview",
)

resolved = {}

for name in required_files:
    relative = record.get(
        "files",
        {},
    ).get(name)

    if not relative:
        print(
            "SAMPLE_FILE_MISSING: {} {}".format(
                sample_id,
                name,
            )
        )
        raise SystemExit(1)

    path = (root / relative).resolve()

    try:
        path.relative_to(root)
    except ValueError:
        print(
            "SAMPLE_PATH_ESCAPE: {}".format(
                path
            )
        )
        raise SystemExit(1)

    if not path.is_file():
        print(
            "SAMPLE_FILE_MISSING: {}".format(
                path
            )
        )
        raise SystemExit(1)

    resolved[name] = path

metadata = json.loads(
    resolved["metadata"].read_text(
        encoding="utf-8"
    )
)

for field in semantic_fields:
    expected_value = expected.get(field)
    actual_value = metadata.get(field)

    if actual_value != expected_value:
        print(
            "METADATA_SEMANTIC_MISMATCH: "
            "{} {} expected={!r} actual={!r}".format(
                sample_id,
                field,
                expected_value,
                actual_value,
            )
        )
        raise SystemExit(1)

label_size = resolved["label"].stat().st_size

if expected.get("sample_kind") == "hard_negative":
    if label_size != 0:
        print(
            "NEGATIVE_LABEL_NOT_EMPTY: {}".format(
                sample_id
            )
        )
        raise SystemExit(1)
else:
    if label_size <= 0:
        print(
            "POSITIVE_LABEL_EMPTY: {}".format(
                sample_id
            )
        )
        raise SystemExit(1)

print(
    "[样本验证通过] {}".format(
        sample_id
    )
)
PY
}

record_count()
{
    sample_id="$1"

    python3 - \
      "$ROOT/manifests/samples.jsonl" \
      "$sample_id" <<'PY'
import json
from pathlib import Path
import sys

manifest = Path(sys.argv[1])
sample_id = sys.argv[2]

if not manifest.is_file():
    print(0)
    raise SystemExit(0)

count = 0

for line in manifest.read_text(
    encoding="utf-8"
).splitlines():
    if not line.strip():
        continue

    record = json.loads(line)

    if record.get("sample_id") == sample_id:
        count += 1

print(count)
PY
}

if [ ! -f "$ROOT/matrix16_started_at.txt" ]; then
    date --iso-8601=seconds \
      > "$ROOT/matrix16_started_at.txt"
fi

TOTAL="${#INDICES[@]}"

for position in "${!INDICES[@]}"
do
    index="${INDICES[$position]}"
    number=$((position + 1))
    sample_id="$(printf 'mcb_%06d' "$index")"

    echo
    echo "========================================"
    echo "Matrix16：${number}/${TOTAL}"
    echo "index=$index sample=$sample_id"
    echo "========================================"

    if verify_sample "$sample_id"; then
        echo "[断点续跑] 已验证，跳过"
        continue
    fi

    EXISTING_COUNT="$(
      record_count "$sample_id"
    )"

    if [ "$EXISTING_COUNT" -ne 0 ]; then
        echo "[失败] 已存在但不合格：$sample_id"
        echo "$index" \
          > "$ROOT/matrix16_failed_index.txt"
        exit 5
    fi

    # DIRECT_GENERATOR_EXECUTION
    ros2 run \
      vision \
      mcb_synthetic_generate \
      --ros-args \
      -r __node:=mcb_synthetic_generator \
      --params-file "$PARAM_FILE" \
      -p "dataset_root:=$ROOT" \
      -p plan_profile:=trial_800 \
      -p num_samples:=1 \
      -p "start_index:=$index" \
      -p random_seed:=20260805 \
      -p maximum_sample_retries:=10 \
      -p resume:=false \
      -p rgb_augmentation_enabled:=true \
      -p use_sim_time:=true

    STATUS=$?

    echo "index=$index 真实退出码：$STATUS"

    if [ "$STATUS" -ne 0 ]; then
        echo "[失败] 生成进程失败：$sample_id"
        echo "$index" \
          > "$ROOT/matrix16_failed_index.txt"
        exit "$STATUS"
    fi

    if ! verify_sample "$sample_id"; then
        echo "[失败] 进程成功但样本不完整：$sample_id"
        echo "$index" \
          > "$ROOT/matrix16_failed_index.txt"
        exit 6
    fi
done

echo
echo "===== 3. 最终Matrix16审计 ====="

python3 \
  "$WORKTREE/src/vision/scripts/check_mcb_v3_matrix16.py" \
  "$ROOT"

CHECK_STATUS=$?

echo "Matrix16最终审计退出码：$CHECK_STATUS"

if [ "$CHECK_STATUS" -ne 0 ]; then
    echo "[失败] Matrix16最终审计失败"
    exit "$CHECK_STATUS"
fi

rm -f "$ROOT/matrix16_failed_index.txt"

date --iso-8601=seconds \
  > "$ROOT/matrix16_finished_at.txt"

echo
echo "[通过] Matrix16已真实完成并通过审计"
echo "数据集：$ROOT"

exit 0
