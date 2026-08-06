#!/usr/bin/env bash
set +e
export GIT_PAGER=cat

# CAMERA_FRAME_GATE
# DIRECT_GENERATOR_EXECUTION
# PER_SAMPLE_VALIDATION

if [ "$#" -ne 1 ]; then
    echo "用法：$0 DATASET_ROOT"
    exit 2
fi

ROOT="$1"
WORKTREE="${MCB_V3_WORKTREE:-/root/ros2_ws/mcb_v3_worktree}"
MAIN_WS="${MCB_V3_MAIN_WS:-/root/ros2_ws/ur5e_grasp_ws}"
PROFILE="$WORKTREE/src/vision/config/mcb_synthetic_matrix80.yaml"
PARAM_FILE="$WORKTREE/src/vision/config/mcb_synthetic_dataset.yaml"
CHECKER="$WORKTREE/src/vision/scripts/check_mcb_v3_matrix80.py"
BATCH_SIZE=10

if [ ! -d "$WORKTREE" ]; then
    echo "[失败] worktree不存在：$WORKTREE"
    exit 2
fi

for required in \
    "$PROFILE" \
    "$PARAM_FILE" \
    "$CHECKER" \
    "$WORKTREE/install/setup.bash"
do
    if [ ! -s "$required" ]; then
        echo "[失败] 缺少运行文件：$required"
        exit 2
    fi
done

mkdir -p "$ROOT"
ROOT="$(cd "$ROOT" && pwd)"

EVENT_FILE="$ROOT/matrix80_runtime_events.jsonl"
FAILED_FILE="$ROOT/matrix80_failed_sample.json"
STARTED_FILE="$ROOT/matrix80_started_at.txt"
LOG_DIR="$ROOT/matrix80_logs"

mkdir -p "$LOG_DIR"
rm -f "$ROOT/matrix80_finished_at.txt"

deactivate 2>/dev/null || true

source /opt/ros/humble/setup.bash
ROS_STATUS=$?

source /usr/share/gazebo/setup.sh
GAZEBO_STATUS=$?

if [ -f "$MAIN_WS/install/setup.bash" ]; then
    source "$MAIN_WS/install/setup.bash"
    MAIN_WS_STATUS=$?
else
    MAIN_WS_STATUS=0
fi

source "$WORKTREE/install/setup.bash"
WORKTREE_STATUS=$?

if [ "$ROS_STATUS" -ne 0 ] \
    || [ "$GAZEBO_STATUS" -ne 0 ] \
    || [ "$MAIN_WS_STATUS" -ne 0 ] \
    || [ "$WORKTREE_STATUS" -ne 0 ]; then
    echo "[失败] ROS/Gazebo工作区环境加载失败"
    echo "ROS=$ROS_STATUS Gazebo=$GAZEBO_STATUS"
    echo "Main=$MAIN_WS_STATUS Worktree=$WORKTREE_STATUS"
    exit 2
fi

append_simple_event()
{
    event_type="$1"
    sample_id="${2:-}"
    detail="${3:-}"

    python3 - \
      "$WORKTREE" \
      "$EVENT_FILE" \
      "$event_type" \
      "$sample_id" \
      "$detail" <<'PY'
from datetime import datetime
from pathlib import Path
import sys

worktree = Path(sys.argv[1])
event_path = Path(sys.argv[2])
event_type = sys.argv[3]
sample_id = sys.argv[4]
detail = sys.argv[5]

sys.path.insert(
    0,
    str(worktree / "src" / "vision"),
)

from vision.mcb_synthetic.matrix80_reliability import (
    append_runtime_event,
)

event = {
    "event_type": event_type,
    "timestamp": datetime.now().astimezone().isoformat(),
}

if sample_id:
    event["sample_id"] = sample_id

if detail:
    event["detail"] = detail

append_runtime_event(event_path, event)
PY
}

append_runner_started()
{
    python3 - \
      "$WORKTREE" \
      "$EVENT_FILE" <<'PY'
from datetime import datetime
from pathlib import Path
import sys

worktree = Path(sys.argv[1])
event_path = Path(sys.argv[2])

sys.path.insert(
    0,
    str(worktree / "src" / "vision"),
)

from vision.mcb_synthetic.matrix80_reliability import (
    append_runtime_event,
    load_runtime_events,
)

events = load_runtime_events(event_path)
run_id = (
    sum(
        event.get("event_type") == "runner_started"
        for event in events
    )
    + 1
)

append_runtime_event(
    event_path,
    {
        "event_type": "runner_started",
        "run_id": run_id,
        "timestamp": datetime.now().astimezone().isoformat(),
    },
)

print(run_id)
PY
}

record_generator_event()
{
    event_type="$1"
    sample_id="$2"
    log_file="$3"
    exit_code="$4"
    detail="${5:-}"

    python3 - \
      "$WORKTREE" \
      "$EVENT_FILE" \
      "$event_type" \
      "$sample_id" \
      "$log_file" \
      "$exit_code" \
      "$detail" <<'PY'
from datetime import datetime
from pathlib import Path
import sys

worktree = Path(sys.argv[1])
event_path = Path(sys.argv[2])
event_type = sys.argv[3]
sample_id = sys.argv[4]
log_path = Path(sys.argv[5])
exit_code = int(sys.argv[6])
detail = sys.argv[7]

sys.path.insert(
    0,
    str(worktree / "src" / "vision"),
)

from vision.mcb_synthetic.matrix80_reliability import (
    append_runtime_event,
    parse_generator_log,
)

parsed = parse_generator_log(
    log_path.read_text(
        encoding="utf-8",
        errors="replace",
    )
)

event = {
    "event_type": event_type,
    "sample_id": sample_id,
    "attempt_count": int(parsed["attempt_count"]),
    "rejection_counts": dict(parsed["rejection_counts"]),
    "generator_reported_success": bool(parsed["generated"]),
    "exit_code": exit_code,
    "timestamp": datetime.now().astimezone().isoformat(),
}

if detail:
    event["detail"] = detail

append_runtime_event(event_path, event)
PY
}

write_failed_state()
{
    sample_id="$1"
    index="$2"
    batch="$3"
    reason="$4"
    exit_code="$5"

    python3 - \
      "$FAILED_FILE" \
      "$sample_id" \
      "$index" \
      "$batch" \
      "$reason" \
      "$exit_code" <<'PY'
from datetime import datetime
import json
from pathlib import Path
import sys

output = Path(sys.argv[1])
sample_id = sys.argv[2]
index = int(sys.argv[3])
batch = int(sys.argv[4])
reason = sys.argv[5]
exit_code = int(sys.argv[6])

payload = {
    "sample_id": sample_id or None,
    "sample_index": index,
    "batch": batch,
    "reason": reason,
    "exit_code": exit_code,
    "timestamp": datetime.now().astimezone().isoformat(),
}

output.write_text(
    json.dumps(
        payload,
        ensure_ascii=False,
        allow_nan=False,
        indent=2,
        sort_keys=True,
    )
    + "\n",
    encoding="utf-8",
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

try:
    lines = manifest.read_text(
        encoding="utf-8"
    ).splitlines()

    for line in lines:
        if not line.strip():
            continue

        record = json.loads(line)

        if record.get("sample_id") == sample_id:
            count += 1
except (OSError, json.JSONDecodeError) as exc:
    print(
        "MANIFEST_INVALID: {}".format(exc),
        file=sys.stderr,
    )
    raise SystemExit(2)

print(count)
PY
}

verify_sample()
{
    sample_id="$1"

    python3 \
      "$CHECKER" \
      "$ROOT" \
      --sample-id "$sample_id"
}

camera_frame_gate()
{
    gate_dir="$(mktemp -d /tmp/matrix80_camera_gate.XXXXXX)"

    timeout 40s ros2 topic echo \
      /robot3_vision/color/camera_info \
      sensor_msgs/msg/CameraInfo \
      --once \
      > "$gate_dir/camera_info.log" 2>&1 &
    info_pid=$!

    timeout 40s ros2 topic echo \
      /robot3_vision/color/image_raw \
      sensor_msgs/msg/Image \
      --once \
      > "$gate_dir/rgb.log" 2>&1 &
    rgb_pid=$!

    timeout 40s ros2 topic echo \
      /robot3_vision/depth/image_raw \
      sensor_msgs/msg/Image \
      --once \
      > "$gate_dir/depth.log" 2>&1 &
    depth_pid=$!

    wait "$info_pid"
    info_status=$?
    wait "$rgb_pid"
    rgb_status=$?
    wait "$depth_pid"
    depth_status=$?

    if [ "$info_status" -ne 0 ] \
        || [ "$rgb_status" -ne 0 ] \
        || [ "$depth_status" -ne 0 ]; then
        echo "[失败] 40秒相机真实帧门禁未通过"
        cat "$gate_dir"/*.log 2>/dev/null
        rm -rf "$gate_dir"
        return 1
    fi

    rm -rf "$gate_dir"
    return 0
}

if [ ! -s "$STARTED_FILE" ]; then
    date --iso-8601=seconds > "$STARTED_FILE"
fi

RUN_ID="$(append_runner_started)"
RUN_EVENT_STATUS=$?

if [ "$RUN_EVENT_STATUS" -ne 0 ]; then
    echo "[失败] 无法写入runner_started事件"
    exit 2
fi

echo "===== Matrix80运行环境 ====="
echo "RUN_ID=$RUN_ID"
echo "WORKTREE=$WORKTREE"
echo "MAIN_WS=$MAIN_WS"
echo "ROOT=$ROOT"
echo "BATCH_SIZE=$BATCH_SIZE"

SERVICE_LIST_FILE="$(mktemp /tmp/matrix80_services.XXXXXX)"
TOPIC_LIST_FILE="$(mktemp /tmp/matrix80_topics.XXXXXX)"

cleanup_lists()
{
    rm -f "$SERVICE_LIST_FILE" "$TOPIC_LIST_FILE"
}
trap cleanup_lists EXIT

ros2 service list > "$SERVICE_LIST_FILE"
SERVICE_LIST_STATUS=$?

ros2 topic list > "$TOPIC_LIST_FILE"
TOPIC_LIST_STATUS=$?

if [ "$SERVICE_LIST_STATUS" -ne 0 ] \
    || [ "$TOPIC_LIST_STATUS" -ne 0 ]; then
    append_simple_event \
      "gazebo_service_failure" \
      "" \
      "ROS_GRAPH_LIST_FAILED"
    write_failed_state "" -1 0 "ROS_GRAPH_LIST_FAILED" 3
    exit 3
fi

for service in \
    /spawn_entity \
    /delete_entity \
    /get_entity_state \
    /set_entity_state
do
    if ! grep -Fxq "$service" "$SERVICE_LIST_FILE"; then
        echo "[失败] Gazebo服务不存在：$service"
        append_simple_event \
          "gazebo_service_failure" \
          "" \
          "$service"
        write_failed_state "" -1 0 \
          "GAZEBO_SERVICE_MISSING:$service" 3
        exit 3
    fi
done

for topic in \
    /robot3_vision/color/camera_info \
    /robot3_vision/color/image_raw \
    /robot3_vision/depth/image_raw
do
    if ! grep -Fxq "$topic" "$TOPIC_LIST_FILE"; then
        echo "[失败] 相机话题不存在：$topic"
        append_simple_event \
          "camera_gate_failure" \
          "" \
          "TOPIC_MISSING:$topic"
        write_failed_state "" -1 0 \
          "CAMERA_TOPIC_MISSING:$topic" 4
        exit 4
    fi
done

if ! camera_frame_gate; then
    append_simple_event \
      "camera_gate_failure" \
      "" \
      "CAMERA_FRAME_GATE"
    write_failed_state "" -1 0 "CAMERA_FRAME_GATE" 4
    exit 4
fi

echo "✅ CAMERA_FRAME_GATE通过"

mapfile -t SAMPLE_LINES < <(
  python3 - "$PROFILE" <<'PY'
from pathlib import Path
import sys
import yaml

path = Path(sys.argv[1])
profile = yaml.safe_load(
    path.read_text(encoding="utf-8")
)
samples = profile.get("samples", [])

if len(samples) != 80:
    raise SystemExit(
        "MATRIX80_PROFILE_SAMPLE_COUNT: {}".format(
            len(samples)
        )
    )

for position, sample in enumerate(samples):
    print(
        "{}\t{}\t{}".format(
            position,
            int(sample["sample_index"]),
            sample["sample_id"],
        )
    )
PY
)

PROFILE_STATUS=$?

if [ "$PROFILE_STATUS" -ne 0 ] \
    || [ "${#SAMPLE_LINES[@]}" -ne 80 ]; then
    echo "[失败] Matrix80 YAML加载失败"
    write_failed_state "" -1 0 "PROFILE_LOAD_FAILED" 2
    exit 2
fi

GENERATED_THIS_RUN=0
SKIPPED_THIS_RUN=0
TOTAL="${#SAMPLE_LINES[@]}"

for line in "${SAMPLE_LINES[@]}"
do
    IFS=$'\t' read -r position index sample_id <<< "$line"
    number=$((position + 1))
    batch=$((position / BATCH_SIZE + 1))
    log_file="$LOG_DIR/${sample_id}.log"

    echo
    echo "========================================"
    echo "Matrix80：${number}/${TOTAL} batch=${batch}/8"
    echo "index=$index sample=$sample_id"
    echo "========================================"

    # PER_SAMPLE_VALIDATION
    if verify_sample "$sample_id" \
        > "$LOG_DIR/${sample_id}_precheck.log" 2>&1; then
        echo "[断点续跑] 已验证，跳过：$sample_id"
        append_simple_event \
          "sample_skipped" \
          "$sample_id" \
          "ALREADY_VALID"
        SKIPPED_THIS_RUN=$((SKIPPED_THIS_RUN + 1))
    else
        EXISTING_COUNT="$(record_count "$sample_id")"
        RECORD_STATUS=$?

        if [ "$RECORD_STATUS" -ne 0 ]; then
            echo "[失败] manifest无法解析：$sample_id"
            append_simple_event \
              "sample_failed" \
              "$sample_id" \
              "MANIFEST_INVALID"
            write_failed_state \
              "$sample_id" \
              "$index" \
              "$batch" \
              "MANIFEST_INVALID" \
              5
            exit 5
        fi

        if [ "$EXISTING_COUNT" -ne 0 ]; then
            echo "[失败] 已提交但单样本检查不通过：$sample_id"
            cat "$LOG_DIR/${sample_id}_precheck.log"
            append_simple_event \
              "sample_failed" \
              "$sample_id" \
              "INVALID_COMMITTED_SAMPLE"
            write_failed_state \
              "$sample_id" \
              "$index" \
              "$batch" \
              "INVALID_COMMITTED_SAMPLE" \
              5
            exit 5
        fi

        echo "===== run_id=$RUN_ID sample=$sample_id =====" \
          > "$log_file"

        # DIRECT_GENERATOR_EXECUTION
        ros2 run vision mcb_synthetic_generate --ros-args \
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
          -p use_sim_time:=true \
          2>&1 | tee -a "$log_file"

        GENERATOR_STATUS="${PIPESTATUS[0]}"

        echo "生成器真实退出码：$GENERATOR_STATUS"

        if [ "$GENERATOR_STATUS" -ne 0 ]; then
            record_generator_event \
              "sample_failed" \
              "$sample_id" \
              "$log_file" \
              "$GENERATOR_STATUS" \
              "GENERATOR_NONZERO_EXIT"
            append_simple_event \
              "generator_exit" \
              "$sample_id" \
              "$GENERATOR_STATUS"
            write_failed_state \
              "$sample_id" \
              "$index" \
              "$batch" \
              "GENERATOR_NONZERO_EXIT" \
              "$GENERATOR_STATUS"
            exit "$GENERATOR_STATUS"
        fi

        if ! verify_sample "$sample_id" \
            > "$LOG_DIR/${sample_id}_postcheck.log" 2>&1; then
            echo "[失败] 生成器返回0但样本验证失败：$sample_id"
            cat "$LOG_DIR/${sample_id}_postcheck.log"
            record_generator_event \
              "sample_failed" \
              "$sample_id" \
              "$log_file" \
              0 \
              "POST_GENERATION_VALIDATION_FAILED"
            write_failed_state \
              "$sample_id" \
              "$index" \
              "$batch" \
              "POST_GENERATION_VALIDATION_FAILED" \
              6
            exit 6
        fi

        record_generator_event \
          "sample_generated" \
          "$sample_id" \
          "$log_file" \
          0 \
          "VALIDATED"
        GENERATED_THIS_RUN=$((GENERATED_THIS_RUN + 1))
        echo "✅ 已生成并验证：$sample_id"
    fi

    if [ $((number % BATCH_SIZE)) -eq 0 ]; then
        echo
        echo "===== 批次${batch}/8完成 ====="
        echo "本轮生成：$GENERATED_THIS_RUN"
        echo "本轮跳过：$SKIPPED_THIS_RUN"
    fi
done

echo
echo "===== Matrix80整集检查 ====="

python3 \
  "$WORKTREE/src/vision/scripts/check_mcb_v3_matrix80.py" \
  "$ROOT" \
  2>&1 | tee "$ROOT/matrix80_final_check.log"

CHECK_STATUS="${PIPESTATUS[0]}"

if [ "$CHECK_STATUS" -ne 0 ]; then
    append_simple_event \
      "sample_failed" \
      "" \
      "FINAL_DATASET_CHECK_FAILED"
else
    append_simple_event \
      "runner_completed" \
      "" \
      "FINAL_DATASET_CHECK_PASSED"
fi

FINISHED_AT="$(date --iso-8601=seconds)"

python3 - \
  "$WORKTREE" \
  "$PROFILE" \
  "$EVENT_FILE" \
  "$STARTED_FILE" \
  "$FINISHED_AT" \
  "$ROOT/matrix80_reliability.json" <<'PY'
import json
from pathlib import Path
import sys

import yaml

worktree = Path(sys.argv[1])
profile_path = Path(sys.argv[2])
event_path = Path(sys.argv[3])
started_path = Path(sys.argv[4])
finished_at = sys.argv[5]
output = Path(sys.argv[6])

sys.path.insert(
    0,
    str(worktree / "src" / "vision"),
)

from vision.mcb_synthetic.matrix80_reliability import (
    build_reliability_report,
    load_runtime_events,
)

profile = yaml.safe_load(
    profile_path.read_text(encoding="utf-8")
)
events = load_runtime_events(event_path)
started_at = started_path.read_text(
    encoding="utf-8"
).strip()

report = build_reliability_report(
    profile,
    events,
    started_at,
    finished_at,
)

output.write_text(
    json.dumps(
        report,
        ensure_ascii=False,
        allow_nan=False,
        indent=2,
        sort_keys=True,
    )
    + "\n",
    encoding="utf-8",
)

print(
    json.dumps(
        report,
        ensure_ascii=False,
        indent=2,
        sort_keys=True,
    )
)
PY

RELIABILITY_STATUS=$?

if [ "$CHECK_STATUS" -ne 0 ]; then
    write_failed_state "" -1 0 \
      "FINAL_DATASET_CHECK_FAILED" \
      "$CHECK_STATUS"
    exit "$CHECK_STATUS"
fi

if [ "$RELIABILITY_STATUS" -ne 0 ]; then
    write_failed_state "" -1 0 \
      "RELIABILITY_REPORT_FAILED" \
      "$RELIABILITY_STATUS"
    exit "$RELIABILITY_STATUS"
fi

rm -f "$FAILED_FILE"

date --iso-8601=seconds \
  > "$ROOT/matrix80_finished_at.txt"

echo
echo "[通过] Matrix80已完成整集检查和可靠性报告"
echo "数据集：$ROOT"
echo "本轮生成：$GENERATED_THIS_RUN"
echo "本轮跳过：$SKIPPED_THIS_RUN"

exit 0
