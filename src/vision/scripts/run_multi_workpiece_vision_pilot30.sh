#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -ne 0 ]; then
    echo "用法：$0" >&2
    exit 2
fi

WORKTREE="${MWV1_WORKTREE:-/root/ros2_ws/mcb_v3_worktree}"
OUTPUT_BASE="${MWV1_OUTPUT_BASE:-/root/ros2_ws/multi_workpiece_datasets}"
ROOT_POINTER="${MWV1_ROOT_POINTER:-/tmp/multi_workpiece_vision_pilot30_root.txt}"
TIMESTAMP="${MWV1_TIMESTAMP:-$(date -u +%Y%m%dT%H%M%SZ)}"
ROOT="$OUTPUT_BASE/multi_workpiece_vision_pilot30_$TIMESTAMP"
CONFIG="$WORKTREE/src/vision/config/multi_workpiece_vision_pilot30.yaml"
CHECKER="$WORKTREE/src/vision/scripts/check_multi_workpiece_vision_pilot30.py"
CONTACT_SHEET="$WORKTREE/src/vision/scripts/make_multi_workpiece_contact_sheet.py"
MODEL_ROOT="$WORKTREE/src/conveyor_belt_sim/models"

for required in "$CONFIG" "$CHECKER" "$CONTACT_SHEET"; do
    if [ ! -s "$required" ]; then
        echo "[失败] 缺少 Pilot30 文件：$required" >&2
        exit 2
    fi
done

for model in \
    dg_real_chint_nxb63_2p \
    dg_real_chint_cjx2 \
    dg_real_chint_sak25
do
    if [ ! -s "$MODEL_ROOT/$model/model.sdf" ] \
        || [ ! -s "$MODEL_ROOT/$model/meshes/model.stl" ]; then
        echo "[失败] 缺少 Gazebo 模型：$model" >&2
        exit 2
    fi
done

mkdir -p "$OUTPUT_BASE"
OUTPUT_BASE="$(cd "$OUTPUT_BASE" && pwd -P)"
ROOT="$OUTPUT_BASE/multi_workpiece_vision_pilot30_$TIMESTAMP"
if [ -e "$ROOT" ]; then
    echo "[失败] Pilot30 输出已存在：$ROOT" >&2
    exit 2
fi
mkdir -p "$ROOT"

record_command()
{
    if [ -n "${MWV1_COMMAND_LOG:-}" ]; then
        printf '%s\n' "$1" >> "$MWV1_COMMAND_LOG"
    fi
}

if [ "${MWV1_SKIP_ENV_SETUP:-0}" != "1" ]; then
    set +u
    source /opt/ros/humble/setup.bash
    source /usr/share/gazebo/setup.sh
    source "$WORKTREE/install/setup.bash"
    set -u
fi

if [ "${MWV1_DRY_RUN:-0}" != "1" ]; then
    SERVICE_LIST="$(ros2 service list)"
    TOPIC_LIST="$(ros2 topic list)"
    for service in /spawn_entity /delete_entity /get_entity_state /set_entity_state; do
        if ! grep -Fxq "$service" <<< "$SERVICE_LIST"; then
            echo "[失败] Gazebo 服务不可用：$service" >&2
            exit 3
        fi
    done
    for topic in \
        /robot3_vision/color/image_raw \
        /robot3_vision/depth/image_raw \
        /robot3_vision/color/camera_info
    do
        if ! grep -Fxq "$topic" <<< "$TOPIC_LIST"; then
            echo "[失败] Robot3 话题不可用：$topic" >&2
            exit 3
        fi
    done
fi

export GAZEBO_MODEL_PATH="$MODEL_ROOT${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"

for index in $(seq 0 29); do
    record_command "generator $index $ROOT"
    if [ "${MWV1_DRY_RUN:-0}" != "1" ]; then
        ros2 run vision multi_workpiece_synthetic_generate --ros-args \
            -p "dataset_root:=$ROOT" \
            -p pilot_profile:=pilot30_v1 \
            -p num_samples:=1 \
            -p "start_index:=$index" \
            -p random_seed:=20260807 \
            -p maximum_sample_retries:=10 \
            -p resume:=false \
            -p use_sim_time:=true
    fi
done

record_command "checker $ROOT"
if [ "${MWV1_DRY_RUN:-0}" != "1" ]; then
    python3 "$CHECKER" "$ROOT"
fi

CONTACT_OUTPUT="$ROOT/contact_sheet.png"
record_command "contact_sheet $ROOT $CONTACT_OUTPUT"
if [ "${MWV1_DRY_RUN:-0}" != "1" ]; then
    python3 "$CONTACT_SHEET" "$ROOT" "$CONTACT_OUTPUT"
fi

printf '%s\n' "$ROOT" > "$ROOT_POINTER"
printf 'Pilot30 complete: %s\n' "$ROOT"
