#!/usr/bin/env bash
set -Eeo pipefail

WS="/root/ros2_ws/ur5e_grasp_ws"
ARIAC_ROOT="${WS}/external/industrial_assets/ARIAC"
ARIAC_MODELS="${ARIAC_ROOT}/ariac_gazebo/models"

TMP_ROOT="/tmp/ariac_all_preview"
PREFIX="ariac_preview_"
LAYOUT_FILE="${TMP_ROOT}/layout.csv"

source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"

if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
else
    source /usr/share/gazebo-11/setup.sh
fi

test -d "${ARIAC_MODELS}" || {
    echo "错误：找不到ARIAC模型目录：${ARIAC_MODELS}"
    exit 1
}

export GAZEBO_MODEL_PATH="${ARIAC_MODELS}:/root/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_RESOURCE_PATH="${ARIAC_ROOT}/ariac_gazebo:${GAZEBO_RESOURCE_PATH:-}"

rm -rf "${TMP_ROOT}"
mkdir -p "${TMP_ROOT}"

echo "===== 生成安全预览版SDF ====="

python3 - "${ARIAC_MODELS}" "${TMP_ROOT}" <<'PY'
from __future__ import annotations

import sys
from pathlib import Path
import xml.etree.ElementTree as ET

models_root = Path(sys.argv[1])
output_root = Path(sys.argv[2])

def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]

created = 0
failed = 0

for model_dir in sorted(models_root.iterdir()):
    if not model_dir.is_dir():
        continue

    source_sdf = model_dir / "model.sdf"
    if not source_sdf.is_file():
        continue

    try:
        tree = ET.parse(source_sdf)
        root = tree.getroot()

        model = None
        if local_name(root.tag) == "model":
            model = root
        else:
            for child in root:
                if local_name(child.tag) == "model":
                    model = child
                    break

        if model is None:
            raise RuntimeError("没有找到<model>节点")

        # 临时删除所有专用插件，避免ARIAC Galactic插件在Humble下报错。
        removed_plugins = 0
        for parent in root.iter():
            for child in list(parent):
                if local_name(child.tag) == "plugin":
                    parent.remove(child)
                    removed_plugins += 1

        # 全部临时设为静态，防止零件掉落、AGV运动或模型相互碰撞。
        static_node = None
        for child in model:
            if local_name(child.tag) == "static":
                static_node = child
                break

        if static_node is None:
            static_node = ET.Element("static")
            static_node.text = "true"
            model.insert(0, static_node)
        else:
            static_node.text = "true"

        destination = output_root / f"{model_dir.name}.sdf"

        try:
            ET.indent(tree, space="  ")
        except AttributeError:
            pass

        tree.write(
            destination,
            encoding="utf-8",
            xml_declaration=False,
        )

        print(
            f"[成功] {model_dir.name:<22} "
            f"移除插件={removed_plugins}"
        )
        created += 1

    except Exception as exc:
        print(f"[失败] {model_dir.name}: {exc}")
        failed += 1

print()
print(f"成功生成：{created}")
print(f"生成失败：{failed}")

if created == 0:
    raise SystemExit(1)
PY

echo
echo "===== 等待Gazebo生成服务 ====="

if ! timeout 30 bash -c '
    until ros2 service list 2>/dev/null |
          grep -qx "/spawn_entity"; do
        sleep 1
    done
'; then
    echo "错误：30秒内没有发现/spawn_entity"
    echo "请确认终端1中的Gazebo仍在运行。"
    exit 1
fi

echo "Gazebo生成服务已经就绪"

echo "entity,model,x,y,z,yaw" > "${LAYOUT_FILE}"

mapfile -t MODELS < <(
    find "${TMP_ROOT}" \
    -maxdepth 1 \
    -type f \
    -name "*.sdf" \
    -printf "%f\n" \
    | sed 's/\.sdf$//' \
    | sort
)

NORMAL_INDEX=0
SUCCESS_COUNT=0
FAIL_COUNT=0

echo
echo "===== 开始生成全部ARIAC模型 ====="

for MODEL_NAME in "${MODELS[@]}"; do
    ENTITY_NAME="${PREFIX}${MODEL_NAME}"
    MODEL_SDF="${TMP_ROOT}/${MODEL_NAME}.sdf"

    # 大型环境模型放到远处，避免覆盖三机械臂生产线。
    case "${MODEL_NAME}" in
        floor)
            X="80.0"
            Y="0.0"
            Z="0.0"
            ;;

        warehouse)
            X="80.0"
            Y="35.0"
            Z="0.0"
            ;;

        agv_path)
            X="80.0"
            Y="-35.0"
            Z="0.02"
            ;;

        *)
            COLUMN=$((NORMAL_INDEX % 5))
            ROW=$((NORMAL_INDEX / 5))

            X="$(
                awk -v column="${COLUMN}" \
                'BEGIN {printf "%.2f", 10.0 + column * 5.0}'
            )"

            Y="$(
                awk -v row="${ROW}" \
                'BEGIN {printf "%.2f", -10.0 + row * 5.0}'
            )"

            Z="0.0"

            # 小型工件和桌面物品悬空展示，便于观察。
            case "${MODEL_NAME}" in
                assembly_insert|battery|computer|computer_2|\
                kit_tray|pump|regulator|sensor)
                    Z="1.0"
                    ;;
            esac

            NORMAL_INDEX=$((NORMAL_INDEX + 1))
            ;;
    esac

    echo
    echo "----------------------------------------"
    echo "模型：${MODEL_NAME}"
    echo "实体：${ENTITY_NAME}"
    echo "坐标：x=${X} y=${Y} z=${Z}"

    ros2 service call \
    /delete_entity \
    gazebo_msgs/srv/DeleteEntity \
    "{name: '${ENTITY_NAME}'}" \
    >/dev/null 2>&1 || true

    if ros2 run gazebo_ros spawn_entity.py \
        -entity "${ENTITY_NAME}" \
        -file "${MODEL_SDF}" \
        -x "${X}" \
        -y "${Y}" \
        -z "${Z}" \
        -Y "0.0"
    then
        echo "${ENTITY_NAME},${MODEL_NAME},${X},${Y},${Z},0.0" \
        >> "${LAYOUT_FILE}"

        SUCCESS_COUNT=$((SUCCESS_COUNT + 1))
    else
        echo "[警告] ${MODEL_NAME}生成失败，继续下一个"
        FAIL_COUNT=$((FAIL_COUNT + 1))
    fi

    sleep 0.3
done

echo
echo "========================================"
echo "ARIAC模型批量加载结束"
echo "成功：${SUCCESS_COUNT}"
echo "失败：${FAIL_COUNT}"
echo "布局：${LAYOUT_FILE}"
echo "========================================"

echo
echo "===== Gazebo中的ARIAC实体 ====="

gz model -l 2>/dev/null |
grep "^${PREFIX}" |
sort || true
