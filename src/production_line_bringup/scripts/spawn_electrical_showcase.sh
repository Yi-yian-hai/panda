#!/usr/bin/env bash

set +e

command -v ros2 >/dev/null 2>&1 || {
    echo "[失败] 找不到 ros2，请先加载 ROS 2 环境"
    exit 2
}

ros2 service list 2>/dev/null | awk '$0 == "/spawn_entity" {found=1} END {exit !found}' || {
    echo "[失败] /spawn_entity 服务不在线"
    exit 3
}

CONVEYOR_PREFIX="$(ros2 pkg prefix conveyor_belt_sim 2>/dev/null)"

if [ -z "$CONVEYOR_PREFIX" ]; then
    echo "[失败] 找不到 conveyor_belt_sim"
    echo "[提示] 请先 source install/setup.bash"
    exit 4
fi

MODEL_ROOT="$CONVEYOR_PREFIX/share/conveyor_belt_sim/models"

RACK="$MODEL_ROOT/dg_electrical_showcase_rack/model.sdf"
MCB="$MODEL_ROOT/dg_real_chint_nxb63_2p/model.sdf"
CONTACTOR="$MODEL_ROOT/dg_real_chint_cjx2/model.sdf"
TERMINAL="$MODEL_ROOT/dg_real_chint_sak25/model.sdf"

for MODEL_FILE in "$RACK" "$MCB" "$CONTACTOR" "$TERMINAL"; do
    if [ ! -f "$MODEL_FILE" ]; then
        echo "[失败] 找不到模型文件：$MODEL_FILE"
        exit 5
    fi
done

names=(
    dg_electrical_showcase_rack
    dg_real_mcb_preview
    dg_real_contactor_preview
    dg_real_terminal_preview
    dg_real_terminal_02
    dg_real_terminal_03
    dg_real_terminal_04
    dg_real_terminal_05
    dg_real_terminal_06
)

files=(
    "$RACK"
    "$MCB"
    "$CONTACTOR"
    "$TERMINAL"
    "$TERMINAL"
    "$TERMINAL"
    "$TERMINAL"
    "$TERMINAL"
    "$TERMINAL"
)

poses=(
    "0.20 -1.90 0.00 0 0 3.141593"
    "0.3471 -2.015 1.180 -3.141593 -1.570796 0"
    "0.255 -2.010 1.13475 0 0 -3.141593"
    "0.1400 -2.015 1.155 0 0 -1.570796"
    "0.1332 -2.015 1.155 0 0 -1.570796"
    "0.1264 -2.015 1.155 0 0 -1.570796"
    "0.1196 -2.015 1.155 0 0 -1.570796"
    "0.1128 -2.015 1.155 0 0 -1.570796"
    "0.1060 -2.015 1.155 0 0 -1.570796"
)

echo "========================================"
echo " 正泰电气展示台一键恢复"
echo "========================================"

echo "[1/2] 清理旧实体"

for name in "${names[@]}"; do
    timeout 5s ros2 service call \
        /delete_entity \
        gazebo_msgs/srv/DeleteEntity \
        "{name: '$name'}" \
        >/dev/null 2>&1 || true
done

sleep 2

echo "[2/2] 重新生成实体"

pass=0

for i in "${!names[@]}"; do
    read -r x y z roll pitch yaw <<< "${poses[$i]}"

    echo
    echo "[生成] ${names[$i]}"

    timeout 70s ros2 run gazebo_ros spawn_entity.py \
        -entity "${names[$i]}" \
        -file "${files[$i]}" \
        -x "$x" \
        -y "$y" \
        -z "$z" \
        -R "$roll" \
        -P "$pitch" \
        -Y "$yaw" \
        -timeout 60

    rc=$?

    if [ "$rc" -eq 0 ]; then
        echo "[通过] ${names[$i]}"
        pass=$((pass + 1))
    else
        echo "[失败] ${names[$i]}，退出代码：$rc"
    fi

    if [ "$i" -eq 0 ]; then
        sleep 2
    else
        sleep 1
    fi
done

echo
echo "恢复结果：$pass/${#names[@]}"

if [ "$pass" -eq "${#names[@]}" ]; then
    echo "[全部通过] 电气展示台恢复完成"
else
    echo "[未完全通过] 请检查上方失败实体"
fi

echo "脚本执行结束，当前终端保持打开"
