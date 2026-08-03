#!/usr/bin/env bash
set -u

ENTITY="dg_mcb_outfeed_test"
POWER_SERVICE="/transfer_outfeed/CONVEYORPOWER"
RESET_SERVICE="/production_line/reset_outfeed_auto_stop"
READY_TOPIC="/production_line/robot3_pick_ready"
READY_LOG="$(mktemp)"
ECHO_PID=""
MODEL="$(ros2 pkg prefix conveyor_belt_sim)/share/conveyor_belt_sim/models/dg_mcb_2p/model.sdf"

set_power() {
  local out
  out="$(timeout 10s ros2 service call "$POWER_SERVICE" conveyorbelt_msgs/srv/ConveyorBeltControl "{power: $1}" 2>&1)"
  printf "%s\n" "$out"
  [[ "$out" == *"success=True"* ]]
}

cleanup() {
  set_power 0.0 >/dev/null 2>&1 || true
  [[ -n "$ECHO_PID" ]] && kill "$ECHO_PID" 2>/dev/null || true
  rm -f "$READY_LOG"
}
trap cleanup EXIT INT TERM

[[ -f "$MODEL" ]] || { echo "[失败] 模型不存在：$MODEL"; exit 2; }

echo "[1/6] 停止出料传送带"
set_power 0.0 || exit 3

echo "[2/6] 删除旧测试实体"
timeout 8s ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: \"$ENTITY\"}" >/dev/null 2>&1 || true

echo "[3/6] 复位自动停车状态"
RESET_OUTPUT="$(timeout 10s ros2 service call "$RESET_SERVICE" std_srvs/srv/Trigger "{}" 2>&1)"
printf "%s\n" "$RESET_OUTPUT"
[[ "$RESET_OUTPUT" == *"success=True"* ]] || exit 4

echo "[4/6] 生成动态MCB"
timeout 70s ros2 run gazebo_ros spawn_entity.py -entity "$ENTITY" -file "$MODEL" -x -1.1106 -y -1.2000 -z 0.7480 -R 0 -P 0 -Y -0.000184 -timeout 60 || exit 5
sleep 2

PYTHONUNBUFFERED=1 ros2 topic echo --qos-durability transient_local --qos-reliability reliable "$READY_TOPIC" std_msgs/msg/Bool >"$READY_LOG" 2>&1 &
ECHO_PID=$!

echo "[5/6] 启动出料传送带，功率15.0"
set_power 15.0 || exit 6

echo "[6/6] 等待光电停车和Robot3抓取就绪"
for _ in $(seq 1 80); do
  grep -q "^data: true$" "$READY_LOG" && { echo "[通过] MCB已到达Robot3抓取位，传送带已自动停止"; exit 0; }
  sleep 0.5
done

echo "[失败] 40秒内未收到robot3_pick_ready=true"
cat "$READY_LOG"
exit 7
