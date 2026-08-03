# Robot3 MCB Pick Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 使用当前 Robot3 抓取 dg_mcb_outfeed_test，并将工件从传送带抬升至少 0.08 m。

**Architecture:** Robot3 抓取节点负责 MoveIt 规划、夹爪动作和流程控制；独立工件跟随节点通过 Gazebo /set_entity_state 将工件锁定到当前夹爪。两者通过 Trigger 服务连接，不生成任何新机械臂或场景。

**Tech Stack:** ROS 2 Humble、MoveIt 2、Gazebo Classic、rclcpp、rclpy、tf2_ros、gazebo_msgs、control_msgs。

## Global Constraints
- 只能控制当前 robot3_cell，不允许生成新的 Gazebo 机械臂。
- MoveIt 规划组固定为 right_ur_manipulator。
- 工具坐标系固定为 right_robotiq_85_base_link。
- 工件名称固定为 dg_mcb_outfeed_test。
- 最大速度和加速度比例均为 0.08。
- 抬升距离为 0.10 m，验收最小高度为 0.08 m。

---

### Task 1: 添加抓取配置契约测试

**Files:**
- Modify: `src/ur5e_gripper_moveit_config/test/test_robot2_robot3_moveit_config.py`
- Test: `src/ur5e_gripper_moveit_config/test/test_robot2_robot3_moveit_config.py`

**Interfaces:**
- Produces: 对抓取节点、工件跟随节点、组名、实体名和成功标志的静态契约。

- [ ] **Step 1:** 添加失败测试，检查 `robot3_pick_mcb.cpp` 和 `robot3_object_follower.py` 存在。
- [ ] **Step 2:** 运行 `python3 -m pytest src/ur5e_gripper_moveit_config/test/test_robot2_robot3_moveit_config.py -k robot3_pick -q`，预期 FAIL。
- [ ] **Step 3:** 测试必须检查 `right_ur_manipulator`、`dg_mcb_outfeed_test`、`0.08` 和 `ROBOT3_PICK_PASS`。
- [ ] **Step 4:** 后续两个节点创建后重新运行，预期 PASS。
- [ ] **Step 5:** 提交 `test: add Robot3 MCB pick contracts`。

### Task 2: 实现 Gazebo 工件跟随节点

**Files:**
- Create: `src/ur5e_gripper_moveit_config/scripts/robot3_object_follower.py`
- Modify: `src/ur5e_gripper_moveit_config/CMakeLists.txt`
- Modify: `src/ur5e_gripper_moveit_config/package.xml`

**Interfaces:**
- Consumes: `/get_entity_state`、`/set_entity_state` 和 TF `world -> right_robotiq_85_base_link`。
- Produces: `/production_line/lock_robot3_mcb` 和 `/production_line/unlock_robot3_mcb`，类型为 `std_srvs/srv/Trigger`。

- [ ] **Step 1:** 为 `compute_offset()` 和 `apply_offset()` 添加失败单元测试。
- [ ] **Step 2:** 实现两个纯函数，记录工件与夹爪的世界坐标差值。
- [ ] **Step 3:** 实现锁定服务：读取工件坐标和夹爪 TF，并保存位置偏移及工件姿态。
- [ ] **Step 4:** 以 30 Hz 调用 `/set_entity_state`，让工件平移跟随夹爪。
- [ ] **Step 5:** 实现解除锁定服务并保证 Ctrl+C 干净退出。
- [ ] **Step 6:** 安装 Python 可执行文件，添加 `gazebo_msgs`、`tf2_ros`、`std_srvs` 依赖。
- [ ] **Step 7:** 运行 Python 语法检查和 pytest，预期全部通过。
- [ ] **Step 8:** 提交 `feat: add Robot3 Gazebo object follower`。

### Task 3: 实现 Robot3 固定坐标抓取节点

**Files:**
- Create: `src/ur5e_gripper_moveit_config/src/robot3_pick_mcb.cpp`
- Modify: `src/ur5e_gripper_moveit_config/CMakeLists.txt`
- Modify: `src/ur5e_gripper_moveit_config/package.xml`

**Interfaces:**
- Consumes: `/production_line/robot3_pick_ready`、`/get_entity_state`、Robot3 夹爪动作服务器和工件锁定服务。
- Produces: 日志 `[ROBOT3_PICK_PASS]`，失败时返回非零退出码。

- [ ] **Step 1:** 等待 transient-local 就绪话题为 true，超时则退出。
- [ ] **Step 2:** 读取 dg_mcb_outfeed_test 的实时世界坐标。
- [ ] **Step 3:** 通过 GripperCommand 动作将夹爪打开到 0.0。
- [ ] **Step 4:** 保持当前末端姿态，规划到工件上方 0.12 m 的预抓取点。
- [ ] **Step 5:** 低速下降，使工具基座位于工件上方 0.14 m。
- [ ] **Step 6:** 将夹爪闭合到 0.35，并确认 reached_goal=true。
- [ ] **Step 7:** 调用 `/production_line/lock_robot3_mcb`。
- [ ] **Step 8:** 将末端垂直抬升 0.10 m。
- [ ] **Step 9:** 重新读取工件坐标，确认上升至少 0.08 m，并输出 `[ROBOT3_PICK_PASS]`。
- [ ] **Step 10:** 构建和测试后提交 `feat: add Robot3 MCB pick sequence`。

### Task 4: 集成抓取启动参数

**Files:**
- Modify: `src/ur5e_gripper_moveit_config/launch/robot2_robot3_moveit.launch.py`

**Interfaces:**
- Consumes: launch 参数 `run_robot3_pick`，默认 false。
- Produces: 启用时启动工件跟随节点、move_group 和 Robot3 抓取节点。

- [ ] **Step 1:** 添加失败契约测试，检查 launch 参数及两个节点。
- [ ] **Step 2:** 添加 `run_robot3_pick:=false`，默认运行不会抓取或生成实体。
- [ ] **Step 3:** 启用参数时启动 follower 和 pick 节点。
- [ ] **Step 4:** 运行 launch 语法检查、pytest 和 colcon build。
- [ ] **Step 5:** 提交 `feat: launch Robot3 MCB pick workflow`。

### Task 5: 端到端运行验收

**Files:**
- No source changes unless runtime verification exposes a defect.

**Interfaces:**
- Consumes: 完整生产线主场景和 `run_robot3_pick:=true`。
- Produces: 抓取运行日志及最终验收结果。

- [ ] **Step 1:** 运行 `spawn_outfeed_mcb_test.sh`，确认光电停车。
- [ ] **Step 2:** 启动联合 MoveIt 并启用 Robot3 抓取。
- [ ] **Step 3:** 验证 Gazebo 仍只有 robot1_cell、robot2_cell、robot3_cell。
- [ ] **Step 4:** 验证夹爪闭合、工件离开传送带并抬升至少 0.08 m。
- [ ] **Step 5:** 验证日志出现 `[ROBOT3_PICK_PASS]`，不存在规划或执行失败。
- [ ] **Step 6:** 运行完整 pytest、构建和 `git diff --check`。
- [ ] **Step 7:** 提交最终运行修复；没有修复则不创建空提交。

---

## 完成标准
- 所有 pytest 通过。
- ur5e_gripper_moveit_config 构建成功。
- Robot3 完成预抓取、下降、闭合和抬升。
- 工件抬升至少 0.08 m。
- Gazebo 中没有重复机械臂。
