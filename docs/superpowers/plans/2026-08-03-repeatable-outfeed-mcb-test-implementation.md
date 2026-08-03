# Repeatable Outfeed MCB Test Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 同一 Gazebo 会话中重复生成 MCB、输送、光电停车并发布 Robot3 抓取就绪。

**Architecture:** `OutfeedStopState` 管理三帧检测和复位；自动停车节点提供 `std_srvs/srv/Trigger`；独立脚本完成停止、删除、复位、生成、启动和等待。主启动文件不改。

**Tech Stack:** ROS 2 Humble、Gazebo Classic 11、C++17、rclcpp、std_srvs、GTest、Bash。

## Global Constraints

- 实体 `dg_mcb_outfeed_test`，模型 `dg_mcb_2p`
- 位姿 `-1.1106 -1.2000 0.7480 0 0 -0.000184`
- 复位服务 `/production_line/reset_outfeed_auto_stop`
- 出料带服务 `/transfer_outfeed/CONVEYORPOWER`，功率 `15.0`
- 就绪话题 `/production_line/robot3_pick_ready`
- 距离 `<0.40 m`、连续 3 帧
- 同一场景连续成功两次
- 不修改主启动文件；不提交 `third_party/`、`tools/` 和无关机械臂文件

### Task 1: 可复位状态机

**Files:**
- Create: `src/production_line_control/include/production_line_control/outfeed_stop_state.hpp`
- Create: `src/production_line_control/test/test_outfeed_stop_state.cpp`
- Modify: `src/production_line_control/CMakeLists.txt`
- Modify: `src/production_line_control/package.xml`

- [ ] 写 GTest：三帧触发、丢帧清零、reset 后再次触发。
- [ ] 先运行测试，确认因头文件不存在而失败。
- [ ] 实现 `observe()`、`reset()`、`triggered()`、`detectedFrames()`。
- [ ] 运行 `colcon build --packages-select production_line_control --symlink-install`。
- [ ] 运行 `colcon test --packages-select production_line_control --event-handlers console_direct+` 并确认通过。
- [ ] Commit: `test: add reusable outfeed stop state`

### Task 2: R2 复位服务

**Files:**
- Modify: `src/production_line_control/src/outfeed_auto_stop_node.cpp`
- Modify: `src/production_line_control/CMakeLists.txt`
- Modify: `src/production_line_control/package.xml`

- [ ] 添加 `std_srvs`，节点改用 `OutfeedStopState`。
- [ ] 创建 Trigger 服务；回调 reset 并发布 `robot3_pick_ready=false`。
- [ ] 构建后调用服务，确认 `success=true` 且就绪状态为 false。
- [ ] Commit: `feat: add outfeed auto-stop reset service`

### Task 3: A1 测试脚本

**Files:**
- Create: `src/production_line_bringup/scripts/spawn_outfeed_mcb_test.sh`
- Modify: `src/production_line_bringup/CMakeLists.txt`
- Modify: `src/production_line_bringup/package.xml`

- [ ] 检查 `/spawn_entity`、`/delete_entity`、皮带控制服务和复位服务。
- [ ] 停带→删旧实体→复位→按固定位姿生成→等待 2 秒→功率 15.0。
- [ ] 超时等待 `robot3_pick_ready=true`；成功返回 0，失败返回非零。
- [ ] 执行 `bash -n`、构建和安装路径检查。
- [ ] Commit: `feat: add repeatable outfeed MCB test script`

### Task 4: 双轮验收

- [ ] 同一 Gazebo 会话连续运行 `ros2 run production_line_bringup spawn_outfeed_mcb_test.sh` 两次。
- [ ] 两轮均确认生成、沿 +Y 输送、三帧触发、自动停车、ready=true、退出码 0。
- [ ] 确认无 BrokenPipe、重复节点、穿透或倾倒。
- [ ] 精准暂存并确保 `git diff --cached --check` 为 0。
- [ ] Commit: `feat: complete repeatable outfeed MCB transport test`
