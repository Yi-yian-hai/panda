# Robot3 MCB 演示抓取设计

## 目标
使用现有 Robot3、MoveIt 和夹爪控制器，抓取出料传送带上的 dg_mcb_outfeed_test，并抬升至少 0.08 m。不得生成新的机械臂或 Gazebo 场景。

## 已有接口
- MoveIt 组：right_ur_manipulator
- 工具坐标系：right_robotiq_85_base_link
- 工件实体：dg_mcb_outfeed_test
- 就绪话题：/production_line/robot3_pick_ready
- 夹爪动作：/robot3/right_gripper_controller/gripper_cmd
- Gazebo 状态服务：/get_entity_state、/set_entity_state

## 执行流程
1. 等待 robot3_pick_ready=true。
2. 实时读取工件世界坐标。
3. 张开 Robot3 夹爪。
4. 保持当前夹爪朝下姿态，规划到预抓取点。
5. 低速下降到抓取点。
6. 闭合夹爪。
7. 锁定工件并使其跟随夹爪。
8. 垂直抬升 0.10 m。
9. 输出 [ROBOT3_PICK_PASS]。

## 工件锁定策略
优先使用已有 Gazebo 附着服务；若环境中不存在附着服务，则通过 /set_entity_state 周期性更新工件位姿，使其跟随夹爪。演示结束或失败时停止跟随。

## 可调参数
- pregrasp_clearance：预抓取高度，默认 0.12 m。
- tool_grasp_offset_z：工具坐标系到夹持中心的垂直偏移，默认 0.14 m。
- lift_distance：抬升距离，默认 0.10 m。
- velocity_scale：运动速度比例，默认 0.08。
- acceleration_scale：加速度比例，默认 0.08。

## 安全与失败处理
- 工件坐标读取失败时禁止运动。
- MoveIt 当前状态无效时立即退出。
- 预抓取、下降或抬升任一步规划失败时停止后续动作。
- 夹爪动作失败时不启用工件锁定。
- 工件锁定后抬升失败时解除锁定。

## 验收标准
- Gazebo 中仍然只有原来的三台机械臂。
- Robot3 到达工件上方并完成下降。
- Robot3 夹爪成功闭合。
- 工件离开传送带至少 0.08 m。
- 日志出现 [ROBOT3_PICK_PASS]。

## 测试
- 配置契约测试检查组名、工件名、速度限制和成功标志。
- 构建和现有 pytest 全部通过。
- 在完整生产线场景中执行一次端到端抓取验收。
