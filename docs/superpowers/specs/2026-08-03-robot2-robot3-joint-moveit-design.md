# Robot2 + Robot3 联合 MoveIt 设计

## 1. 目标

- Robot2 与 Robot3 共用一个全局 `/move_group`。
- Robot1 暂时不加入联合 MoveIt，继续保持独立。
- Robot2、Robot3 保持独立 Gazebo 实体和独立 `controller_manager`。
- 联合 MoveIt 同时掌握两台机械臂状态、运动学和碰撞关系。
- 第一阶段优先完成 Robot3 对出料传送带 MCB 的抓取。

## 2. 现有执行接口

- Robot2 机械臂：`/robot2/left_ur5e_arm_controller/follow_joint_trajectory`
- Robot2 夹爪：`/robot2/left_gripper_controller/gripper_cmd`
- Robot3 机械臂：`/robot3/right_ur5e_arm_controller/follow_joint_trajectory`
- Robot3 夹爪：`/robot3/right_gripper_controller/gripper_cmd`
- 两台机械臂的关节状态汇入全局 `/joint_states`。

## 3. 联合规划机器人模型

新增一份仅供 MoveIt 使用的组合 URDF/Xacro。

模型结构：

- 根链接为 `world`。
- Robot2 使用 `left_` 前缀，并保持当前 Gazebo 世界安装位姿。
- Robot3 使用 `right_` 前缀，并保持当前 Gazebo 世界安装位姿。
- 模型包含两套 UR5e 和两套 Robotiq 85 夹爪。
- 不包含 `gazebo_ros2_control` 插件。
- 不生成新的 Gazebo 实体。
- 不启动新的 `controller_manager` 或控制器。
- 不启动第二套发布相同链接 TF 的 `robot_state_publisher`。

## 4. SRDF 规划组

- `left_ur_manipulator`：Robot2 六个机械臂关节。
- `right_ur_manipulator`：Robot3 六个机械臂关节。
- `left_gripper`：Robot2 Robotiq 夹爪。
- `right_gripper`：Robot3 Robotiq 夹爪。
- `dual_arm`：由左右两个机械臂规划组组成的复合组。
- 左右夹爪分别注册为对应机械臂的末端执行器。

## 5. 运动学与规划

- `left_ur_manipulator` 使用独立 KDL 运动学求解器。
- `right_ur_manipulator` 使用独立 KDL 运动学求解器。
- `dual_arm` 不单独配置链式 KDL 求解器。
- OMPL 同时配置左右机械臂组和 `dual_arm` 复合组。
- 第一阶段只要求左右单臂规划可靠，双臂同步规划暂不执行真实动作。

## 6. MoveIt 控制器映射

- Robot2 规划轨迹发送到 `/robot2/left_ur5e_arm_controller`。
- Robot2 夹爪命令发送到 `/robot2/left_gripper_controller`。
- Robot3 规划轨迹发送到 `/robot3/right_ur5e_arm_controller`。
- Robot3 夹爪命令发送到 `/robot3/right_gripper_controller`。
- MoveIt 不负责启动、切换或停止上述控制器。

## 7. 运行结构

- 联合 `move_group` 运行在根命名空间，节点名为 `/move_group`。
- `use_sim_time` 设置为 `true`。
- `move_group` 从全局 `/joint_states` 获取左右机械臂实时状态。
- 现有 Robot2、Robot3 的 `robot_state_publisher` 继续负责实际 TF。
- 启动联合 MoveIt 不得重新启动 Gazebo 或重复生成机械臂。

## 8. 安全与异常处理

- 关节状态不完整时禁止执行轨迹。
- 控制器动作接口不可用时禁止执行并输出明确错误。
- 首次验证先进行仅规划测试，再执行小范围安全运动。
- Robot3 首次接近 MCB 时使用预抓取位姿，不直接下降到工件。
- 规划场景中的传送带、MCB 和装配设备后续作为碰撞物加入。
- MoveIt 启动失败不得影响正在运行的 Gazebo 和输送线。

## 9. 验证顺序

1. 联合 URDF 可以通过 Xacro 解析。
2. SRDF 中五个规划组全部成功加载。
3. `/move_group` 正常启动且没有机器人模型错误。
4. MoveIt 能接收全部 `left_` 和 `right_` 关节状态。
5. Robot3 完成一次仅规划的安全目标测试。
6. Robot3 执行一次小范围关节运动。
7. Robot3 夹爪完成一次开启和关闭测试。
8. Robot2 保持可规划且不受 Robot3 测试影响。
9. Gazebo 中不存在重复 Robot2 或 Robot3 实体。

## 10. 第一阶段验收标准

- `/move_group` 节点存在。
- `left_ur_manipulator` 和 `right_ur_manipulator` 均可规划。
- Robot3 轨迹能够发送到现有控制器并成功执行。
- Robot3 夹爪能够接收开合命令。
- 联合 MoveIt 启动不要求重启 Gazebo。
- Robot1 不进入本阶段联合规划范围。

## 11. 非本阶段目标

- Robot1 与 Robot2、Robot3 的三臂联合规划。
- Robot2 与 Robot3 的同步双臂轨迹执行。
- MCB 到 DIN 导轨的完整装配流程。
- 真机驱动与真机安全配置。
