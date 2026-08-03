# Robot2 + Robot3 Joint MoveIt Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** 为 Robot2 和 Robot3 建立一个联合 `/move_group`，并验证 Robot3 可通过现有控制器完成规划、小范围执行和夹爪动作。

**Architecture:** MoveIt 使用一份仅用于规划的双机器人模型。Gazebo 中 Robot2、Robot3 仍是独立实体，并继续使用各自的 controller_manager。

**Tech Stack:** ROS 2 Humble、MoveIt 2、Xacro、SRDF、OMPL、KDL、ros2_control、Gazebo Classic、C++17、pytest。

## Global Constraints

- Robot2 与 Robot3 共用一个根命名空间下的 `/move_group`。
- Robot1 不进入本阶段联合规划模型。
- 不重新生成 Gazebo 机械臂，不启动新的 controller_manager。
- Robot2、Robot3 的安装位姿必须继续来自 warehouse_layout.yaml。
- 首次真实运动速度和加速度缩放均为 0.10。
- 不暂存 split_three_ur5e_sim_control.launch.py、third_party 或 tools。

## File Map

- Create: `src/ur5e_gripper_moveit_config/urdf/robot2_robot3_moveit.urdf.xacro`
- Create: `src/ur5e_gripper_moveit_config/srdf/robot2_robot3_moveit.srdf.xacro`
- Create: `src/ur5e_gripper_moveit_config/config/robot2_robot3_kinematics.yaml`
- Create: `src/ur5e_gripper_moveit_config/config/robot2_robot3_moveit_controllers.yaml`
- Create: `src/ur5e_gripper_moveit_config/config/robot2_robot3_ompl_planning.yaml`
- Create: `src/ur5e_gripper_moveit_config/launch/robot2_robot3_moveit.launch.py`
- Create: `src/ur5e_gripper_moveit_config/test/test_robot2_robot3_moveit_config.py`
- Modify: `src/ur5e_gripper_moveit_config/CMakeLists.txt`
- Modify: `src/ur5e_gripper_moveit_config/package.xml`
- Create: `src/production_line_moveit/src/robot3_moveit_smoke.cpp`
- Create: `src/production_line_moveit/CMakeLists.txt`
- Create: `src/production_line_moveit/package.xml`

---

### Task 1: 配置契约测试

**Produces:** 可验证联合 URDF、SRDF 和 YAML 文件结构的 pytest。

- [ ] 在 CMakeLists.txt 中加入 `ament_cmake_pytest` 和测试注册。
- [ ] 在 package.xml 中加入 `<test_depend>ament_cmake_pytest</test_depend>`。
- [ ] 创建测试，要求六个联合 MoveIt 文件存在。
- [ ] 测试展开后的 URDF 不包含 `gazebo_ros2_control`。
- [ ] 测试 SRDF 必须包含 `left_ur_manipulator`、`right_ur_manipulator`、`dual_arm`、`left_gripper`、`right_gripper`。
- [ ] 测试控制器 YAML 必须包含四个 `/robot2/...` 和 `/robot3/...` 控制器路径。
- [ ] 运行 `colcon test --packages-select ur5e_gripper_moveit_config`，预期首先因文件不存在而失败。
- [ ] Commit: `test: add joint MoveIt configuration contracts`。

### Task 2: 联合规划 URDF

**Consumes:** warehouse_layout.yaml 中计算得到的 Robot2、Robot3 世界位姿。
**Produces:** 名为 `robot2_robot3_moveit` 的双机械臂 robot_description。

- [ ] 新建联合 Xacro，根链接为 `world`。
- [ ] 包含 single_ur5e_gripper.urdf.xacro 和 stand.xacro。
- [ ] 定义 robot2_x、robot2_y、robot2_yaw、robot3_x、robot3_y、robot3_yaw 六个参数。
- [ ] 实例化 `left_` 与 `right_` 两套 UR5e + Robotiq。
- [ ] Robot2 使用 robot2_stand，Robot3 使用 robot3_stand。
- [ ] 以 `sim_gazebo:=false` 展开模型。
- [ ] 运行 xacro 并用 `check_urdf` 验证，预期成功且无 Gazebo 控制插件。
- [ ] Commit: `feat: add robot2 robot3 planning model`。

### Task 3: SRDF、运动学和规划参数

**Produces:** 五个规划组、两个 KDL 求解器、三个 OMPL 规划组和四个执行控制器映射。

- [ ] SRDF 调用 UR 宏两次，生成左右机械臂规划组。
- [ ] SRDF 调用 Robotiq 宏两次，生成左右夹爪组。
- [ ] 新增由左右机械臂子组组成的 `dual_arm`。
- [ ] 注册 left_ee 和 right_ee 两个末端执行器。
- [ ] kinematics.yaml 只为左右机械臂组配置 KDL。
- [ ] OMPL 默认使用 RRTConnect，planning_time 为 5.0 秒。
- [ ] 控制器配置精确映射四个已验证动作接口。
- [ ] 运行 pytest，预期所有静态契约测试通过。
- [ ] Commit: `feat: add joint MoveIt semantic and planning config`。

### Task 4: 联合 move_group 启动文件

**Consumes:** 联合 URDF、SRDF、kinematics、OMPL、控制器 YAML 和 warehouse_layout.yaml。
**Produces:** 只启动根命名空间 `/move_group` 的 launch 文件。

- [ ] 复制现有 local_to_world 坐标换算公式。
- [ ] 从 production_line_bringup 读取装配区 origin。
- [ ] 按现有规则计算 Robot2 局部 +0.78 m 和 Robot3 局部 -0.78 m 的安装位姿。
- [ ] 使用 Command 展开联合 Xacro，并传入六个世界位姿参数。
- [ ] 加载 robot_description_semantic、kinematics、OMPL 和控制器映射。
- [ ] 设置 use_sim_time=true、moveit_manage_controllers=false。
- [ ] 只创建 moveit_ros_move_group/move_group 节点。
- [ ] package.xml 增加 moveit_ros_move_group、ur_moveit_config 和 production_line_bringup 运行依赖。
- [ ] 运行 `ros2 launch ... --show-args`，预期无 Python 或参数错误。
- [ ] Commit: `feat: launch joint MoveIt for robot2 and robot3`。

### Task 5: Robot3 MoveIt 冒烟测试节点

**Produces:** 支持 plan_only 和 execute 参数的 Robot3 安全测试程序。

- [ ] 创建 production_line_moveit ament_cmake 包。
- [ ] 使用 MoveGroupInterface 连接 `right_ur_manipulator`。
- [ ] 等待当前关节状态，缺失时退出并打印错误。
- [ ] 将 right_wrist_3_joint 从当前位置增加 0.05 rad。
- [ ] 设置速度和加速度缩放为 0.10。
- [ ] 默认只规划，参数 execute=true 时才执行。
- [ ] 规划轨迹不得包含任何 left_ 前缀关节。
- [ ] 构建两个包并运行 plan_only，预期规划成功但机械臂不运动。
- [ ] Commit: `test: add robot3 MoveIt smoke test`。

### Task 6: 同一 Gazebo 会话运行验收

- [ ] 确认 Robot2、Robot3 四个控制器均为 active。
- [ ] 启动 robot2_robot3_moveit.launch.py，不重启 Gazebo。
- [ ] 确认 `/move_group` 存在且五个规划组加载成功。
- [ ] 运行 Robot3 plan_only，预期规划成功。
- [ ] 运行 execute=true，预期只有 right_wrist_3_joint 小范围运动。
- [ ] 向 `/robot3/right_gripper_controller/gripper_cmd` 发送一次开启和关闭目标。
- [ ] 确认 Robot2 所有关节保持不变。
- [ ] 确认 Gazebo 中 robot2_cell 和 robot3_cell 各只有一个。
- [ ] 运行 `colcon test-result --verbose`，预期零失败。
- [ ] Commit: `feat: validate joint MoveIt runtime`。
- [ ] Push 当前功能分支。
