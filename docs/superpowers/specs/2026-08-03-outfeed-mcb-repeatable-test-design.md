# Robot3 出料传送带 MCB 可重复运输测试设计

## 目标

在不重新启动 Gazebo 和三台机械臂的情况下，反复完成：

1. 在 Robot3 出料传送带生成动态断路器；
2. 启动出料传送带；
3. 光电传感器检测断路器；
4. 自动停止传送带；
5. 发布 Robot3 抓取就绪状态。

本阶段只验证运输、检测和停靠，不执行 MoveIt 抓取。

## 测试工件

- Gazebo 模型：`dg_mcb_2p`
- 测试实体名：`dg_mcb_outfeed_test`
- 状态：动态模型
- 质量：0.22 kg
- 碰撞体：简化盒状碰撞体

## 初始生成姿态

世界坐标：

- x：-1.1106
- y：-1.2000
- z：0.7480
- roll：0
- pitch：0
- yaw：-0.000184

断路器采用直立运输姿态。

## 自动停车复位服务

在 `production_line_control` 的 `outfeed_auto_stop_node` 中新增：

- 服务名：`/production_line/reset_outfeed_auto_stop`
- 服务类型：`std_srvs/srv/Trigger`

服务调用后：

- `triggered_ = false`
- `detected_frames_ = 0`
- 发布 `/production_line/robot3_pick_ready = false`
- 返回复位成功

复位不得重启节点，不得重新启动 Gazebo。

## 独立测试脚本

新增：

`production_line_bringup/scripts/spawn_outfeed_mcb_test.sh`

脚本执行顺序：

1. 检查 `/spawn_entity` 服务；
2. 检查出料传送带控制服务；
3. 检查自动停车复位服务；
4. 将出料传送带功率设为 0；
5. 删除旧的 `dg_mcb_outfeed_test`；
6. 调用自动停车复位服务；
7. 生成新的动态断路器；
8. 等待模型稳定落到皮带；
9. 将出料传送带功率设为 15.0；
10. 等待 `robot3_pick_ready=true`；
11. 超时或任一步骤失败时返回非零退出代码。

脚本安装到：

`lib/production_line_bringup/spawn_outfeed_mcb_test.sh`

## 主启动文件

第一阶段不修改主启动文件，不自动生成测试断路器。

电气展示台自动恢复功能保持不变。

## 验收标准

在同一个 Gazebo 会话中连续运行测试脚本两次，两次均满足：

- 断路器成功生成；
- 断路器没有穿透、飞出或明显倾倒；
- 断路器沿传送带局部正 Y 方向运动；
- 光电传感器连续检测三帧；
- 出料传送带自动停止；
- `robot3_pick_ready` 从 false 变为 true；
- 测试脚本退出代码为 0。

## 暂不包含

- Robot3 MoveIt 运动规划；
- 夹爪闭合和 Gazebo 抓取；
- PlanningScene 工件同步；
- DIN 导轨装配；
- 主启动文件自动投料。
