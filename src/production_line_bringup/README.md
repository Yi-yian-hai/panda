# Robot3 固定俯视 RGB-D 相机第一版

本版本在 Gazebo Classic 中生成独立静态实体
`dg_robot3_overhead_rgbd_camera`。相机不属于任何机械臂，不修改机器人
Xacro、MoveIt 模型或控制器，也不启动 YOLO 或发送运动命令。

## 集中参数与视野

相机外参由 `robot3_overhead_rgbd_camera.launch.py` 的 LaunchArgument 管理：

| 参数 | 默认值 |
| --- | ---: |
| `camera_x` | `-1.1105` m |
| `camera_y` | `-0.6100` m |
| `camera_z` | `1.80` m |
| `camera_roll` | `0.0` rad |
| `camera_pitch` | `1.5707963267948966` rad |
| `camera_yaw` | `-1.5707963267948966` rad |
| `entity_name` | `dg_robot3_overhead_rgbd_camera` |
| `camera_namespace` | `/robot3_vision` |

相机内参集中在模型 `model.sdf` 中：1280 x 960、水平 FOV 1.20 rad、
15 Hz、近裁剪面 0.05 m、远裁剪面 4.0 m。RGB 与深度来自同一个 depth
sensor，使用相同位姿、分辨率和 FOV。

以工作面 `z=0.74 m` 计算，相机到工作面的垂直距离为 1.06 m，理论视野约为：

- world X：1.450 m，约 `[-1.836, -0.385] m`；
- world Y：1.088 m，约 `[-1.154, -0.066] m`；
- 理论焦距约 935.5 px，36 mm 和 70 mm 目标分别约为 31.8 px 和 61.8 px。

这些是针孔模型计算值，不等同于 Gazebo 实际画面验收。实际环境仍须使用
`rqt_image_view` 检查抓取区、装配桌、遮挡和图像方向；若不满足，先单独调整
`camera_z`，再单独调整 SDF 中的 `horizontal_fov`，最后微调 X/Y。

## 话题与 TF

标准 `libgazebo_ros_camera.so` 插件发布：

- `/robot3_vision/color/image_raw`：RGB 图像；
- `/robot3_vision/color/camera_info`：RGB 内参；
- `/robot3_vision/depth/image_raw`：深度图像；
- `/robot3_vision/depth/camera_info`：深度内参。

启动文件发布唯一静态 TF 链：

```text
world
└── robot3_vision_camera_link
    └── robot3_vision_camera_optical_frame
```

插件只给消息设置 `robot3_vision_camera_optical_frame`，不重复发布上述 TF。
optical frame 遵循 ROS 约定：X 向右、Y 向下、Z 向前。默认姿态下图像右侧
大致对应 world -X，图像下方大致对应 world +Y，光轴指向 world -Z。

## 启动和覆盖参数

Gazebo 已启动时可单独生成相机：

```bash
ros2 launch production_line_bringup robot3_overhead_rgbd_camera.launch.py \
  camera_x:=-1.1105 camera_y:=-0.6100 camera_z:=1.80
```

完整生产线只 Include 相机启动文件一次，且同样支持上述八个参数：

```bash
ros2 launch production_line_bringup \
  split_three_ur5e_transfer_conveyor.launch.py \
  scene:=open gui:=true verbose:=false \
  camera_z:=1.80 camera_namespace:=/robot3_vision
```

`spawn_entity.py` 从安装后的 `conveyor_belt_sim` share 目录解析模型路径，
不依赖当前终端目录。

## 与现有视觉节点衔接

图像链稳定后可独立启动现有节点：

```bash
ros2 launch vision mcb_vision_v1.launch.py \
  image_topic:=/robot3_vision/color/image_raw \
  target_class_name:=cube \
  device:=cpu
```

当前 `best.pt` 是普通 Detect 权重且类别只有 `cube`，不是 MCB 专用模型，
也不是 OBB 模型。因此本版本不能声称完成 MCB 或方向识别；
`orientation_valid=0.0` 才是正确行为。场景中没有 cube 时，
`/vision/mcb/valid=false` 属于预期结果。相机和视觉节点都不控制机械臂。

## ROI 与后续接口

后续使用两个归一化图像 ROI，格式统一为
`[u_min, v_min, u_max, v_max]`，每个值范围为 `[0, 1]`：

- `pickup_roi`：Robot3 传送带工件检测；
- `assembly_roi`：中央共享装配桌状态检测。

第一版不设置虚构像素边界，也不发布三维结果。保留的后续接口为：

- `/vision/coarse/target_pose`：固定俯视相机粗定位；
- `/vision/fine/pose_correction`：可选末端相机精定位修正。

升级路线：

1. 固定 RGB-D 相机发布 RGB、Depth 和 CameraInfo；
2. 训练 MCB 专用 YOLO-OBB，输出中心和 yaw；
3. RGB 检测中心结合对齐深度，转换到 camera 坐标；
4. 通过固定 TF 转换到 world 坐标；
5. 建立 `pickup_roi` 和 `assembly_roi`；
6. 目标锁定后由独立控制模块执行预抓取、下降、抓取和抬升；
7. 若固定相机精度或遮挡不足，再增加仅输出 `delta_x`、`delta_y`、
   `delta_yaw`、`confidence` 的末端相机。

最终关系为：

```text
final_grasp_pose = coarse_target_pose + fine_pose_correction
```

上述三维定位和控制动作均不在第一版中实现。
