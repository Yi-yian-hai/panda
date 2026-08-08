This package is used for object detection and segmentation

# Dependences

First, create a conda env for yolov5 (we recommend python 3.10), e.g.
```bash
conda create -n yolo python=3.10
conda activate yolo
```
Then, in the folder of yolov5, install the requirements:
```bash
# in yolov5 path, e.g. src/vision/vision/yolov5
pip install -r requirements.txt
```

In order to use both python modules in ROS2 and those in conda env, you should change the conda env path mannully in the file `src/vision/vision/obj_seg.py`, `src/vision/vision/obj_detect.py`, etc. 
```python
# you should change the path here according to your conda env
sys.path.append(str(Path.home()) + '/miniforge3/envs/yolo/lib/python3.10/site-packages')
```

# Train the network

Go to the path of yolov5

```bash
# make sure you have activated the conda env. 
# otherwise:
conda activate yolo
```

Then train the model.

```shell
python segment/train.py --img 960 --batch 8 --epochs 300 --data gazebo_seg.yaml --weights yolov5s-seg.pt --cache
```

the datasets and weights will be downloaded automatically. 

* datasets in `vision/datasets`
* weights in `yolov5/yolov5s-seg.pt`

Remember to copy the training result (weights) from `yolov5/runs/exp*/weights/best.pt` to `yolov5`

## MCB视觉识别第一版

第一版只处理原始RGB图像，发布MCB二维检测结果和调试图像。它不订阅深度，
不计算camera/world坐标，不发布TF或三维Pose，也不连接MoveIt、机械臂或夹爪。

### 当前模型

`vision/yolov11/models/best.pt` 已检查为普通Ultralytics Detect模型，不是OBB或
Segment模型。模型实际类别映射是 `{0: "cube"}`；因此默认
`target_class_name` 是 `cube`，仅用于基础节点/接口验证。它不是MCB专用类别，
可能误检红色光电传感器，不能据此声称检测或测量到MCB。

普通Detect水平框不能提供可靠的真实工件方向。本权重运行时固定输出：

```text
angle_rad = 0.0
orientation_valid = 0.0
```

调试图像同时显示 `NO ORIENTATION`。不得根据水平框宽高推测工件旋转角。
以后换成OBB权重时只需覆盖 `model_path`；节点和输出数组协议无需更改。

### 启动

`image_topic` 默认留空，避免猜测不存在的相机话题。启动前先确认原始RGB
`sensor_msgs/msg/Image` 话题，然后执行：

```bash
ros2 launch vision mcb_vision_v1.launch.py \
  image_topic:=<实际RGB话题>
```

所有关键参数均可覆盖，例如：

```bash
ros2 launch vision mcb_vision_v1.launch.py \
  image_topic:=<实际RGB话题> \
  model_path:=<权重绝对路径> \
  target_class_name:=<模型实际类别名> \
  confidence_threshold:=0.50 \
  device:=cpu \
  stability_window:=1
```

当 `model_path` 为空时，节点通过ament索引自动解析安装后的
`share/vision/models/best.pt`，不依赖当前终端目录。

所需运行依赖包括ROS 2 Humble、`rclpy`、`sensor_msgs`、`std_msgs`、
`ament_index_python`、`cv_bridge`、OpenCV和Ultralytics。若目标ROS环境缺少依赖，
可由环境管理员评估后执行：

```bash
sudo apt install ros-humble-cv-bridge python3-opencv
python3 -m pip install ultralytics
```

本项目节点不会自动执行上述安装命令。

### 参数

- `model_path`：权重路径；空值自动使用包share目录中的权重。
- `image_topic`：原始RGB图像话题；必须设置。
- `target_class_name`：精确匹配的模型类别名，当前默认 `cube`。
- `confidence_threshold`：置信度阈值，默认0.50。
- `device`：Ultralytics推理设备，默认 `cpu`。
- `annotated_image_topic`：调试图话题。
- `target_topic`：二维目标数组话题。
- `valid_topic`：当前帧目标有效标志话题。
- `stability_window`：有效检测稳定窗口，默认1帧。
- `publish_annotated_image`：是否发布调试图像。

多目标时只保留类别精确匹配且达到阈值的结果，并选择置信度最高者。当前帧
没有匹配目标时立即清空稳定窗口并发布 `valid=false`，不会沿用上一帧坐标。

### 输出话题

`/vision/mcb/valid` 使用 `std_msgs/msg/Bool`。`true` 表示当前RGB帧存在有效
目标，`false` 表示当前帧没有目标或处理失败。

`/vision/mcb/target_2d` 使用 `std_msgs/msg/Float32MultiArray`。仅在当前目标
有效时发布，数组始终严格包含七个字段：

```text
data[0] = center_u_px
data[1] = center_v_px
data[2] = long_side_px
data[3] = short_side_px
data[4] = angle_rad
data[5] = confidence
data[6] = orientation_valid
```

`orientation_valid=1.0` 仅表示角度可靠地来自OBB四角点；Detect和Segment均为
`0.0`。消费节点必须先同时检查 `/vision/mcb/valid` 和
`data[6]`，再决定是否使用二维坐标或角度。

`/vision/mcb/annotated_image` 使用 `sensor_msgs/msg/Image`，保留输入图像header，
显示类别、置信度、中心、普通框或OBB框、长短轴、弧度角及方向有效状态。

### 后续深度与TF接入点

后续版本可在 `mcb_vision_node.py` 的当前二维目标选择结果之后接入：

- 深度输入参数 `depth_topic`
- 相机内参参数 `camera_info_topic`
- 坐标系参数 `camera_frame`、`world_frame`
- 三维输出 `/vision/mcb/target_pose`，类型
  `geometry_msgs/msg/PoseStamped`
- 下游规划结果 `pregrasp_pose`、`grasp_pose`、`lift_pose`

夹爪最终偏航角关系应显式实现为：

```text
gripper_yaw = object_yaw + camera_to_world_yaw + gripper_axis_offset
```

第一版没有声明这些输入，也不会发布假的深度、三维坐标或world坐标。

## MCB三维测量与几何抓取候选第一版

`mcb_vision_pipeline_v2.launch.py` 组合现有二维节点和新的
`mcb_3d_grasp_node`，不会重复启动相机，也不包含 MoveIt、机械臂控制、夹爪
action、Gazebo attach/lock 或任何执行逻辑：

```bash
ros2 launch vision mcb_vision_pipeline_v2.launch.py \
  target_class_name:=cube device:=cpu
```

当前 `best.pt` 只是类别为 `cube` 的 Detect 权重，并非 MCB 专用或 OBB 权重。
Detect 的 `orientation_valid=false` 会使完整三维测量和抓取候选安全失效；即使
它框出 `outfeed_photoeye`，软件也不能把该结果宣称为 MCB。可通过归一化
`pickup_roi` 和 `static_exclusion_regions` 做软件过滤，但不得移动、删除、改名或
改写光电停车逻辑。未来换 MCB-OBB 权重只需覆盖：

```bash
model_path:=/absolute/path/to/mcb_obb.pt target_class_name:=mcb
```

三维信息的职责边界是：YOLO/OBB 提供类别、二维区域和（仅 OBB 时有效的）二维
轴角；RGB-D 提供距离和可见表面点；CameraInfo 提供反投影内参；TF 将 optical
camera 点变换到 `world`；点云几何提供可见表面 OBB、中心、长宽高、主轴、yaw、
法向和接触点。这不是完整 CAD 重建，也看不到物体底部或遮挡结构。

### 同步与安全失效

安装 `vision_msgs` 和 `message_filters` 时，二维节点额外发布
`/vision/mcb/detection_2d` (`Detection2DArray`)，复制原 RGB header；三维节点用
`ApproximateTimeSynchronizer` 同步它和深度。OBB 的 `bbox.center.theta` 是真实
轴角，Detect 固定为 0。类别和置信度放在 `results[0].hypothesis`。
同一 stamped Detection2D 的标准 `id` 字段写入 `orientation_valid` 或
`orientation_invalid`，避免严格路径与无时间戳 Bool 发生跨帧竞态。Gazebo 组合
launch 默认 `use_sim_time=true`，硬件运行时可覆盖为 false。

若 `vision_msgs` 不可用，二维节点仍发布原七字段 `target_2d`，三维节点仅能按
本机接收时间做 `max_detection_age_sec` 检查。该模式没有 RGB header，因而不是
严格同步，日志会明确警告。检测/深度过期、CameraInfo 缺失或不对齐、TF 查询
失败、不支持的深度编码、点数不足、方向无效等情况都会立即发布
`measurement_valid=false`、`grasp_feasible=false` 和明确 `grasp_reason`；不会沿用
上一帧三维坐标，也不会发布假的推荐 Pose。

### 输出字段

测量输出：

- `/vision/mcb/pose_3d`：可见 OBB 中心，`world` frame；yaw 是长轴方向。
- `/vision/mcb/size_3d`：`x=length_m, y=width_m, z=height_m`，且 length≥width。
- `/vision/mcb/distance`：目标可见点到 camera optical origin 的稳健距离。
- `/vision/mcb/measurement_quality` 固定七字段：

```text
data[0] = point_count
data[1] = valid_depth_ratio
data[2] = depth_std_m
data[3] = measurement_score
data[4] = dimension_valid
data[5] = orientation_valid
data[6] = normal_valid
```

`/vision/mcb/grasp_candidates` 的 Pose 顺序与
`/vision/mcb/grasp_candidate_metrics` 的行顺序严格一致；metrics 每行六字段并按行
展开：

```text
score, recommended_width_m, tilt_rad,
closing_axis_code (x=1, y=2), clearance_score, feasible
```

为避免标准 `PoseArray` 丢失候选细节，还按同一候选顺序发布：

- `/vision/mcb/grasp_candidate_pregrasp_poses`：每候选一个 pregrasp Pose；
- `/vision/mcb/grasp_candidate_clearance_poses`：按 approach clearance 距离生成；
- `/vision/mcb/grasp_candidate_retreat_poses`：按 retreat distance 生成；
- `/vision/mcb/grasp_candidate_contact_points`：每候选连续两个 Pose，先左后右；
- `/vision/mcb/grasp_candidate_vectors`：每候选六个值，依次为 approach xyz、retreat xyz；
- `/vision/mcb/grasp_candidate_contact_widths`：预计实际接触宽度；
- `/vision/mcb/grasp_candidate_types` 与 `grasp_candidate_reasons`：按行与候选对齐。

候选内部还保留 `grasp_type`、pregrasp/grasp Pose、接近/退回向量、左右预计接触
点、预计接触宽度、建议开口和拒绝原因。标准消息限制下，推荐项另行发布完整的
type、Pose、pregrasp Pose 和 width。这里的 candidate 是
`geometric_grasp_candidate`，不是经 MoveIt 验证的 `collision_free_grasp`。

### Pose 与可抓规则

竖直候选的接近向量为 world -Z。选择短边闭合时，候选 Pose 的配置局部闭合轴
（按当前 Robotiq URDF 默认为局部 X）与物体短轴对齐；选择长边时与长轴对齐；再应用
`gripper_axis_offset_rad`。预抓点按 `pregrasp = grasp - approach * distance`
计算并检查其与 grasp 都高于工作平面。

`gripper_axis_offset_rad` 明确定义为命令 Pose 局部轴到实际物理闭合轴的标定补偿：
命令局部轴应用该偏移，但预计接触点仍位于测得的物体闭合轴两侧；正确标定后物理
闭合轴与接触轴一致。默认 0 表示当前未测得额外工具偏移。
第一版尚未标定“非零轴偏移 + 倾斜”组合的完整工具几何，因此这种组合会以
`ANGLED_AXIS_OFFSET_UNCALIBRATED` 明确拒绝；偏移为 0 时仍生成 20°/35° 候选。

倾斜候选从 world -Z 出发，保持物理闭合/接触轴不变并绕该轴旋转正/负 20° 和
35°；因此倾斜的水平接近分量与闭合轴正交，候选从两个非接触侧接近，同时保持
负 Z 分量和表面法向约束。这样可避免刚体 Pose 中“接近轴与闭合轴不正交”的
几何矛盾。放大后的局部深度区域用于第一版
接近走廊点云检查；它不是 MoveIt 全场景碰撞检查。评分综合检测置信度、测量质量、
开口余量、遮挡/有效深度、局部走廊、倾角和短边偏好；局部空间评分可以使倾斜
候选超过竖直候选，并非硬编码永远选竖直。

短边所需开口是 `width + 2*safety_margin`，长边是
`length + 2*safety_margin`。两者分别检查最大/最小开口、点数、检测置信度、测量
质量、ROI、TF、深度、方向、表面法向、接触高度、遮挡和接近空间。默认
`max_opening_m=0.085` 来自仓库 Robotiq 2F-85 型号的标称开口；本地 URDF 只直接
声明主关节 0～0.8 rad，没有米制最大开口或指垫有效长度标量，因此 YAML 对
0.030 m 指垫值和 tool/夹持中心偏移明确标为需后续实机/厂商数据复核。

### RViz Marker 图例

- 橙色球：三维中心；青色/黄色箭头：长轴/短轴；蓝色箭头：表面法向。
- 半透明绿色盒：可见表面 OBB，不会加入 Gazebo 或 MoveIt 碰撞场景。
- 蓝色箭头：普通可行候选接近；绿色：推荐候选；红色及文字：几何不可行原因。
- 小球：左右预计接触点；推荐 Pose 以 RGB 三轴突出显示。

## MCB Gazebo 合成 YOLO-OBB 数据链

合成链只操作独立静态模型实体 `dg_mcb_dataset_target` 和前缀
`dg_mcb_dataset_occluder_`。清理白名单明确拒绝 `outfeed_photoeye`、
`dg_mcb_outfeed_test` 和机器人cell；它不调用机械臂、夹爪、MoveIt、attach或lock。
生产模型 `dg_mcb_2p` 保持不变。

单张或有限批量生成：

```bash
ros2 launch vision mcb_synthetic_dataset.launch.py \
  num_samples:=1 start_index:=0 random_seed:=20260805 \
  dataset_root:=datasets/mcb_obb_synth_v1
```

生成器使用ROS仿真时钟标记场景变化，以ApproximateTimeSynchronizer同步RGB与
Depth，丢弃场景变化后的前三组新帧。每个样本原子提交RGB PNG、原始dtype的
Depth NPY、YOLO-OBB九字段TXT、metadata JSON、preview PNG，最后才追加manifest。
resume以manifest为提交真值，不覆盖已提交样本，并将未提交的残缺文件隔离到
`rejected/incomplete/`。单次无额外确认最多200张。

标签字段固定为：

```text
class_id x1 y1 x2 y2 x3 y3 x4 y4
```

`class_id=0`代表`mcb`，四角归一化到0～1且按稳定顺时针顺序排列。标签来自Gazebo
真实6D Pose下三维包围盒八角点投影的最小面积矩形；二维角不是完整6D姿态。

离线审计和有限预览：

```bash
ros2 run vision mcb_dataset_audit --dataset-root datasets/mcb_obb_synth_v1
ros2 run vision mcb_dataset_preview \
  --dataset-root datasets/mcb_obb_synth_v1 --count 20 \
  --output-dir /tmp/mcb_obb_preview
```

审计检查manifest、文件配对、九字段标签、范围/面积/自交、RGB/Depth尺寸、JSON
有限值、真值尺寸及数据分布，并写`dataset_summary.json`。preview只生成`--count`
指定数量，绘制OBB、中心、长短轴、yaw、roll/pitch、距离和可见率状态。

训练和验证入口不会联网下载权重：

```bash
ros2 run vision mcb_obb_train \
  --data datasets/mcb_obb_synth_v1/data.yaml \
  --model /absolute/path/to/local/yolo11n-obb.pt \
  --epochs 1 --imgsz 640 --device cpu --name smoke_20

ros2 run vision mcb_obb_validate \
  --data datasets/mcb_obb_synth_v1/data.yaml \
  --model runs/mcb_obb/smoke_20/weights/best.pt
```

基础权重缺失时训练以`LOCAL_OBB_BASE_WEIGHT_REQUIRED`退出。只有显式
`--install-best`且权重`task=obb`、类别含`mcb`时，才可复制到独立的
`src/vision/models/mcb_obb_best.pt`；现有Detect/cube `best.pt`永不覆盖。验证工具把
二维OBB角误差按180度等价计算，并与后续三维world yaw误差保持为不同指标。
