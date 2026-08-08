# Robot3固定俯视RGB-D相机第一版设计

## 目标与边界

在现有ROS 2 Humble与Gazebo Classic三机械臂生产场景中增加一个独立静态实体
`dg_robot3_overhead_rgbd_camera`。相机同时覆盖Robot3传送带抓取区和中央共享装配
桌，并发布配准的RGB、Depth和CameraInfo。

相机不属于任何机械臂，不修改机械臂Xacro、MoveIt模型、控制器、工作站、传送带
或机器人世界位姿。本版不控制机械臂、不执行抓取、不实现三维检测或MCB方向识别。

## 调查结论与插件选择

当前可访问镜像没有ROS 2或Gazebo安装，无法在本环境列出或加载动态库。ROS 2版
`gazebo_ros_pkgs`官方源码和depth camera测试世界确认，标准
`libgazebo_ros_camera.so`可附着到`type="depth"`传感器，并从同一个传感器发布
彩色图、彩色CameraInfo、32FC1深度图、深度CameraInfo和点云。该源码只给消息
填写`frame_id`，没有创建TF广播器。

采用单个depth传感器而不是两个独立传感器，保证RGB和Depth使用相同渲染位姿、
分辨率、FOV和时间基准。旧`librealsense_gazebo_plugin.so`不在当前ament索引中，
且本轮明确禁止修复或依赖，因此完全不引用它。

## 模型结构

模型位于：

```text
src/conveyor_belt_sim/models/dg_robot3_overhead_rgbd_camera/
├── model.config
└── model.sdf
```

SDF包含一个静态model、一个`robot3_vision_camera_link`和一个`type="depth"`
传感器。相机壳体是小型盒体加镜头圆柱，仅有visual，不设置高空复杂collision，
不创建支架。传感器相对link位姿为零，因此Gazebo实体位姿就是camera_link位姿。

传感器默认参数：1280×960、15 Hz、HFOV 1.20 rad、near 0.05 m、far 4.0 m。
插件`camera_name`为`color`，消息frame为
`robot3_vision_camera_optical_frame`。生成实体时通过`-robot_namespace`设置可覆盖
namespace；SDF remap把默认`color/depth/*`改成`depth/*`。

## 位姿、图像方向与视野

默认世界位姿：

```text
x=-1.1105, y=-0.6100, z=1.80
roll=0, pitch=+pi/2, yaw=-pi/2
```

Gazebo camera沿link +X观察。该camera_link姿态使光轴指向world -Z。标准
camera_link到optical frame旋转为`roll=-pi/2, pitch=0, yaw=-pi/2`，最终图像
右方向约为world -X、图像下方向约为world +Y，符合ROS optical frame的
X向右、Y向下、Z向前约定。

工作面高度0.74 m，工作距离1.06 m。由宽高比得到VFOV约0.94815 rad，理论工作
面覆盖为world X约1.45037 m、world Y约1.08778 m，超过0.8 m和0.9 m要求。
理论边界约为X `[-1.8357,-0.3853]`、Y `[-1.1539,-0.0661]`。36×70 mm物体
在工作面理论约32×62像素。以上仅为几何预测，实际画面方向、遮挡与识别尺寸必须
通过Gazebo运行图像确认。

## ROS话题与TF

默认namespace为`/robot3_vision`，输出：

```text
/robot3_vision/color/image_raw
/robot3_vision/color/camera_info
/robot3_vision/depth/image_raw
/robot3_vision/depth/camera_info
```

点云可能由插件发布，但不是本版验收接口。

TF仅由launch中的两个`static_transform_publisher`发布：

```text
world
└── robot3_vision_camera_link
    └── robot3_vision_camera_optical_frame
```

第一段TF使用与spawn完全相同的八个可覆盖位姿参数中的六个位姿值；第二段使用
固定ROS optical旋转。Gazebo插件只设置消息frame，不广播同名TF，因此没有重复
发布者。

## 启动集成与唯一性

独立launch只负责解析已安装模型路径、生成一次实体和发布两段静态TF。它不启动
Gazebo、机器人或YOLO，支持覆盖`camera_x/y/z`、`camera_roll/pitch/yaw`、
`entity_name`和`camera_namespace`。

完整生产线launch声明同名参数并只include该相机launch一次。主launch不直接创建
相机spawn node。唯一标记为`DG_ROBOT3_OVERHEAD_RGBD_CAMERA_20260804`。
相机spawn会等待Gazebo factory服务，因此可与世界include一起启动而不改变三台
机器人原有串行控制器流程。

## ROI与升级接口

第一版只在README中定义归一化ROI接口，不写死像素：`pickup_roi`用于传送带工件
检测，`assembly_roi`用于装配桌状态检测，未来格式为`[u_min,v_min,u_max,v_max]`，
各值位于`[0,1]`。

保留输出名称：固定相机粗定位`/vision/coarse/target_pose`，未来末端相机修正
`/vision/fine/pose_correction`。两者本版均不发布。

升级顺序为：RGB-D发布→MCB专用YOLO-OBB→检测中心结合对齐深度→固定TF转world
→启用两个ROI→Robot3规划与笛卡尔抓取→必要时增加只输出
`delta_x/delta_y/delta_yaw/confidence`的末端相机。最终位姿关系为：

```text
final_grasp_pose = coarse_target_pose + fine_pose_correction
```

## 验证策略

先用纯Python测试解析真实SDF，验证静态模型、插件、传感器、四个话题映射、frame、
分辨率/FOV/频率以及几何视野阈值。随后执行py_compile、环境实际支持的SDF检查、
相机include唯一性、两个包colcon构建和安装产物检查。

只有ROS、Gazebo、相机插件和GUI可用时才启动完整场景，检查实体、话题、频率、
CameraInfo、TF和图像画面。没有真实运行证据时，不能声称视野、频率、深度或YOLO
订阅已经成功。
