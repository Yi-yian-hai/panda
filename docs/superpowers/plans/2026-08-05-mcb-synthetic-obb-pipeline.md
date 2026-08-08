# MCB 合成 OBB 数据链实施计划

日期：2026-08-05

## Phase 0：调查和基线

- [x] 确认 `pwd`、`realpath`、Git 根目录和现有工作树。
- [x] 检查 vision 包、V2 节点、配置、launch、生产 MCB SDF、固定相机和 `.gitignore`。
- [x] 确认 Detect/cube checkpoint、OBB 权重、ROS/Gazebo/Ultralytics/GPU和磁盘状态。
- [x] 运行现有语法检查、60项纯 Python 测试和 `git diff --check`。
- [x] 记录当前主机缺少 ROS/Gazebo/colcon，在线与构建命令留待 Humble 容器执行。

## Phase 1：纯 Python 几何和 OBB 标签

- [x] 新建失败测试 `test_mcb_synthetic_model_geometry.py`，覆盖SDF中心/尺寸、八角点、最低Z和防穿透放置。
- [x] 新建失败测试 `test_mcb_synthetic_sampling.py`，覆盖seed复现和稳定split。
- [x] 新建失败测试 `test_mcb_synthetic_projection.py`，覆盖CameraModel、world-to-camera、0/45/90度、roll/pitch、后方/越界/非有限、凸包、OBB排序和角度。
- [x] 新建失败测试 `test_mcb_synthetic_labels.py`，覆盖九字段、范围、非退化、自交和非法值。
- [x] 确认上述测试因模块缺失或行为缺失而失败。
- [x] 实现 `types.py`、`model_geometry.py`、`sampling.py`、`projection.py`、`labels.py`。
- [x] 运行Phase 1测试及全部 `test_mcb_*.py`。
- [x] 运行 `git diff --check` 并记录Phase 1结果。

## Phase 2：单张 Gazebo RGB-D 真值采集

- [x] 先写mock失败测试，覆盖同步新帧门限、原始Depth字节落盘和安全实体清理。
- [ ] 增加ROS服务、TF、CameraInfo缺失的节点级mock失败测试；当前主机无ROS消息包，尚未执行。
- [x] 创建 `dg_mcb_2p_dataset_static/model.config` 与 `model.sdf`，复制生产外观和局部坐标并仅改为独立静态模型名。
- [x] 实现 `gazebo_client.py` 的数据集实体白名单和安全生命周期核心；灯光ROS服务适配尚未进入实现。
- [x] 实现 `capture.py` 的 ApproximateTimeSynchronizer适配、场景更新时间和丢帧门限。
- [x] 实现 `dataset_writer.py` 的单样本原子写入、metadata、label、depth、preview和manifest。
- [ ] 实现 `generator_node.py --num-samples 1` 流程与真值发布。
- [x] 运行mock单元测试、全部测试和 `git diff --check`。
- [ ] 在 ROS/Gazebo 环境执行1张在线验收；若环境不可用，明确标记未执行且不声称通过。

## Phase 3：批量随机化数据生成

- [ ] 先写失败测试，覆盖随机参数复现、白名单清理、20样本ID、resume、不完整样本和拒绝记录。
- [ ] 实现 `randomization.py` 的灯光/遮挡参数和可见率证据质量。
- [ ] 完成 `dataset_writer.py` resume、隔离损坏样本、稳定split和拒绝日志。
- [ ] 完成generator重试、磁盘估计、200张保护、异常/信号finally清理。
- [ ] 新增 `mcb_synthetic_dataset.yaml` 和 `mcb_synthetic_dataset.launch.py`，关键参数可覆盖。
- [ ] 运行mock/纯Python测试、全部测试和 `git diff --check`。
- [ ] 在 ROS/Gazebo 环境执行20张验收；无环境时标记未执行。

## Phase 4：审计和预览

- [ ] 先写失败测试 `test_mcb_obb_dataset_audit.py`，覆盖正确数据集通过、坏标签失败和配对/比例/重复检查。
- [ ] 实现 `audit_cli.py` 的完整性、schema、几何、分布统计和退出码。
- [ ] 实现 `preview_cli.py` 的有限数量OBB、轴、姿态、距离和可见率覆盖图。
- [ ] 生成并验证 `dataset_summary.json`。
- [ ] 运行全部测试和 `git diff --check`。

## Phase 5：YOLO-OBB 训练与验证

- [ ] 先写失败测试，覆盖权重不存在、非OBB、类别非mcb、角度180度等价和长短边交换指标。
- [ ] 实现 `train_cli.py` 参数、依赖守卫、OBB模型守卫、显式 `--install-best` 和不覆盖Detect权重。
- [ ] 实现 `validate_cli.py` 的Ultralytics验证、自定义IoU/中心/边长/角度/类别/漏检/误检指标及输出文件。
- [ ] 新增 `mcb_obb_training.yaml`。
- [ ] 运行无Ultralytics路径的安全失败测试、全部测试和 `git diff --check`。
- [ ] 仅在存在本地OBB基础权重与Ultralytics时执行20张1 epoch smoke；否则报告具体缺失条件。

## Phase 6：OBB 接入现有 V2

- [ ] 先增加回归失败测试：Detect方向无效、OBB方向有效、Humble `center.position`、空exclusion。
- [ ] 检查并最小修改 detection backend/node 的task与类别守卫，不改变七字段 legacy接口。
- [ ] 保持Detect theta=0、orientation false和 `ORIENTATION_INVALID` 安全拒绝。
- [ ] 新增 `mcb_obb_online_evaluation.launch.py` 并复用 `mcb_vision_pipeline_v2.launch.py` 参数。
- [ ] 运行全部测试和 `git diff --check`。
- [ ] 仅在OBB权重、ROS和相机在线时执行V2接入验收。

## Phase 7：三维估计与Gazebo真值对比

- [ ] 先写失败测试 `test_mcb_synthetic_truth_evaluator.py`，覆盖中心、距离、长宽高、world yaw、法向误差及CSV字段。
- [ ] 实现 `truth_evaluator_node.py` 的sample_id配对、真值订阅、V2快照和CSV追加。
- [ ] 确保二维OBB角与三维world yaw指标分离，物体roll/pitch与grasp tilt字段分离。
- [ ] 运行全部测试和 `git diff --check`。
- [ ] 仅在完整在线链路存在时报告实际误差，否则提供精确容器验证命令。

## 打包、文档和最终验证

- [ ] 修改 `setup.py`，保留 `mcb_vision`、`mcb_3d_grasp` 并安装六个新console scripts、配置和launch。
- [ ] 修改 `package.xml` 的运行依赖声明，不自动安装依赖。
- [ ] 精确修改 `.gitignore`：`datasets/`、`runs/mcb_obb/`、`src/vision/models/mcb_obb_best.pt`。
- [ ] 更新 README，记录接口、格式、安全边界、离线与在线命令。
- [ ] 对全部新模块和launch运行 `py_compile`，解析两个YAML。
- [ ] 运行全部 `test_mcb_*.py -v`，测试数量不低于100且原60项不回退。
- [ ] 在ROS环境构建 `vision conveyor_belt_sim` 并确认console scripts；本机不可用时给出未执行证据和容器命令。
- [ ] 运行最终 `git diff --check` 和完整 `git status --short`。
- [ ] 确认没有commit、push、机械臂/夹爪控制或 `outfeed_photoeye` 修改。
