# MCB V3 Matrix80 可靠性验证设计

## 1. 基线

- 分支：`feature/mcb-v3-mixed-dataset-generator`
- Task 10 提交：`d62c302`
- 固定计划：`trial_800`
- 固定根种子：`20260805`
- 已验收基线：Matrix16，16/16，`valid=true`

Matrix80 使用独立数据集目录，不修改、不覆盖已验收的 Matrix16。

## 2. 目标

构建一个确定性、可复现、精确分层的 80 张可靠性验证集，用来证明生成流程能够：

1. 无需手工补单张地连续生成非小规模数据；
2. 每张写入后立即验证语义和文件完整性；
3. 在相机、Gazebo 或生成节点失败时真实退出；
4. 重启后从已有有效样本继续，不重复、不清空；
5. 输出配额审计、联系表和可靠性统计；
6. 只有最终审计通过后才写完成标记。

## 3. 精确配额

总数：80。

- 数据划分：train 64、val 8、test 8
- 正样本：60
  - upright 42
  - sideways 15
  - inverted 3
- 困难负样本：20
  - empty_scene 8
  - industrial_clutter 6
  - similar_object 4
    - geometry 2
    - industrial_model 2
  - extreme_occlusion 2

分层分配如下：

| split | upright | sideways | inverted | empty | clutter | similar geometry | similar industrial | extreme | 合计 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| train | 34 | 12 | 2 | 7 | 5 | 2 | 1 | 1 | 64 |
| val | 4 | 1 | 1 | 1 | 0 | 0 | 1 | 0 | 8 |
| test | 4 | 2 | 0 | 0 | 1 | 0 | 0 | 1 | 8 |

## 4. 样本选择规则

选择源固定为：

```text
build_trial_plans(20260805)
```

选择器必须：

1. 按 split、样本类型、姿态/负样本类型、相似物来源建立精确桶；
2. 按 `sample_index` 升序扫描；
3. 每个桶取满足上表配额的前 N 个样本；
4. 检查索引和 sample_id 均唯一；
5. 最终按 `sample_index` 升序写入 `mcb_synthetic_matrix80.yaml`；
6. 运行时只读取已经固化的 YAML，不重新随机选择。

## 5. 运行方式

采用 8 批 × 10 张。每张仍独立提交和验证。

运行器必须：

- 使用无界面 Gazebo；
- 检查 `/spawn_entity`、`/delete_entity`、`/get_entity_state`、`/set_entity_state`；
- 要求 CameraInfo、RGB、Depth 三路真实出帧；
- 直接执行 `mcb_synthetic_generate`；
- 每张完成后检查 manifest、语义、图片、标签、深度、元数据和预览图；
- 已存在且完整的样本自动跳过；
- 已存在但不合格的样本立即停止；
- 失败时记录批次、索引、sample_id 和原因；
- 重新运行同一命令时从第一个缺失样本继续；
- 最终检查器通过后才写 `matrix80_finished_at.txt`。

Task 11 暂不实现操作系统级 `gzserver` 自动拉起。若 Gazebo 异常，重新启动无界面生产线后，再运行同一个 Matrix80 命令即可自动续跑，禁止手工补单张或修改 manifest。

## 6. 新增文件

- `src/vision/config/mcb_synthetic_matrix80.yaml`
- `src/vision/scripts/run_mcb_v3_matrix80.sh`
- `src/vision/scripts/check_mcb_v3_matrix80.py`
- 相应选择器、运行器和检查器测试
- `docs/superpowers/plans/2026-08-06-mcb-v3-matrix80.md`
- `docs/superpowers/verification/2026-08-06-mcb-v3-matrix80.md`

生成的数据集不提交到 Git。

## 7. 可靠性统计

必须记录：

- 总运行时间；
- 已生成和断点跳过的样本数；
- 每张尝试次数；
- 拒绝总数及按原因分组；
- 单张最大尝试次数；
- 各类别平均尝试次数；
- 极端遮挡尝试统计；
- 相机门禁失败次数；
- Gazebo 服务失败次数；
- 生成节点非零退出次数；
- 运行器重启次数；
- 是否发生手工样本处理。

手工删除、复制、改名、单独生成指定索引或编辑 manifest 均视为手工样本处理，Task 11 验收时不允许发生。

## 8. 测试要求

实现前先写失败测试，覆盖：

- 80 张确定性选择与全部精确配额；
- sample_id 和索引唯一；
- 配额桶不足时拒绝；
- 相机真实帧门禁；
- 直接生成节点执行；
- 有效样本跳过；
- 无效已提交样本停止；
- 生成节点非零退出停止；
- 表面成功但文件缺失时停止；
- 失败状态写入；
- 断点续跑不产生重复记录；
- 最终检查器通过后才写完成标记；
- Matrix80 检查器对数量、语义、配额、标签、文件及极端遮挡字段的验证。

全部现有 `test_mcb_synthetic*.py` 必须继续通过，`vision` 必须构建成功。

## 9. 验收标准

数据验收必须同时满足：

- manifest、images、labels、depth、metadata、previews 均为 80；
- sample_id 集合精确匹配；
- 重复记录 0；
- 不完整样本 0；
- 语义错误 0；
- 配额错误 0；
- 正负标签错误 0；
- 极端遮挡阈值错误 0；
- `matrix80_check.json` 中 `valid=true`；
- 联系表人工审核通过。

可靠性验收必须同时满足：

- 全部样本由 Matrix80 运行器生成；
- 无手工样本处理；
- 中断后能够自动续跑且不重复；
- 所有真实失败都返回非零；
- 未出现假完成标记；
- 最终可靠性报告已生成并审核；
- 全部测试、构建和静态检查通过。

Task 11 不预设强行的拒绝率阈值。实际统计用于决定 Task 12 的重试次数、批大小和看门狗策略。

## 10. 非目标

本阶段不进行：

- 模型训练或评估；
- 完整 800 张生成；
- 后续 2000 张扩充；
- 放宽遮挡或标注质量阈值；
- 自动删除不合格已提交样本；
- 完整系统级 Gazebo 自动重启守护。

## 11. 完成边界

设计文档确认后，先编写详细实现计划。实现计划审核通过前，不创建 Matrix80 生产代码，不启动 Gazebo，也不生成 80 张数据。
