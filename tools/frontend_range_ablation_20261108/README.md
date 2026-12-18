# 50米观测参与范围：单目标扫描对照

**当前状态：实验已完成并审查，按用户要求本参数支线暂告一段落。下方操作流程作为历史复现说明保留，不是待执行任务，不复用原目录重跑。** 保存完整，干预前历史分叉，不能评价50m效果；[完成结果与阶段结束说明](../frontend_range_result_review_20261108/README.md)。

本次新增参数`observation/max_range_m`，单位米：0关闭，正数为**去畸变并体素降采样后的LiDAR原点欧氏距离上限**。小于等于上限的点仍需通过原匹配/平面/残差检查，不是自动接受；大于上限的点不进入观测方程。

它不改变原始扫描时间、IMU关联、去畸变、体素、近邻搜索门限、平面容差、噪声或迭代预算；原近邻搜索仍执行，保存地图插入所需的邻域。全部点云和地图插入算法保留，因此不是全流程远点删除，也不保证地图更小/运行更快。目标位姿变更会间接改变地图坐标和后续估计。

## 首轮为何只在一帧生效

为保持目标帧前历史相同，实验额外使用`experiment/range_target_begin_ns`时间选择器：0表示全程（本轮未用），非0只在该扫描起始double时间重建值±1000ns内激活。它是实验作用域，不是第二个估计阈值。

本次冻结值：50m；目标原扫描begin_ns=`1737471680460931328`，参考诊断scan_id=1543，帧末约为bag+154.438s。后续扫描恢复原观测范围。50m是探索值，不是室内最优配置。第一轮回答“这帧远点是否显著影响修正与未收敛”，不能代表全程限距收益。

风险/限制：可能损失真实远处端面的轴向约束；近处错误对应仍可能保留；更新变小不等于更准确；点云仍可能显示50m外点，这是预期。范围只限制源观测点，不限制目标地图点与传感器的距离。若要做全程体素前限距，将另建试验，不能直接改变本轮冻结配置。

## 已准备的位置

- 新程序：`/home/lw/slam-research/frontend_diagnostics/range-20261108-001/source/scripts/fastlio_mapping_diag`。
- 新实验：`/home/lw/slam-research/results/diagnosis/corridor01-observation-range50-target-20261108-001`。
- 参考：已完成的`corridor01-frontend-diagnosis-20261108-001`，只读挂载为`/reference`。
- 原基线与原诊断程序均不覆盖。新程序构建、参数与日志合成测试、历史不一致检出测试已完成；正式算法/回放留给用户。

后处理先检查前置记录状态/观测和目标扫描先验、时间、去畸变body点是否与参考一致，再验证reason=7的实际点均>50m、所有>50m候选均被标记。若历史不一致，报告`HISTORY_OR_INPUT_MISMATCH_DO_NOT_ATTRIBUTE_EFFECT`，不能硬作因果结论。

## 0. 旧实验收尾

若旧master/RViz仍在运行，先在旧终端Ctrl+C关闭。旧实验已完成，可手动停止旧容器，保留文件：

```bash
docker stop corridor01-frontend-diagnosis-20261108-001-container
```

如果它已经停止，不需重复操作。不要批量停止其他容器，不删除结果。

## 所有新终端先设置

在WSL Ubuntu-24.04执行，每个新终端先粘贴：

```bash
RUN=/home/lw/slam-research/results/diagnosis/corridor01-observation-range50-target-20261108-001
```

实验已准备好，不再执行build/prepare，不手改YAML绕过冻结检查。

## 1. 终端1：容器与master

```bash
bash "$RUN/run.sh" start
bash "$RUN/run.sh" master
```

start核验冻结程序/配置后创建独立容器；master保持运行。若提示有其他工作空间容器，先检查其用途，不批量关闭。启动错误保留现场，不删once标记重跑。

## 2. 终端2：时间与轨迹记录

```bash
bash "$RUN/run.sh" init
bash "$RUN/run.sh" record-odom
```

init应返回true；未播放时等待仿真时间正常。

## 3. 终端3：点云记录

```bash
bash "$RUN/run.sh" record-cloud
```

记录完整世界/body点云；超出50m的点仍发布、仍保存，便于检验同源输入与后续地图影响。

## 4. 终端4：启动新算法

```bash
bash "$RUN/run.sh" algorithm
```

这里只启动新的范围对照版，不启动SC-PGO。等待数据输入。

## 5. 终端5：RViz

```bash
bash "$RUN/run.sh" rviz
```

## 6. 终端6：核验后手动播放

```bash
bash "$RUN/run.sh" ready
```

应PASS；真实检查范围参数50、目标扫描时间、其他参数、程序路径和记录器。通过后：

```bash
bash "$RUN/run.sh" play
```

初始暂停，**按一次空格**开始，从头完整播放约404秒。不能从154s冷启动。前后完整运行用于核对历史和干预后传播；实际限距只有目标扫描。不要中途调参数，保留警告或跳变。

## 7. 终端7：尾部检查与收尾

播放器到末尾但仍保持keep-alive时：

```bash
bash "$RUN/run.sh" end-status
```

应BASELINE_TAIL_REACHED。检查沿用旧基线真实末输出，原基线距原始最后扫描末尾约0.101s；不是要求不存在的最后一帧更新。必要时：

```bash
bash "$RUN/run.sh" status
```

按此顺序关闭：

1. 终端4 Ctrl+C一次，等算法结束/PCD保存；保持播放器时钟运行。
2. 终端2、终端3分别Ctrl+C，等录包关闭。
3. 终端5 Ctrl+C关闭RViz。
4. 最后终端6 Ctrl+C关闭播放器。
5. 终端1 master与容器暂留用于离线处理。

本轮没有顺带修改之前的退出机制，仍可能出现15s后SIGTERM；若发生保留日志，后续按实际文件完整性审查，不据此直接删除重跑或默认无影响。不手工改名`.active`。

## 8. 离线处理

在终端7依次执行：

```bash
bash "$RUN/run.sh" convert
bash "$RUN/run.sh" analyze
```

analyze依次完成通用诊断与本轮范围因果对照：检查前置历史、目标去畸变点、范围mask，比较匹配/谱/逐次修正，并生成全程/局部和同尺度地图预览。

重要输出：

- `derived/range-comparison/report.json`：可比性、实际排除点数、原/新修正与逐次步长、末次位置收敛限值、后续轨迹改变量；小改动不自动标精度提升。
- `derived/range-comparison/target-comparison.png`：目标附近净修正、匹配数、最后步长。
- `derived/diagnosis/`：全程/窗口统计和地图/轨迹并排预览。
- `diagnostics/correspondences.csv`：reason=7为范围排除，其余reason含义沿用原诊断。
- `PCD/scans.pcd`：完整累计地图，不是50m截断图。

成功完成后反馈“已跑完”即可。若报错，提供步骤及末尾信息，不删除派生目录强行重跑。

Windows可打开：

```text
\\wsl.localhost\Ubuntu-24.04\home\lw\slam-research\results\diagnosis\corridor01-observation-range50-target-20261108-001
```

## 9. 停止环境

离线处理后，终端1 Ctrl+C停止master，再在终端7执行：

```bash
bash "$RUN/run.sh" stop
```

保留容器和结果。当前实验不会自动切换成全程限距，也不将50m作为最终配置。
