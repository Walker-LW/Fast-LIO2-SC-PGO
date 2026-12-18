# Corridor01 前端只记录诊断：手动实验流程

本工具准备独立FAST-LIO2诊断程序。正式算法启动、数据回放、记录及关闭均由用户手动执行。先做Corridor01 blind=1；Corridor02等待第一组诊断验收后再准备。

## 本次固定位置

- 原工作空间：`/home/lw/slam-research/fast_lio_ws`，运行时只读。
- 诊断源码/程序：`/home/lw/slam-research/frontend_diagnostics/20261108-001/source`。
- 实验：`/home/lw/slam-research/results/diagnosis/corridor01-frontend-diagnosis-20261108-001`。
- 容器名：`corridor01-frontend-diagnosis-20261108-001-container`。

配置复制自已完成的Corridor01 blind=1实际运行参数，包括在线PCD、发布、滤波及预处理。诊断源码只增加取数，不修改求解器/匹配门限。原前端没有覆盖，SC-PGO不启动。全程统计、152–157s详细对应；时间原点为第一个进入诊断的扫描，可能与bag起点/旧日志原点相差一帧，保留绝对时间作关联。CSV整数时间由前端double重建，精确原始整数header需由原包对照，不宣称纳秒原样保存。

## 启动前

本轮由助手执行构建、解析几何与日志/分析合成验证、准备和实际launch静态展开；没有启动ROS master、算法或正式播放器。准备完成后不再次执行build/prepare，不删除失败标记换目录重跑。

所有命令在 **WSL Ubuntu-24.04终端** 执行。每个终端先粘贴：

```bash
RUN=/home/lw/slam-research/results/diagnosis/corridor01-frontend-diagnosis-20261108-001
```

## 终端1：容器与master

```bash
bash "$RUN/run.sh" start
bash "$RUN/run.sh" master
```

start核对冻结文件/程序并创建容器，master提供同容器ROS服务；保持终端运行。若提示其他工作空间容器正在运行，先查看其用途并反馈，不批量停止历史实验。首次启动的文件检查/挂载失败时保留输出，不删除once标记。

## 终端2：设置时间并记录位姿

```bash
bash "$RUN/run.sh" init
bash "$RUN/run.sh" record-odom
```

init应返回true。记录Odometry、TF、path、clock；未回放时等待仿真时钟正常。

## 终端3：记录点云

```bash
bash "$RUN/run.sh" record-cloud
```

记录世界和机体系点云，按1GiB分卷。机体系用于保留可复查输入；发布图不是精度真值。保留在线PCD和录包两种已有输出口径，不额外再做多份降采样全图。

## 终端4：启动诊断算法

```bash
bash "$RUN/run.sh" algorithm
```

此步骤才真正启动诊断版。暂时没有数据时等待输入。若出现启动报错/进程退出，停止后续步骤并保留日志。诊断文件路径为`$RUN/diagnostics`。

## 终端5：RViz

```bash
bash "$RUN/run.sh" rviz
```

与既有基线一样开启显示。未播放前空白正常；这轮无需增加独立高频监测器。

## 终端6：核验后手动播放

```bash
bash "$RUN/run.sh" ready
```

应显示PASS。它检查真实诊断程序路径、实际参数、订阅/发布及记录器，不要求播放前已有TF。失败可以修正后重查，但不要绕过ready。

```bash
bash "$RUN/run.sh" play
```

播放器**初始暂停**，按一次空格开始。1倍速，从头完整播放Avia LiDAR/IMU，约404秒。保持终端运行，到尾部后keep-alive继续提供clock；不会循环重播。不要在154s才冷启动、也不要边播放边改参数。

播放后确认两记录终端开始写包，算法/地图在更新。零匹配警告或局部跳动正是本轮观察对象；记录时间，继续完整处理。进程崩溃、持续录包丢数据或资源不足时保留现场并反馈，不把失败结果覆盖。

## 终端7：检查尾部到达

播放器到末尾后保持运行，在新终端执行：

```bash
bash "$RUN/run.sh" end-status
```

显示BASELINE_TAIL_REACHED表示到达旧基线最后输出时刻，**不是精度验收或所有原始扫描均更新的证明**。已实查旧基线末位姿时间1737471929.860127687，距原始最后扫描末尾约0.100641s；检查按这个实际可复现的输出尾部判断，避免等待原基线也未输出的末帧。若还没到尾部，短暂等候后重查；不无限等待。不需等待旧后端那样的ICP收敛。

需要查看负载时可用：

```bash
bash "$RUN/run.sh" status
```

## 收尾顺序

1. **终端4按Ctrl+C一次**，先停止算法；此时终端6播放器继续运行，保留clock。等算法退出并完成PCD写盘。
2. **终端2、终端3分别Ctrl+C**，等待录包关闭；`raw`中不应留`.active`。
3. **终端5 Ctrl+C**关闭RViz。
4. **最后终端6 Ctrl+C**关闭播放器。
5. 保持终端1 master和容器，执行下面离线处理。

若算法无法退出、升级SIGTERM或录包无法关闭，反馈日志；不要手工重命名`.active`、直接清空目录或重复运行algorithm/play。

## 离线转换与诊断分析

在终端7逐条执行，上一条成功再下一条：

```bash
bash "$RUN/run.sh" convert
bash "$RUN/run.sh" analyze
```

convert完整导出录制轨迹。analyze核查计数闭合、零匹配、时间对应、法向单位、位置输出关联、尾部覆盖；计算方向谱/Schur补敏感性、弱方向更新投影，与已有基线同时间轨迹比较，并生成并排地图/轨迹预览。分析拒绝覆盖已生成目录；若失败保留错误及派生文件，由助手诊断恢复，不先删掉重跑。

当前analyze成功只表明日志结构检查完成；报告固定保留“输出差异需审阅”状态。程序不会自动把低特征值标为已确认退化，也不输出ATE或精度改善率。

在线PCD在`$RUN/PCD/scans.pcd`。如确实需要由录包再导出完整PCD，可另执行一次：

```bash
bash "$RUN/run.sh" export-pcd
```

该步不是诊断必需，会新增一份完整地图。

## 结果位置与下一次反馈

`$RUN/derived/diagnosis/`：

- `report.json`：完整性、基线差异、异常更新候选及解释边界。
- `frame-metrics.csv`、`schur-sensitivity.csv`：逐帧指标及数值秩敏感性。
- `full-timeline.png`、`focus-timeline.png`：全程和异常窗口。
- `local-correspondences.png`：窗口内大修正扫描的点、法向与弱方向；完整三维支持点在`diagnostics/correspondences.csv`。
- `map-before-after.png`、`trajectory-before-after.png`：共同时间和相同显示规则的前后预览，没有额外对齐。

Windows可打开：

```text
\\wsl.localhost\Ubuntu-24.04\home\lw\slam-research\results\diagnosis\corridor01-frontend-diagnosis-20261108-001
```

完成后反馈“已跑完”即可，助手读取这些文件继续分析；如中途失败，说明哪一步并贴该步末尾错误。无需复制大点云到D盘。

离线处理结束后，终端1 Ctrl+C停止master，再在终端7执行：

```bash
bash "$RUN/run.sh" stop
```

保留容器和全部结果，不执行删除。

## 字段语义

`frames.csv`每扫描一行：处理状态、数量、调用数、更新耗时、预测/返回的p/q/v和世界系位置协方差。`observations.csv`每回调一行：重搜标志、互斥拒绝数、候选/接受残差分位数、实际R、入口位姿、位姿六列Gram上三角和梯度。reason=1近邻不足、2近邻平方距离>5m²、3缓存拒绝、4平面失败、5残差拒绝、6接受。`converge`进入值仅表示此次是否重搜，不是最终收敛标签。

详细对应当前保存窗口内所有回调，以保留重搜/复用变化；只对窗口导出完整支持点。Schur弱方向用于模型几何诊断，多个近重复特征值时须解释弱子空间。协方差是滤波器内部模型值，不是独立真实误差。
