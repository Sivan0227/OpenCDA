# GFS 参数优化训练计划书

## 1. 训练目标

训练目标是离线优化 GFS 的事件级阈值分配策略，使其在静止障碍物触发的 platoon split 场景中更稳定地给出
`d_adt^e in [1, 9]`。训练后的参数通过 `platoon_base.gfs_policy` 注入运行时，FSM 中原本使用固定
`accept_dece` 判断减速可行性的地方继续消费同一个动态阈值。

第一版训练不改变 GFS 的四个输入定义：

- `R_lon`: 最大纵向风险，使用全车队 required deceleration 归一化后的最大值。
- `H_risk`: 触发时刻全车队风险异质性。
- `C_space`: 车队内部可压缩空间。
- `G_cap`: 每辆车对左右目标车道分别做 0/1 可行性判断，再按车队位置指数权重聚合。

## 2. 第一版参数空间

为了先跑通完整自动训练闭环，第一版采用固定 3 隶属函数、连续 Sugeno 后件的编码。

- 每个输入变量使用 `Low / Medium / High` 三个固定三角隶属函数。
- 规则后件是连续值 `low_output / medium_output / high_output`，范围都在 `[0, 1]` 内。
- 第四个基因是 `eta`，控制 `G_cap` 中越靠前车辆权重越大的指数衰减速度。
- 染色体为 `[low_output, medium_output, high_output, eta]`。
- 解码后强制满足 `low_output <= medium_output <= high_output`。

默认边界：

- `low_output`: `[0.0, 0.4]`
- `medium_output`: `[0.25, 0.75]`
- `high_output`: `[0.6, 1.0]`
- `eta`: `[0.1, 2.0]`

## 3. 场景课程表

训练不是一个场景训完就永久固定，也不是一开始完全混合。默认采用 curriculum：

1. `baseline`: 用手写默认参数跑全 9 个场景，得到基线成本。
2. `single_scene_warmup`: 只在当前流量、`TTC=3.5s` 上热身，让 GA 先找到可用方向。
3. `ttc_curriculum`: 固定当前流量，混合 `TTC={2.5, 3.5, 4.5}`，让策略适应紧迫性变化。
4. `flow_curriculum`: 固定 `TTC=3.5s`，混合 `flow={10, current, 2000}`，让策略适应周围车流密度。
5. `mixed_all_scenarios`: 全 9 个场景混合训练，避免前面阶段过拟合。
6. `final_validation`: 用最终最优参数完整跑全 9 个场景，生成最终报告和曲线。

默认 9 个场景为 `3 flow x 3 TTC`：

- flow: `10`, 当前 YAML 流量，`2000`
- TTC: `2.5s`, `3.5s`, `4.5s`
- 静止障碍物，速度和 time gap 保持当前设定
- 单次仿真运行时长默认 `40s`

## 4. 自动化运行机制

入口脚本是 `scripts/gfs/train_gfs.py`。

典型 dry-run 冒烟：

```powershell
python scripts\gfs\train_gfs.py --mode train --dry-run --run-id smoke --population-size 4 --max-generations 1 --skip-generation-validation
```

正式训练：

```powershell
python scripts\gfs\train_gfs.py --mode train --run-id gfs_full_001
```

默认训练场景是 `platoon_split_town06_cosim`。如果临时要切回旧的
`data_gen_platoon_split_3lane_long_cosim`，需要显式传 `--scenario`。

断点续训：

```powershell
python scripts\gfs\train_gfs.py --mode train --run-id gfs_full_001 --resume
```

从指定阶段开始继续：

```powershell
python scripts\gfs\train_gfs.py --mode train --run-id gfs_full_001 --resume --stage ttc_curriculum
```

只重跑某一个阶段：

```powershell
python scripts\gfs\train_gfs.py --mode train --run-id gfs_full_001 --resume --stage ttc_curriculum --only-stage
```

脚本会自动：

- 写入 `data_collect_info.json`，包含当前 case、`gfs_params`、`output_tag` 和仿真时长。
- 对 `platoon_split_town06_cosim`，训练器会修改 `Town06_split.rou.xml` 中
  `flow_0_l2/flow_0_l3/flow_0_l4/flow_0_l5/flow_0_l6/flow_1` 的流量。
- 训练运行会强制 `sumo.gui=false`，并默认在每个 case 后清理残留的
  `sumo.exe/sumo-gui.exe`，避免 SUMO GUI 或 TraCI 端口卡住下一轮。
- 训练默认写入 `disable_visualization=true`，Town06 会关闭相机、LidarHUD、俯视图和车辆传感器可视化，避免自动训练被画面拖慢。
- 每个 case 启动前等待 `startup_buffer_sec`，结束后等待 `shutdown_buffer_sec`，给 CARLA/SUMO 清理和场景加载留缓冲。
- 失败 case 按 `retry_count` 重试，超过后将该 case 成本置为高惩罚。
- 每个个体、每个 case 生成唯一 `output_tag`，避免相同流量/TTC 场景覆盖历史结果。
- Town06 的训练成本读取 `evaluation_outputs/platoon_split_town06_cosim_<output_tag>/trajectory.csv`。
- Town06 数据采集窗口为 `17 <= count < 35`，训练模式会保证仿真至少跑满 `40s`。
- 将每次 GFS 参数、平均输出、平均阈值、成本项写入 CSV。
- 每代保存 checkpoint 和 best individual。
- 每个完整 stage 结束后写 `progress.json`，`--resume` 会从已完成 stage 的下一个 stage 继续。
- 如果只有 `checkpoint.json` 但没有 `progress.json`，说明可能中断在 stage 中途，`--resume` 会保守地重跑该 stage，并用 checkpoint best 作为种子。
- 训练结束生成 `final_gfs_policy.json`，可以直接复制到 YAML 的 `platoon_base.gfs_policy` 结构中。
- 同时生成 `final_gfs_params.json`，保留训练调度器使用的外层包装字段。

## 5. 记录与曲线

每个 run 默认输出到：

```text
data_outputs/gfs/training_runs/<run_id>/
```

关键文件：

- `case_results.csv`: 每个个体在每个 case 的结果，包含 GFS 输出、阈值、成本、规则参数、`eta`、raw JSON 路径。
- `generation_summary.csv`: 每代 best/mean cost、best/mean fitness、验证成本和平均 GFS 输出。
- `checkpoint.json`: 最近阶段与最近最优个体。
- `progress.json`: 最近一个已完整结束的 stage 以及全局 best，用于断点续训。
- `checkpoints/<stage>/best_individual.json`: 阶段级最优个体。
- `final_gfs_policy.json`: 最终可加载策略。
- `final_gfs_params.json`: 带 `gfs_policy/gfs_gap_eta` 外层字段的完整参数包。
- `plots/training_cost_curve.png`: 训练成本下降曲线。
- `plots/gfs_output_curve.png`: GFS 输出和阈值曲线。
- `plots/cost_components_curve.png`: 兼容列 `J_lon / J_wait / J_lat_comfort`
  的分项曲线，其中 `J_lon=J_B`、`J_lat_comfort=J_L`、`J_wait=0`。

## 6. 成本计算

当前训练目标采用两层避撞成本。

第一层先判断避撞是否安全成功。若 `F_safe=0`，则 `total_cost=M_fail`，该回合不作为最优机动参与比较。当前代码可直接检查 CSV 中已有的所需制动、前车/障碍物间距、碰撞标志以及换道状态下的横向加速度和横向 jerk；严格车辆包络和邻道预测包络需要后续继续补充日志字段。

第二层只在 `F_safe=1` 时比较机动代价：

- `J_B`: 纵向制动干预成本，包含制动强度和纵向 jerk 子项。
- `J_L`: 横向解体机动成本，包含一次换道固定成本以及实际换道状态下的横向加速度和横向 jerk。

为兼容既有 CSV 和绘图脚本，旧列名继续保留：

- `J_lon` 存储 `J_B`。
- `J_lat_comfort` 存储 `J_L`。
- `J_wait` 保留为 `0.0`，不再作为主成本项。

结果表可额外写出 `F_safe`、`J_B`、`J_L`、`J_man` 和 `safety_fail_reasons` 作为诊断字段。

## 7. 当前默认 GA 参数

- `population_size=40`
- `elite_count=2`
- `crossover_rate=0.8`
- `mutation_rate=0.1`
- `patience=8`
- `rng_seed=7`

这些参数可以通过 `scripts/gfs/train_gfs.py` 的 CLI 参数覆盖。
