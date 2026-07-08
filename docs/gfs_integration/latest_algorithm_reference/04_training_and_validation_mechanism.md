# GFS 训练与验证机制

## 1. 训练目标

当前训练目标是优化 GFS 策略参数，使其在闭环 CARLA/SUMO 仿真中生成更合适的 `b_tol`，进而通过 FSM 产生更合理的收缩、等待和解体策略。

训练对象不是轨迹规划器本身，也不是 FSM 规则结构本身。训练对象是 GFS 的规则后件输出和规则权重。

当前推荐训练规则集：

```text
weighted_10rule_v1
```

该规则集有 15 个 GA 参数：

- 5 个后件输出档位。
- 10 条规则权重。

## 2. 场景变量

当前 ODD 变量为：

```text
TTC trigger threshold: 2.0, 2.5, 3.0, 3.5, 4.0 s
main lane flow:        0, 600, 1200, 1800, 2400 veh/h/lane
platoon speed:         80, 90, 100 km/h
lane change time:      2.5 s
platoon length:        6 vehicles
```

注意：当前 TTC 不再包含 `4.5 s` 和 `5.0 s`。

默认单次仿真时长：

```text
sim_duration = 40.0 s
```

成本采集窗口：

```text
17.0 s to 35.0 s
```

## 3. ODD 抽样

当前完整离散 ODD 池大小为：

```text
5 TTC * 5 flow * 3 speed = 75 combinations
```

训练时不要求全部全因子一次性跑完。代码支持拉丁超立方式离散抽样：

```text
--sample-count
--seed-count
--lhs-seed
```

`sample_count` 表示先抽多少个 ODD 组合，`seed_count` 表示每个 ODD 组合扩展多少个随机种子。因此真实 case 数量为：

```text
case_count = sample_count * seed_count
```

当 `sample_count = 0` 时，使用完整 ODD 池。

## 4. train/test split

当前支持：

```text
--odd-split train
--odd-split test
--odd-split all
```

当使用 `train` 或 `test` 时，代码先将 75 个离散 ODD 组合按 `train_fraction` 划分为不重叠训练池和测试池。默认：

```text
train_fraction = 0.7
```

训练池会保护一些中心轴组合，确保 TTC、flow 和 speed 的基础趋势在训练中出现。测试池用于验证未见过 ODD 组合上的泛化能力。

## 5. 随机性来源

当前随机性主要来自四层：

1. ODD 抽样的 `lhs_seed`。
2. 每个 ODD 的 `seed`。
3. SUMO 内部随机种子。
4. 非零流量下路由文件中背景车的随机出发位置。

`platoon_split_town06_cosim.py` 会把 case 中的 `seed` 写入 SUMO 配置，使相同 case 在不同策略之间共享同一随机数条件。

流量为 0 时，使用：

```text
Town06_split_zero_flow.rou.xml
```

该文件只保留静止障碍车，不生成背景 HDV 流。

流量非 0 时，使用：

```text
Town06_split_nonzero_flow.rou.xml
```

该文件保留多车道背景流，并按 case 的 flow 覆盖流率。

对于 `flow_0_l2`，当前会在基础 `departPos = 20 m` 附近加入确定性扰动：

```text
departPos = 20 m +/- 10 m
```

扰动由 `case_id`、`sample_id`、`current_idx` 和 `seed` 共同生成。因此同一个 case 对所有策略一致，不同 case 之间有位置随机性。

## 6. 所有策略共享随机数

在 batch episode 训练和验证中，每个 task 会携带同一组 case 信息：

- `case_id`
- `sample_id`
- `seed`
- `flow`
- `ttc_threshold`
- `speed_kmh`
- `lane_change_time`

不同 GFS 个体或不同策略对照只改变策略参数，不改变场景 seed 和 ODD 组合。这样 GA 排名和策略对照不会被随机交通差异污染。

## 7. 训练阶段

默认训练计划包含七个阶段：

1. `baseline`

   使用默认 gene 对训练 case 做基线评估。

2. `single_scene_warmup`

   在中心场景上预热，使 GA 先学会基本阈值方向。

3. `ttc_curriculum`

   固定 flow 和 speed，改变 TTC，学习风险紧迫度趋势。

4. `flow_curriculum`

   固定 TTC 和 speed，改变 flow，学习邻道受阻趋势。

5. `speed_curriculum`

   固定 TTC 和 flow，改变车队速度，学习速度对制动需求和换道时域的影响。

6. `mixed_all_scenarios`

   在 LHS 抽样训练集上混合训练，降低单轴过拟合。

7. `final_validation`

   用最终 gene 回放训练集，记录最终闭环成本。

## 8. 同代共同场景

当前 GA 训练已经采用“同代共同场景”机制。

在每一个 GA generation 内，调度器先抽取一组 `selected_cases`。同一代的所有个体都在这组共同场景上评估。下一代可以重新抽场景，但同一代内部不会让不同个体面对不同场景。

这保证了 GA 排名更公平。否则某个个体可能因为碰巧抽到更容易的场景而排名靠前。

## 9. batch episodes

真实 CARLA/SUMO 训练建议使用：

```text
--batch-episodes
```

这样同一代内的多个个体和多个场景会被打包为 batch request，由 `scripts/gfs/batch_episode_runner.py` 顺序执行并记录结果。

每个 case 的关键输出包括：

- `trajectory.csv`
- `case_results.csv`
- `generation_summary.csv`
- `run_manifest.json`
- `final_gfs_params.json`
- `final_gfs_policy.json`

## 10. 小规模 weighted_10rule 验证命令

先检查计划：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode emit-plan `
  --rule-set-id weighted_10rule_v1 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train
```

再跑 dry-run：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode train `
  --dry-run `
  --rule-set-id weighted_10rule_v1 `
  --run-id w10_15param_dryrun_001 `
  --population-size 4 `
  --elite-count 1 `
  --max-generations 1 `
  --sample-count 4 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation
```

最后跑小规模真实训练：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode train `
  --rule-set-id weighted_10rule_v1 `
  --run-id w10_15param_small_train_nolccost_001 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation `
  --batch-episodes
```

这里的 `nolccost` 表示当前默认训练已经去掉换道固定成本 `0.15`。

## 11. 训练通过标准

小规模训练后至少检查：

- `run_manifest.json` 中 `rule_set_id = weighted_10rule_v1`。
- `parameter_schema = 5_outputs_10_rule_weights`。
- `final_gfs_params.json` 中有 5 个输出档位和 10 个规则权重。
- `case_results.csv` 中没有系统性 `runner_failed`。
- `final_validation` 平均成本低于或接近 `baseline`。
- `F_safe` 不因训练后策略下降。
- 后件输出保持单调。
- 规则权重没有大量贴边。

## 12. 后训练验证

训练完成后应使用固定策略进行验证，而不是边训练边评估。

推荐步骤：

1. 使用 `post_training_validation.py` 在 test split 上验证未见过 ODD 组合。
2. 固定 FSM 和轨迹规划，遍历 `b_tol` 网格，得到每个测试场景的安全可行最低机动成本。
3. 比较 GFS 输出对应成本和网格最优成本，计算 regret。
4. 对 Case 5 做动态 GFS/FSM 定点验证。
5. 生成轨迹可视化视频，检查状态切换、换道方向、换道时间和实际加速度。

后训练验证重点不是证明 GFS 输出会变化，而是证明它在固定策略测试中接近或优于 `b_tol` 网格参照。

## 13. Case 5 定点验证参数

当前常用 Case 5 参数为：

```text
flow = 1200 veh/h/lane
TTC = 3.5 s
speed = 80 km/h
seed = 8105
initial b_tol override = 3.0
lane_change_time = 2.5 s
```

该 case 常用于检查动态机制中应急减速、等待、换道、GFS 冻结和恢复普通跟驰的行为是否合理。
