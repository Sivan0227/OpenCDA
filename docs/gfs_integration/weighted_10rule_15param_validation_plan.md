# weighted_10rule_v1 15 参数方法训练与验证计划

更新日期：2026-07-08

## 1. 目标

本计划用于验证新的 `weighted_10rule_v1` 方法是否值得进入更大规模训练和论文实验。验证对象是 15 维 gene：

| 参数组 | 数量 | 含义 |
| --- | ---: | --- |
| `rule_outputs` | 5 | `low`、`medium_low`、`medium`、`medium_high`、`high` 五档 GFS 输出 |
| `rule_weights` | 10 | `R1` 到 `R10` 十条规则的可训练权重 |

验证目标不是一次性追求最终最优，而是回答四个问题：

1. 15 参数编码、解码、注入运行时是否稳定。
2. 小范围真实训练是否能产生安全且成本下降的策略。
3. 新策略相对 `legacy_5rule_v1` 和固定阈值策略是否有优势。
4. 学到的规则输出和规则权重是否可解释、不过度贴边、不过拟合训练样本。

## 2. 运行约束

- 使用当前分支和当前工作区代码，不切分支、不回滚已有改动。
- CARLA 0.9.12 需要提前打开；如果 CARLA 退出，再按用户指定方式只重启一次。
- 训练和验证不使用 `--disable-visualization`。
- 自动训练可以关闭 HUD、鸟瞰 overlay、CAV camera/lidar debug 显示；这不等同于关闭 CARLA 渲染。
- SUMO 静止问题已由用户修复，本计划按修复后的 co-sim 行为继续。
- 所有真实训练结果必须来自 CARLA/SUMO 真实仿真，`--dry-run` 只用于 CLI 和流程烟测。

## 3. 实验分层

### 3.1 CLI 和参数结构烟测

目的：确认新 15 参数规则集能被训练入口、调度器、参数 codec 和运行时识别。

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

然后跑 weighted dry-run：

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

通过标准：

- `run_manifest.json` 中 `rule_set_id=weighted_10rule_v1`。
- `parameter_schema=5_outputs_10_rule_weights`。
- `final_gfs_params.json` 能生成，且包含 5 个输出和 10 个权重。
- 无 4 维 legacy gene 混入。

### 3.2 小范围真实训练

目的：用有限代数判断 15 参数方法能否在真实闭环中稳定训练。

建议 run id：

```text
w10_15param_small_train_001
```

训练命令：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode train `
  --rule-set-id weighted_10rule_v1 `
  --run-id w10_15param_small_train_001 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation `
  --batch-episodes
```

默认训练阶段：

| 阶段 | 目的 |
| --- | --- |
| `baseline` | 用默认 weighted gene 建立初始成本 |
| `single_scene_warmup` | 单中心场景预热 |
| `ttc_curriculum` | 验证 TTC 轴敏感性 |
| `flow_curriculum` | 验证流量轴敏感性 |
| `speed_curriculum` | 验证速度轴敏感性 |
| `mixed_all_scenarios` | 混合训练，降低单轴过拟合 |
| `final_validation` | 用最终 gene 回放训练集 |

通过标准：

- `case_results.csv` 中不应出现系统性 `runner_failed`。
- `final_validation` 的平均成本低于 `baseline`。
- `F_safe` 不能因训练后策略下降。
- `final_gfs_params.json` 的 5 档输出保持合理顺序：`low <= medium_low <= medium <= medium_high <= high`。
- 规则权重不应大量贴上下界；若贴边，需要记录是哪几条规则。

### 3.3 legacy 对照训练

目的：判断 15 参数方法相对旧 5 规则方法是否真的提供增益，而不是训练噪声。

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode train `
  --rule-set-id legacy_5rule_v1 `
  --run-id legacy_5rule_control_001 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation `
  --batch-episodes
```

对照比较：

| 比较项 | 文件 |
| --- | --- |
| 训练阶段成本 | `generation_summary.csv` |
| case 级安全和成本 | `case_results.csv` |
| 最终参数 | `final_gfs_params.json` |
| 曲线图 | `plots/` |

通过标准：

- weighted 方法的 `final_validation` 平均成本不高于 legacy。
- weighted 方法在困难 case 上不牺牲安全性换成本。
- weighted 方法的输出/权重有可解释变化，而不是所有权重接近 1 且输出接近默认值。

### 3.4 独立 test split 验证

目的：检查小训结果是否只适配训练样本。

使用训练得到的参数做 test split 验证：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\post_training_validation.py `
  --experiment gfs_ablation `
  --training-run-dir data_outputs\gfs\training_runs\w10_15param_small_train_001 `
  --run-id w10_15param_postval_test_001 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split test `
  --no-auto-launch-carla
```

通过标准：

- test split 中 `gfs_feasible_count` 不低于固定阈值主力策略。
- `mean_gfs_cost` 不明显高于 `mean_global_fixed_best_cost`。
- `mean_relative_regret` 和 `median_relative_regret` 不应失控。
- 如果 test split 某些 case 失败，需要记录失败 case 的 `flow`、`ttc_threshold`、`speed_kmh`、`seed` 和 `safety_fail_reasons`。

### 3.5 Case 5 定点验证

目的：验证用户指定场景下，新 15 参数策略在动态机制中行为是否合理。

Case 5 参数：

| 字段 | 值 |
| --- | --- |
| `flow` | `1200` |
| `TTC` | `3.5 s` |
| `speed` | `80 km/h` |
| `seed` | `8105` |
| 初始 `b_tol` | `3.0` |
| 换道时间基准 | `2.5 s` |

建议使用动态验证 request 生成器，加载训练后的参数：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\build_dynamic_fsm_validation_request.py `
  --trained-params data_outputs\gfs\training_runs\w10_15param_small_train_001\final_gfs_params.json `
  --output-dir data_outputs\gfs\dynamic_fsm_validation\w10_case5_check_001 `
  --initial-gfs-threshold-overrides 3.0 `
  --lane-change-time 2.5
```

生成 request 后，只保留 `dynamic_fsm_05_f1200_t3p5_v80p0_s8105` 对应 task，再用 batch runner 执行：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\batch_episode_runner.py `
  --request-json data_outputs\gfs\dynamic_fsm_validation\w10_case5_check_001\dynamic_fsm_validation_request.json `
  --result-json data_outputs\gfs\dynamic_fsm_validation\w10_case5_check_001\dynamic_fsm_validation_result.json `
  --progress-json data_outputs\gfs\dynamic_fsm_validation\w10_case5_check_001\dynamic_fsm_validation_progress.json `
  --info-dir data_outputs\gfs\dynamic_fsm_validation\w10_case5_check_001\episode_info `
  --repo-root C:\Users\pc\code_project\OpenCDA `
  --scenario platoon_split_town06_cosim `
  --version 0.9.12
```

检查项：

- `trajectory.csv` 是否生成。
- `F_safe` 是否通过。
- 是否出现 collision、不可恢复 waiting、错误 full dissolution。
- `debug_gfs_threshold` 是否从初始覆盖值进入滚动更新。
- FSM 状态是否能在 `EMERGENCY_DECELERATING`、`WAITING`、`LANE_CHANGING`、`MAINTAINING` 等状态间合理转换。

## 4. 规则诊断

训练后需要单独分析 `final_gfs_params.json`：

| 诊断项 | 目的 |
| --- | --- |
| 五档输出顺序 | 判断 Sugeno 后件是否符合风险单调性 |
| 规则权重分布 | 判断是否存在权重大量贴边 |
| 与默认值偏移 | 判断训练是否真正利用了 15 维自由度 |
| case 级 GFS 输出 | 判断不同 ODD 下输出是否有区分度 |
| 规则贡献字段 | 判断高风险 case 是否由合理规则主导 |

推荐输出一份诊断表：

```text
data_outputs/gfs/diagnostics/w10_15param_small_train_001_rule_diagnostics.csv
```

建议字段：

| 字段 | 含义 |
| --- | --- |
| `case_id` | case 标识 |
| `flow` | 流量 |
| `ttc_threshold` | TTC 阈值 |
| `speed_kmh` | 速度 |
| `avg_gfs_output` | 平均 GFS 输出 |
| `avg_gfs_threshold` | 平均阈值 |
| `dominant_rule` | 主导规则 |
| `dominant_rule_weight` | 主导规则权重 |
| `safety_fail_reasons` | 安全失败原因 |
| `total_cost` | 总成本 |

## 5. 结论判定

### 5.1 可以进入扩大训练

满足以下条件时，进入更大样本训练：

- small train 和 test split 都无系统性 runner failure。
- weighted 方法安全性不低于 legacy。
- weighted 方法 `final_validation` 和 test split 成本优于或接近 legacy。
- 固定阈值消融中，adaptive GFS 的 regret 可接受。
- Case 5 动态行为合理。
- 规则输出和权重具有可解释性。

### 5.2 只扩大验证，不扩大训练

如果 weighted 方法训练集改善明显，但 test split 波动大，则先增加验证种子，不直接扩大训练：

```powershell
--sample-count 18 --seed-count 2 --odd-split test
```

观察是否只是小样本方差。

### 5.3 暂停 15 参数方法

出现以下情况时，先暂停扩大训练：

- weighted 方法在多个 case 上不安全，而固定阈值或 legacy 安全。
- 规则权重大量贴边，说明结构可能在用权重补规则设计缺陷。
- 五档输出违反基本单调关系。
- Case 5 出现不可恢复状态或明显不合理的阈值刷新。
- test split 成本显著劣于 legacy。

## 6. 扩大训练建议

小范围验证通过后，再进入中等规模训练：

```powershell
& 'C:\Users\pc\anaconda3\envs\opencda\python.exe' scripts\gfs\train_gfs.py `
  --mode train `
  --rule-set-id weighted_10rule_v1 `
  --run-id w10_15param_mid_train_001 `
  --population-size 24 `
  --elite-count 3 `
  --max-generations 4 `
  --sample-count 18 `
  --seed-count 2 `
  --odd-split train `
  --batch-episodes
```

中等规模训练完成后，再跑：

- `odd_split=test` 的 post-training validation。
- fixed threshold grid 消融。
- legacy control 对照。
- Case 5 定点验证。
- 规则诊断表和训练曲线汇总。

## 7. 必交付物

| 文件 | 用途 |
| --- | --- |
| `run_manifest.json` | 记录训练配置和规则集 |
| `generation_summary.csv` | 训练阶段成本趋势 |
| `case_results.csv` | case 级安全、成本、参数记录 |
| `final_gfs_params.json` | 完整 15 参数策略 |
| `final_gfs_policy.json` | 可直接注入运行时的策略配置 |
| `plots/` | 训练曲线 |
| `post_training_validation_manifest.json` | 后训练验证索引 |
| `gfs_ablation_summary.csv` | 固定阈值消融摘要 |
| `gfs_ablation_oracle.csv` | case 级 oracle/regret |
| `w10_15param_small_train_001_rule_diagnostics.csv` | 规则诊断表 |

最终评估结论应包含：

1. 15 参数方法是否安全。
2. 是否优于 legacy。
3. 是否优于固定阈值主力策略。
4. 是否在 test split 上稳定。
5. Case 5 是否表现合理。
6. 哪些规则权重被训练显著调整，以及这种调整是否符合直觉。
