# GFS 15 参数规则库改造、小训与诊断指南

本文档用于指导在最新速度优化后的分支上，将当前 4 参数 / 5 规则 GFS 改造为：

```text
5 个输出等级 + 10 个规则权重
```

当前基准分支为：

```text
codex/opencda-perf-optimization
```

这里的目标不是讨论“是否要从 5 条规则扩展到 10 条规则”。该替换已经作为下一步代码方向固定。本文只回答三件事：

1. 代码应如何从当前 4 参数 / 5 规则结构改成 15 参数 / 10 规则结构。
2. 如何复用现有训练启动器做一个小范围训练，快速得到第一版结果。
3. 如何分析训练结果，判断这套新机制是否已经足够合理；如果不合理，只记录失败类型，后续再讨论如何继续修改。

## 1. 分支与结果标注

所有代码修改、训练输出、诊断表和图都必须标注来自速度优化后的当前分支。每次实验前记录：

```powershell
git branch --show-current
git rev-parse --short HEAD
git status --short
```

建议每个 run 写入：

```text
data_outputs/gfs/rule_diagnostics/<run_id>/branch_context.json
```

内容示例：

```json
{
  "branch": "codex/opencda-perf-optimization",
  "commit": "<git short sha>",
  "rule_set_id": "weighted_10rule_v1",
  "parameter_schema": "5_outputs_10_rule_weights",
  "run_id": "<run id>",
  "note": "latest speed-optimized branch"
}
```

推荐命名：

| 名称 | 含义 |
|---|---|
| `legacy_5rule_4param` | 当前迁移前的 5 规则 / 4 参数结构，只作历史对照 |
| `weighted_10rule_v1` | 新 10 规则 / 15 参数结构 |
| `weighted_10rule_small_train_001` | 新结构的小范围训练 run |
| `weighted_10rule_small_diag_001` | 新结构的小范围诊断 run |

## 2. 改造目标

当前代码中，GFS 运行时策略位于：

```text
opencda/core/application/platooning/gfs/policy/runtime.py
```

当前 GA 参数编解码位于：

```text
opencda/core/application/platooning/gfs/training/parameter_codec.py
```

当前 4 个 GA 参数为：

```text
low_output
medium_output
high_output
eta
```

改造后，GA 参数变为 15 个：

```text
low_output
medium_low_output
medium_output
medium_high_output
high_output
rule_weight_R1
rule_weight_R2
rule_weight_R3
rule_weight_R4
rule_weight_R5
rule_weight_R6
rule_weight_R7
rule_weight_R8
rule_weight_R9
rule_weight_R10
```

本轮不再把 `eta` 作为 GA 基因。`eta` 继续作为 `G_cap` 特征聚合的固定配置保留，默认可沿用 `0.60`，并继续兼容 `gfs_gap_eta` 字段。

输出等级必须满足单调约束：

```text
low_output
  <= medium_low_output
  <= medium_output
  <= medium_high_output
  <= high_output
```

规则权重建议范围先设为：

```text
[0.5, 1.5]
```

这样允许规则重要性被训练调整，但避免第一版小训时权重塌缩到极端值。

## 3. 固定语义

代码、日志、诊断和论文表述都按以下语义解释。

| 变量 | 语义 |
|---|---|
| `b_tol` 大 | FSM 更容忍纵向制动，倾向收缩、等待、兜底制动 |
| `b_tol` 小 | FSM 对纵向制动容忍低，高风险成员更容易等待邻道窗口或解体 |
| `R_lon` 高 | 纵向风险紧迫 |
| `C_lon` 高 | 纵向收缩收益高 |
| `C_lon` 低 | 纵向收缩收益低 |
| `G_cap` 高 | 邻道接纳能力强 |
| `G_cap` 低 | 邻道接纳能力弱，横向解体资源不足 |
| `H_risk` 高 | 风险集中在局部成员，适合差异化动作 |
| `H_risk` 低 | 风险更接近全队共同风险 |

`C_lon` 是动作收益变量，不是危险程度。它应影响“纵向收缩是否值得继续尝试”。

## 4. 10 条规则表

不使用 81 条全组合规则。新结构固定使用 10 条专家规则，每条规则有一个可训练权重。

| 编号 | 前件 | 输出等级 | 权重参数 | 含义 |
|---|---|---|---|---|
| R1 | `G_cap low` | `high` | `rule_weight_R1` | 邻道不可用，优先提高纵向容忍度 |
| R2 | `R_lon high AND C_lon low AND G_cap high` | `low` | `rule_weight_R2` | 危险急，收缩无效，邻道可用，倾向解体 |
| R3 | `R_lon high AND C_lon high AND G_cap high` | `medium` | `rule_weight_R3` | 危险急但收缩有效，收缩与解体协同 |
| R4 | `R_lon high AND C_lon high AND G_cap low` | `high` | `rule_weight_R4` | 邻道受阻且收缩有效，优先纵向收缩 |
| R5 | `R_lon low AND C_lon high` | `high` | `rule_weight_R5` | 风险不急且纵向缓冲充分，不激进解体 |
| R6 | `R_lon low AND C_lon low AND G_cap high` | `medium_high` | `rule_weight_R6` | 风险不急，即使邻道可用也不主动解体 |
| R7 | `H_risk high AND G_cap high AND C_lon low` | `low` | `rule_weight_R7` | 风险集中、收缩无效、邻道可用，局部解体 |
| R8 | `H_risk high AND C_lon high` | `medium` | `rule_weight_R8` | 风险集中但收缩有效，避免过度解体 |
| R9 | `R_lon high AND H_risk low AND C_lon low AND G_cap high` | `medium_low` | `rule_weight_R9` | 全队紧迫、收缩无效、邻道可用，防止多车同时解体 |
| R10 | `R_lon medium AND C_lon medium AND G_cap medium` | `medium` | `rule_weight_R10` | 策略边界区，保持平衡输出 |

## 5. 代码修改设计

### 5.1 运行时策略

`runtime.py` 应从手写 `weighted_outputs = [...]` 改成规则表驱动。

建议内部结构：

```python
RULES = [
    {
        "id": "R1",
        "antecedents": [("G_cap", "low")],
        "output_label": "high",
        "weight_key": "R1",
    },
    ...
]
```

每个输入仍使用当前三角隶属函数：

```text
low:    triangle(0.0, 0.0, 0.5)
medium: triangle(0.0, 0.5, 1.0)
high:   triangle(0.5, 1.0, 1.0)
```

每条规则的激活强度使用 `min` t-norm：

```text
alpha_k = min(mu_1, mu_2, ..., mu_n)
```

引入规则权重：

```text
effective_alpha_k = alpha_k * w_k
```

Sugeno 输出：

```text
y* = sum(effective_alpha_k * output_value_k)
     / sum(effective_alpha_k)
```

若分母接近 0，则使用 `medium_output` 作为默认输出。

最终阈值仍保持：

```text
b_tol = 1.0 + y* * (9.0 - 1.0)
```

外部接口保持不变：

```python
compute_event_threshold(snapshot)
```

必须继续写入现有字段：

```text
snapshot.output_threshold
snapshot.features["gfs_normalized_output"]
```

### 5.2 参数编解码

`parameter_codec.py` 应把默认参数边界改成 15 维。

建议边界：

| 参数 | 范围 | 默认值 |
|---|---:|---:|
| `low_output` | `[0.0, 0.35]` | `0.15` |
| `medium_low_output` | `[0.15, 0.55]` | `0.35` |
| `medium_output` | `[0.30, 0.75]` | `0.50` |
| `medium_high_output` | `[0.50, 0.90]` | `0.70` |
| `high_output` | `[0.65, 1.0]` | `0.85` |
| `rule_weight_R1` 到 `rule_weight_R10` | `[0.5, 1.5]` | `1.0` |

解码后输出结构建议为：

```json
{
  "gfs_policy": {
    "rule_set_id": "weighted_10rule_v1",
    "rule_outputs": {
      "low": 0.15,
      "medium_low": 0.35,
      "medium": 0.50,
      "medium_high": 0.70,
      "high": 0.85
    },
    "rule_weights": {
      "R1": 1.0,
      "R2": 1.0,
      "R3": 1.0,
      "R4": 1.0,
      "R5": 1.0,
      "R6": 1.0,
      "R7": 1.0,
      "R8": 1.0,
      "R9": 1.0,
      "R10": 1.0
    }
  },
  "gfs_gap_eta": 0.60
}
```

兼容要求：

| 场景 | 处理方式 |
|---|---|
| 旧 policy 只有 `low/medium/high` | 自动补 `medium_low` 和 `medium_high`，权重全设为 `1.0` |
| 旧 checkpoint 是 4 维 gene | 不建议 resume；新结构使用新 `run_id` |
| YAML 中已有 `gfs_gap_eta` | 继续用于 `G_cap` 聚合 |
| policy 中带旧 `eta` 字段 | 可读取但不作为 GA 基因 |

### 5.3 训练启动器复用

现有训练入口：

```text
scripts/gfs/train_gfs.py
```

应继续复用。只要 `parameter_bounds()`、`default_genes()`、`decode_genes()` 返回新的 15 维结构，现有 `GFSGATrainer` 可以继续处理不同长度的 gene。

建议只做最小启动器改动：

| 位置 | 修改 |
|---|---|
| `train_gfs.py` | 在 manifest 或输出 JSON 中记录 `parameter_schema` 和 `rule_set_id` |
| `results.py` | 结果表增加 5 个输出等级和 10 个规则权重字段 |
| `scheduler.py` | 如已有 metadata 写入路径，可补充 `rule_set_id` |

不要为小训新写一个训练器。

### 5.4 规则激活日志

为了做结果诊断，运行时需要能输出规则激活信息。推荐先写入 JSON 字段，避免 CSV 列膨胀。

建议字段：

```text
debug_gfs_rule_set_id
debug_gfs_rule_activations_json
debug_gfs_rule_effective_weights_json
debug_gfs_rule_contributions_json
```

每条规则记录：

```json
{
  "R2": {
    "activation": 0.72,
    "learned_weight": 1.18,
    "effective_activation": 0.8496,
    "output_label": "low",
    "output_value": 0.12,
    "contribution": 0.101952
  }
}
```

如果短期内不想改 trajectory CSV，可以至少在事件级 JSON 或训练 `case_results.csv` 的 metadata 中保存该信息。

### 5.5 单元测试

至少补以下测试：

| 测试 | 目的 |
|---|---|
| gene 长度为 15 | 防止仍用旧 4 维 |
| 输出等级单调 | 防止 `low > high` |
| 规则权重范围 | 防止权重越界 |
| 旧 policy 兼容 | 防止历史配置无法加载 |
| `C_lon` 高低锚点输出方向 | 验证规则语义 |
| `H_risk` 高低锚点输出方向 | 验证局部风险规则 |
| dry-run 训练烟测 | 验证训练启动器不需要重写 |

## 6. 小范围训练方法

小训目标是快速判断新机制是否合理，不追求最终论文最优。复用现有训练启动器，只缩小样本、种子、种群和代数。

第一步先检查训练计划：

```powershell
python scripts\gfs\train_gfs.py `
  --mode emit-plan `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train
```

第二步 dry-run 烟测：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --dry-run `
  --run-id weighted_10rule_smoke `
  --population-size 4 `
  --elite-count 1 `
  --max-generations 1 `
  --sample-count 4 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation
```

第三步小范围真实训练：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id weighted_10rule_small_train_001 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation
```

如果运行时间仍然偏长，可以只跑一个中间 stage：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id weighted_10rule_stage_probe_001 `
  --stage mixed_all_scenarios `
  --only-stage `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --skip-generation-validation
```

如果 `mixed_all_scenarios` 不是当前代码中的 stage 名称，先以 `--mode emit-plan` 的输出为准，选择最接近“混合小样本”的 stage。

第四步小范围 held-out 验证：

```powershell
python scripts\gfs\post_training_validation.py `
  --experiment gfs_ablation `
  --training-run-dir data_outputs\gfs\training_runs\weighted_10rule_small_train_001 `
  --run-id weighted_10rule_small_diag_001 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split test `
  --fixed-threshold-start 1.0 `
  --fixed-threshold-stop 9.0 `
  --fixed-threshold-step 0.5
```

快速检查可先加：

```powershell
--dry-run --max-cases 3 --rerun --no-auto-launch-carla
```

需要保留：

```text
data_outputs/gfs/training_runs/weighted_10rule_small_train_001/
data_outputs/gfs/post_training_validation/weighted_10rule_small_diag_001/
```

## 7. 训练结果分析方案

这里的“当前参数 GFS”指小训得到的 `weighted_10rule_v1` 参数，而不是迁移前 4 参数 / 5 规则旧机制。

结果分析分四项。四项都通过，说明新机制已经足够合理，暂时不用继续升级。若任一关键项不通过，只记录问题类型，后续再讨论怎么修改。

### 7.1 诊断一：`b_tol` 网格最优参照

目的：检查小训后的 GFS 输出是否接近逐场景固定阈值 oracle。

使用：

```text
gfs_ablation_oracle.csv
gfs_ablation_summary.csv
```

核心指标：

| 指标 | 含义 |
|---|---|
| `gfs_feasible_count / case_count` | GFS 安全可行比例 |
| `mean_output_distance` | `abs(b_GFS - b_e*)` 平均值 |
| `mean_cost_regret` | `J_GFS - J_oracle` 平均值 |
| `median_relative_regret` | 相对 regret 中位数 |
| `mean_feasible_fixed_count` | 每个场景有多少固定阈值安全可行 |

建议通过标准：

| 条件 | 建议阈值 |
|---|---:|
| GFS 安全可行比例 | `>= 0.95`，小样本最好为 `1.00` |
| `mean_output_distance` | `<= 0.75 m/s^2` |
| `median output_distance` | `<= 0.50 m/s^2` |
| `mean_cost_regret` | 不超过 oracle 平均 `J_man` 的 `10%` |
| `median_relative_regret` | `<= 0.25` |

解释规则：

| 现象 | 结论 |
|---|---|
| 输出距离小、regret 小 | 新参数 GFS 已接近网格最优 |
| 输出距离小、regret 大 | 成本函数可能对局部行为很敏感，需要看具体 case |
| 输出距离大、regret 小 | `b_tol` 网格存在多个近似等价解，可接受 |
| 输出距离大、regret 大 | 当前规则权重和输出等级没有学到合理边界 |
| GFS 不安全但 oracle 安全 | 关键失败，不应进入大规模训练 |

### 7.2 诊断二：输入敏感性

目的：检查 `R_lon`、`C_lon`、`G_cap`、`H_risk` 改变时，`b_tol` 是否按规则语义变化。

建议使用人工锚点和真实事件快照两类输入。人工锚点：

| 锚点 | `R_lon` | `C_lon` | `G_cap` | `H_risk` | 用途 |
|---|---:|---:|---:|---:|---|
| A | 0.8 | 0.2 | 0.8 | 0.7 | 局部高风险、收缩低效、邻道可用 |
| B | 0.8 | 0.8 | 0.2 | 0.3 | 高风险、收缩有效、邻道受阻 |
| C | 0.3 | 0.8 | 0.7 | 0.2 | 风险不急、收缩空间足 |
| D | 0.8 | 0.2 | 0.8 | 0.2 | 全队紧迫、收缩低效、邻道可用 |

每次固定其他三个输入，单独扫描一个输入：

```text
0.00, 0.05, 0.10, ..., 1.00
```

统计：

```text
range_x = max(b_tol) - min(b_tol)
mean_abs_slope_x = mean(abs(delta b_tol / delta x))
sign_agreement_x = 满足预期方向的比例
```

预期方向：

| 输入变化 | 预期响应 |
|---|---|
| `C_lon` 低到高 | `b_tol` 上升，尤其在 `R_lon high` 时明显 |
| `H_risk` 低到高 | 在 `G_cap high` 且 `C_lon low` 时，`b_tol` 下降 |
| `G_cap` 低到高 | 在 `R_lon high` 且 `C_lon low` 时，`b_tol` 下降 |
| `R_lon` 低到高 | 不要求全局单调，应受 `C_lon` 和 `G_cap` 调制 |

建议通过标准：

| 条件 | 建议阈值 |
|---|---:|
| `C_lon` 关键锚点 sign agreement | `>= 0.80` |
| `C_lon` 关键锚点 `range_C_lon` | `>= 0.60 m/s^2` |
| `H_risk` 关键锚点 sign agreement | `>= 0.70` |
| `H_risk` 关键锚点 `range_H_risk` | `>= 0.30 m/s^2` |
| `G_cap` 关键锚点 sign agreement | `>= 0.80` |

关键判断：

| 现象 | 结论 |
|---|---|
| `C_lon` 改变时 `b_tol` 几乎不变 | 新机制仍未利用纵向收缩收益 |
| `H_risk` 改变时 `b_tol` 几乎不变 | 新机制仍未利用风险异质性 |
| `G_cap` 远强于所有变量 | 策略可能退化成邻道资源主导 |
| `R_lon` 全局单向压倒其他变量 | 策略缺少“紧迫但可收缩”的分叉 |

### 7.3 诊断三：规则激活与权重使用

目的：检查 10 条规则是否真的参与输出，10 个规则权重是否有可解释作用。

逐 case 记录：

```text
case_id
rule_set_id
rule_id
activation
learned_weight
effective_activation
output_label
output_value
contribution_share
R_lon
C_lon
G_cap
H_risk
b_tol
J_B
J_L
J_man
F_safe
```

汇总：

| 指标 | 含义 |
|---|---|
| `activation_rate` | `activation > 1e-3` 的 case 比例 |
| `mean_activation` | 平均原始触发强度 |
| `mean_effective_activation` | 平均加权触发强度 |
| `mean_contribution_share` | 平均输出贡献占比 |
| `learned_weight` | 训练得到的规则权重 |
| `weight_at_bound` | 权重是否贴近上下界 |

建议通过标准：

| 条件 | 建议阈值 |
|---|---:|
| 至少有明显触发的规则数 | `>= 6 / 10` |
| `C_lon` 相关规则总贡献占比 | `>= 0.30` |
| `H_risk` 相关规则总贡献占比 | `>= 0.10` |
| 单条规则平均贡献占比 | 不长期 `> 0.60` |
| 贴边权重数量 | `<= 3 / 10` |

解释：

| 现象 | 结论 |
|---|---|
| 多数规则几乎不触发 | 规则前件覆盖或隶属函数不合理 |
| 权重大量贴边 | 训练在用权重补结构缺陷 |
| R1 长期支配输出 | 策略可能只学到“邻道不可用就高阈值” |
| R2/R7 不触发 | 局部解体逻辑没有被测试集覆盖或规则过窄 |
| R3/R4/R5/R8 贡献弱 | `C_lon` 对收缩收益的表达不足 |

### 7.4 诊断四：小训稳定性与泛化

目的：判断小训练得到的 15 参数不是偶然结果，也不是只在训练样本上有效。

需要比较：

```text
train split 小训结果
test split 小范围验证结果
dry-run smoke 结果
```

核心指标：

| 指标 | 含义 |
|---|---|
| best cost 曲线 | 是否有基本下降趋势 |
| mean cost 曲线 | 种群整体是否改善 |
| train/test `J_man` 差距 | 是否过拟合小样本 |
| train/test safety 差距 | 是否只在训练样本安全 |
| 参数边界占用 | 输出等级或权重是否大量贴边 |
| 多 seed 稳定性 | 不同 `rng_seed` 是否给出近似表现 |

建议通过标准：

| 条件 | 建议阈值 |
|---|---:|
| best cost 有下降 | 至少后半段低于初始 best |
| test `J_man` 相对 train `J_man` | 不高于 `25%` |
| test safety success rate | `>= 0.95` |
| 输出等级贴边数量 | `<= 2 / 5` |
| 规则权重贴边数量 | `<= 3 / 10` |

如时间允许，补一个不同随机种子的轻量复验：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id weighted_10rule_small_train_seed11 `
  --population-size 12 `
  --elite-count 2 `
  --max-generations 2 `
  --sample-count 9 `
  --seed-count 1 `
  --odd-split train `
  --rng-seed 11 `
  --skip-generation-validation
```

若两个 seed 的 test 指标差异很大，说明小训结论不稳，不能直接扩大训练。

## 8. 总体判断规则

四项诊断的结论合并如下。

| 结果组合 | 判断 |
|---|---|
| 网格最优接近、`C_lon/H_risk` 敏感性清晰、规则触发合理、test 稳定 | 新 15 参数机制合理，暂时不用继续升级 |
| 网格最优接近，但 `C_lon/H_risk` 敏感性弱 | 结果可能靠其他变量拟合，不足以支撑机制解释 |
| 敏感性清晰，但 regret 大 | 规则方向对，但输出等级或权重没有学到合适数值 |
| 规则触发合理，但 test 不稳定 | 小样本训练不可靠，需要先扩大训练验证 |
| 规则大量不触发或权重贴边 | 规则结构仍有问题，记录失败，不在本文档继续讨论改法 |
| GFS 安全率不达标 | 关键失败，不进入正式训练 |

推荐最终判定：

```text
PASS:
  四项诊断均满足建议阈值，或只有非关键指标轻微不足且逐 case 可解释。

CONDITIONAL:
  安全率和网格 regret 合格，但敏感性、规则触发或泛化中有一项偏弱。
  可以扩大样本复验，但不能直接写成最终机制。

FAIL:
  安全率不足、regret 明显偏大、C_lon/H_risk 无响应、或权重大量贴边。
  记录失败类型，后续再讨论如何修改。
```

本文档到此为止，不展开 FAIL 后的具体修改方案。

## 9. 最终检查清单

代码改造前：

- [ ] 当前分支为 `codex/opencda-perf-optimization`
- [ ] 确认不 resume 旧 4 维 checkpoint
- [ ] 固定 `weighted_10rule_v1` 规则表
- [ ] 明确 `eta` 不再是 GA 基因

代码改造：

- [ ] `runtime.py` 改为规则表驱动
- [ ] `parameter_codec.py` 改为 15 维 gene
- [ ] 输出等级单调约束生效
- [ ] 规则权重范围约束生效
- [ ] 旧 policy 加载兼容
- [ ] 规则激活日志可导出
- [ ] 现有训练启动器仍可直接运行

小范围训练：

- [ ] `emit-plan` 检查通过
- [ ] dry-run 烟测通过
- [ ] 小范围真实训练完成
- [ ] held-out 小范围验证完成
- [ ] run 目录保存 `branch_context.json`

结果分析：

- [ ] 完成 `b_tol` 网格最优参照
- [ ] 完成输入敏感性分析
- [ ] 完成规则激活与权重使用统计
- [ ] 完成小训稳定性与泛化检查
- [ ] 给出 `PASS / CONDITIONAL / FAIL` 判定
