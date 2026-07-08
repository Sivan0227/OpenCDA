# 第五章 GFS-FSM 算法参考文档索引

本目录用于存放当前代码版本下可作为论文写作参考的最新算法说明。旧的讨论稿、阶段性方案和已经被代码替代的说法不再搬入本目录；如果旧文档与当前实现冲突，以本目录为准。

当前版本对应分支：`opencda-perf-optimization`

当前关键代码位置：

- `opencda/core/application/platooning/gfs/feature_extraction/extractor.py`
- `opencda/core/application/platooning/gfs/policy/rule_sets.py`
- `opencda/core/application/platooning/gfs/policy/runtime.py`
- `opencda/core/application/platooning/gfs/training/fitness.py`
- `opencda/core/application/platooning/gfs/training/plan.py`
- `opencda/core/application/platooning/gfs/training/scheduler.py`
- `opencda/core/application/platooning/platoon_behavior_agent.py`
- `scripts/gfs/train_gfs.py`
- `scripts/gfs/build_dynamic_fsm_validation_request.py`
- `scripts/gfs/post_training_validation.py`

## 文档列表

1. `01_gfs_risk_features_and_policy.md`

   说明 GFS 的风险状态输入、`b_tol` 输出、固定隶属函数、`legacy_5rule_v1` 和 `weighted_10rule_v1` 两套规则库，以及 15 参数训练结构。

2. `02_fsm_and_dynamic_switching.md`

   说明 FSM 的车队避撞收缩、等待、解体策略，以及动态 GFS 滚动更新和 FSM 状态重判机制。

3. `03_cost_objective_and_risk_state.md`

   说明当前训练成本函数、两层安全可行性目标、`J_B` 和 `J_L` 的含义，并明确当前已经去掉换道固定成本 `0.15`。

4. `04_training_and_validation_mechanism.md`

   说明训练场景变量、LHS 抽样、随机种子、同代共同场景、训练阶段、推荐小规模训练命令和后训练验证流程。

5. `05_current_limits_and_paper_notes.md`

   说明当前机制的边界、论文解释时需要避免的误读，以及后续扩展成本时应注意的方向。

## 最新口径摘要

当前 GFS 是事件级最大允许减速度生成器。它不直接输出制动命令，也不直接优化最终轨迹，而是根据 `R_lon`、`C_lon`、`G_cap`、`H_risk` 生成 `b_tol`，再由 FSM 将成员分配到应急减速、等待换道或解体换道等状态。

当前成本函数不是风险状态本身。风险状态用于在线决策，成本函数用于离线训练和策略比较。训练目标先判定避撞是否安全可行；若不安全，成本直接为 `9999.0`；若安全，再比较机动代价。

当前机动代价只包含：

- `J_B`：纵向制动干预成本，包含制动强度和纵向 jerk。
- `J_L`：横向解体机动动态成本，包含横向加速度和横向 jerk。

当前 `J_L` 默认不再包含一次性换道固定成本 `0.15`。代码中仍保留 `lane_change_cost` 参数入口，但默认值已经是 `0.0`，仅用于需要显式构造对照实验时手动传入。

当前 `weighted_10rule_v1` 使用 10 条专家规则和 15 个 GA 参数。15 个参数包括 5 个后件输出档位和 10 条规则权重。隶属函数形状和规则前件结构仍固定，以保持轻量和可解释。
