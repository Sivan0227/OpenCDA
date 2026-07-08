# GFS 风险状态与规则策略

## 1. GFS 的职责

GFS 的职责是根据事件级风险状态输出最大允许纵向减速度阈值 `b_tol`。它回答的是：在当前障碍物、车队队形和邻道可用性约束下，车队成员还能承担多强的纵向避险动作。

`b_tol` 不是车辆的实际制动命令。实际车辆状态由 FSM 判定：

- 若某成员所需减速度 `dece_needed <= b_tol`，倾向保持原车道应急减速或纵向收缩。
- 若 `dece_needed > b_tol`，说明当前纵向制动容忍度不足，FSM 会继续检查邻道可用性，决定等待或解体换道。

因此 GFS 是事件级前馈风险调节器，FSM 是成员级动作分配器。

## 2. 四个 GFS 输入

### 2.1 R_lon：纵向风险强度

`R_lon` 表示当前不改变队形时，纵向碰撞风险有多急。它只描述事件紧迫度，不描述纵向收缩是否能解决问题。

当前实现先计算每辆车相对于障碍物或前车包络的所需纵向减速度，然后通过非饱和映射归一化：

```text
r_i = 1 - exp(-risk_softness * b_req,i / a_max)
```

其中 `b_req,i` 是成员 `i` 的所需减速度，`a_max` 是最大参考减速度。事件级 `R_lon` 取成员风险的最大值：

```text
R_lon = max_i r_i
```

所以 `R_lon` 高表示至少有一个成员面临强烈纵向避险压力。

### 2.2 H_risk：风险异质性

`H_risk` 表示风险在车队成员之间是否集中。当前实现对成员归一化风险 `r_i` 求标准差，并按上界归一化：

```text
H_risk = clip(std(r_i) / 0.5, 0, 1)
```

`H_risk` 高表示风险主要集中在少数成员身上，适合触发局部解体或成员差异化动作。`H_risk` 低表示风险更接近全队共同紧迫，此时过度降低 `b_tol` 可能造成多车同时换道。

### 2.3 C_lon：纵向收缩收益

当前版本不再把 `C_lon` 解释为总安全裕度，也不再直接判断是否刹得住。它表示纵向收缩相对于名义队形能额外释放多少可用空间，以及这些额外空间能覆盖多少纵向避险缺口。

当前主公式为：

```text
D_gap,i  = max(D_req,i - D_nom,i, 0)
D_gain,i = max(D_comp,i - D_nom,i, 0)
C_lon,i  = clip(D_gain,i / (D_gap,i + epsilon), 0, 1)
```

其中：

- `D_req,i` 是成员在参考制动下需要的距离。
- `D_nom,i` 是不收缩、保持名义队形时的可用距离。
- `D_comp,i` 是虚拟全收缩后可获得的可用距离。

事件级 `C_lon` 当前默认取成员 `C_lon,i` 的均值；如果配置了 `compression_quantile`，则可取低分位数。

这样 `R_lon` 和 `C_lon` 的职责不同：

- `R_lon` 表示风险强度，回答“急不急”。
- `C_lon` 表示动作收益，回答“纵向收缩有没有用”。

当必要输入不可用时，代码保留一个旧的 slack ratio 作为 fallback，即根据相邻间距超过最小安全间距的比例计算 `C_space`。当前 `C_space` 只是兼容字段，运行时与 `C_lon` 同值。

### 2.4 G_cap：邻道接纳能力

`G_cap` 表示邻道能否接纳车队成员进行横向解体。它不是根据相邻车辆的加速度趋势计算的，而是由成员级左右邻道可行性布尔值聚合而来。

每个成员有一组可行性标记：

```text
left_ok_i, right_ok_i
```

只要左右方向至少一个可行，则该成员横向接纳标记为 1，否则为 0。事件级 `G_cap` 使用沿车队序号衰减的权重聚合：

```text
w_i = exp(-eta * i)
G_cap = sum_i w_i * I(left_ok_i or right_ok_i) / sum_i w_i
```

其中 `eta` 控制前部车辆权重更高的程度。`G_cap` 高表示邻道资源较好，`G_cap` 低表示横向解体受阻。

## 3. 输出 b_tol

GFS 先计算 0 到 1 之间的归一化 Sugeno 输出 `gfs_normalized_output`，再映射到实际减速度阈值：

```text
b_tol = gfs_output_min + gfs_normalized_output * (gfs_output_max - gfs_output_min)
```

当前默认范围是：

```text
gfs_output_min = 1.0 m/s^2
gfs_output_max = 9.0 m/s^2
```

`b_tol` 越大，FSM 越倾向让车辆通过纵向减速、收缩或等待解决问题；`b_tol` 越小，所需减速度较大的成员越容易进入等待或解体换道。

## 4. 隶属函数

当前 GFS 使用固定三角隶属函数：

- `low`
- `medium`
- `high`

每个输入变量都用同一组三角隶属函数。输入会先被裁剪到 `[0, 1]`。当前版本没有训练隶属函数形状，训练只调整后件输出和规则权重。

## 5. legacy_5rule_v1

`legacy_5rule_v1` 是保留的历史兼容规则库。它有 5 条固定规则和 4 个 GA 参数：

- `low_output`
- `medium_output`
- `high_output`
- `eta`

规则方向如下：

1. `R_lon low` 且 `C_lon high`，输出 `high`。
2. `H_risk high` 且 `G_cap high`，输出 `low`。
3. `G_cap low`，输出 `high`。
4. `R_lon high` 且 `G_cap high`，输出 `medium`。
5. `R_lon high` 且 `G_cap low`，输出 `high`。

保留该规则库是为了复现实验、历史参数兼容和做新旧对照。

## 6. weighted_10rule_v1

`weighted_10rule_v1` 是当前建议训练的新版规则库。它有 10 条固定专家规则和 15 个 GA 参数。

15 个参数包括：

- 5 个后件输出档位：`low`、`medium_low`、`medium`、`medium_high`、`high`。
- 10 个规则权重：`R1` 到 `R10`。

规则方向如下：

1. `G_cap low`，输出 `high`。邻道不可用时提高纵向容忍度。
2. `R_lon high`、`C_lon low`、`G_cap high`，输出 `low`。风险急、收缩没用、邻道可用时鼓励解体。
3. `R_lon high`、`C_lon high`、`G_cap high`，输出 `medium`。风险急但收缩仍有效，允许收缩和解体协同。
4. `R_lon high`、`C_lon high`、`G_cap low`，输出 `high`。邻道不可用且收缩有效，优先纵向处理。
5. `R_lon low`、`C_lon high`，输出 `high`。风险不急且纵向缓冲好，不激进解体。
6. `R_lon low`、`C_lon low`、`G_cap high`，输出 `medium_high`。风险不急，即使邻道可用也不主动低阈值解体。
7. `H_risk high`、`G_cap high`、`C_lon low`，输出 `low`。风险集中且收缩收益低，适合局部解体。
8. `H_risk high`、`C_lon high`，输出 `medium`。风险集中但收缩仍有效，避免过多车辆解体。
9. `R_lon high`、`H_risk low`、`C_lon low`、`G_cap high`，输出 `medium_low`。全队共同紧迫且收缩收益低，避免过低阈值造成同时解体。
10. `R_lon medium`、`C_lon medium`、`G_cap medium`，输出 `medium`。边界状态保持中性。

该结构比 5 条规则更能体现 `C_lon` 的决策作用，但又没有扩展到 81 条全组合规则，因此仍保持轻量可解释。

## 7. 参数边界

`weighted_10rule_v1` 的后件输出边界为：

```text
low_output         [0.00, 0.35], default 0.15
medium_low_output  [0.15, 0.55], default 0.35
medium_output      [0.30, 0.75], default 0.50
medium_high_output [0.50, 0.90], default 0.70
high_output        [0.65, 1.00], default 0.85
```

规则权重边界均为：

```text
rule_weight_Rk [0.5, 1.5], default 1.0
```

解码时后件输出会被强制保持单调：

```text
low <= medium_low <= medium <= medium_high <= high
```

## 8. 论文写法建议

论文中可以把 GFS 解释为“事件级风险到最大可接受制动阈值的可解释映射”。它不直接输出轨迹，也不直接做成员级动作决策。成员级动作由 FSM 根据 `b_tol`、每车所需减速度和邻道可行性进一步判定。

需要特别强调：`G_cap` 是邻道接纳能力，不是前后车加速度趋势；`C_lon` 是纵向收缩收益，不是总制动安全裕度。
