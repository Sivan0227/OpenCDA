# GFS-FSM 训练机制说明

本文档说明当前 OpenCDA 分支中 GFS-FSM 的完整训练机制，包括场景变量、随机性设置、训练流程、GA 参数、成本函数、运行时 GFS 逻辑，以及当前仍然由人工固定的规则。本文描述的是当前代码实现状态，可作为论文第五章实验方法和工程复现实验的基础说明。

## 1. 总体目标

当前 GFS 并不直接输出车辆轨迹，也不直接决定某一辆车是否换道。它的职责是，在避险事件触发时，根据车队整体状态输出一个事件级最大可接受减速度阈值：

```text
d_adt^e in [1.0, 9.0] m/s^2
```

这个阈值会替代 FSM 中原来固定的 `accept_dece`，用于判断当前车辆所需制动强度是否“足够可接受”。

判断逻辑可以概括为：

```text
若 required_deceleration <= d_adt^e，则 FSM 倾向继续纵向减速或收缩；
若 required_deceleration >  d_adt^e，则 FSM 倾向进入等待换道或解体换道。
```

因此，GFS 学到的不是底层控制律，而是事件级动作分配边界。底层纵向控制、横向换道轨迹、安全检测和车辆状态转移仍由现有 FSM、行为规划器和局部规划器完成。

## 2. 当前训练对象

当前 GA 优化的基因只有 4 个：

| 基因 | 含义 | 搜索范围 | 默认值 |
|---|---|---:|---:|
| `low_output` | 低后件输出 | `[0.0, 0.4]` | `0.15` |
| `medium_output` | 中后件输出 | `[0.25, 0.75]` | `0.50` |
| `high_output` | 高后件输出 | `[0.6, 1.0]` | `0.85` |
| `eta` | `G_cap` 车辆位置权重衰减系数 | `[0.1, 2.0]` | `0.60` |

解码时会强制满足：

```text
low_output <= medium_output <= high_output
```

最终 GFS 输出先得到归一化值 `y* in [0, 1]`，再映射到实际减速度阈值：

```text
d_adt^e = 1.0 + y* * (9.0 - 1.0)
```

也就是说，`low_output`、`medium_output`、`high_output` 不是直接的 `m/s^2`，而是归一化后件。实际阈值始终在 `1.0-9.0 m/s^2` 之间。

## 3. 场景参数

当前训练默认使用：

```text
scenario = platoon_split_town06_cosim
CARLA version = 0.9.12
```

车队基础设置：

| 项目 | 当前值 |
|---|---:|
| 车队成员数 | `6` |
| 名义车头时距 `inter_gap` | `0.6 s` |
| 最小应急安全间距 `emergency_safey_gap` | 由 YAML 中 `platoon_base` 读取 |
| 默认可接受减速度 `accept_dece` | `9.0 m/s^2` |
| 应急换道时间 `emgc_lc_time` | `2.5 s` |
| 单场景仿真时长 | 至少 `40 s` |
| 训练数据采集窗口 | `17.0-35.0 s` |
| 成本归一化参考时长 | `18.0 s` |

当前 ODD 变量为：

| 变量 | 水平 |
|---|---|
| TTC 触发提前量 | `2.0, 2.5, 3.0, 3.5, 4.0 s` |
| 邻道主线流率 | `0, 600, 1200, 1800, 2400 veh/h/lane` |
| 车队速度 | `80, 90, 100 km/h` |
| 应急换道时间 | 固定 `2.5 s` |

因此完整 ODD 网格为：

```text
5 TTC x 5 flow x 3 speed = 75 个 ODD 组合
```

`current_flow` 默认是 `1200 veh/h/lane`。如果命令行传入的 `current_flow` 不在默认流率集合中，代码会把它加入流率集合并排序。

## 4. 场景随机性与共享随机数

训练和验证通过 `data_collect_info.json` 将每个 case 的参数下发到 Town06 场景。每次运行前，调度器会写入：

```text
case_id
sample_id
odd_split
flow
ttc_threshold
speed_kmh
lane_change_time
seed
gfs_params
output_tag
data_collection_start_time
data_collection_end_time
```

场景脚本读取该文件后会覆盖 YAML 中的 TTC、流率、车速、换道时间、SUMO seed 和 GFS 参数。

随机性主要来自两部分。

第一，SUMO 随机种子：

```text
scenario_params["sumo"]["seed"] = case.seed
```

第二，`flow_0_l2` 的出发位置扰动。当前代码将原始：

```xml
departPos="20"
```

改为确定性扰动：

```text
departPos = 20.0 ± 10.0 m
```

扰动不是每次运行随便变，而是由如下字段共同生成确定性随机数：

```text
case_id | sample_id | current_idx | seed
```

这样，同一个 case 在不同策略之间具有相同的 SUMO seed 和相同的出发位置扰动，可以保证策略比较公平。

## 5. ODD 抽样与 train/test 划分

`sample_count=0` 时，代码使用完整离散 ODD 网格。

```text
sample_count = 0  -> 全部 ODD 组合
```

当 `sample_count > 0` 时，代码使用离散拉丁超立方抽样。每个维度分别在 TTC、flow、speed 的离散水平上分层取样，然后打乱组合。由于当前 ODD 变量本身是离散的，当抽样数量大于可用组合数时，允许同一 `(flow, TTC, speed)` 组合重复出现，但它们会保留不同的 `sample_id` 和 `seed`。

`odd_split` 支持：

```text
all
train
test
```

当使用 `train` 或 `test` 时，代码先按 `lhs_seed` 打乱全部 ODD 组合，再按 `train_fraction` 划分训练池和测试池。默认：

```text
train_fraction = 0.7
lhs_seed = 7
```

为防止课程学习所需的中心工况被划到测试集，训练集会强制保护以下组合：

```text
(current_flow, 每个 TTC, 90 km/h)
(每个 flow, 3.5 s, 90 km/h)
(current_flow, 3.5 s, 每个 speed)
```

这样 TTC curriculum、flow curriculum 和 speed curriculum 都有稳定的锚点场景。

## 6. 默认训练流程

训练入口为：

```powershell
python scripts\gfs\train_gfs.py --mode train
```

默认输出目录为：

```text
data_outputs/gfs/training_runs/<run_id>/
```

当前默认训练计划分为 7 个阶段。

### 6.1 `baseline`

类型：`evaluation`

用途：用当前默认手写基因跑完整训练场景集合，得到基线成本。

特点：

```text
generations = 1
cases_per_individual = len(cases)
不进行 GA 进化
```

### 6.2 `single_scene_warmup`

类型：`ga`

用途：先在中心工况上让 GA 找到大致可行方向。

中心工况为：

```text
flow = current_flow
TTC = 3.5 s
speed = 90 km/h
```

默认设置：

```text
generations = 10
cases_per_individual = 1
```

### 6.3 `ttc_curriculum`

类型：`ga`

用途：固定流率和速度，只改变 TTC，让策略学习事件紧迫性变化。

场景集合：

```text
flow = current_flow
speed = 90 km/h
TTC = 2.0, 2.5, 3.0, 3.5, 4.0 s
```

默认设置：

```text
generations = 10
cases_per_individual = 5
```

### 6.4 `flow_curriculum`

类型：`ga`

用途：固定 TTC 和速度，只改变邻道交通流率，让策略学习横向可用性变化。

场景集合：

```text
TTC = 3.5 s
speed = 90 km/h
flow = 0, 600, 1200, 1800, 2400 veh/h/lane
```

默认设置：

```text
generations = 10
cases_per_individual = len(flow_levels)
```

### 6.5 `speed_curriculum`

类型：`ga`

用途：固定流率和 TTC，只改变车队速度，让策略学习速度对制动需求和换道时域的影响。

场景集合：

```text
flow = current_flow
TTC = 3.5 s
speed = 80, 90, 100 km/h
```

默认设置：

```text
generations = 10
cases_per_individual = 3
```

### 6.6 `mixed_all_scenarios`

类型：`ga`

用途：在完整训练场景集合中混合训练，降低前面课程阶段的单轴过拟合。

默认设置：

```text
generations = 20
cases_per_individual = min(10, len(cases))
```

这一阶段现在采用“同代共同场景”机制：

```text
每一代先抽取一组 common cases；
同一代内所有 GA 个体都在这组 common cases 上评估；
下一代可以重新抽取新的 common cases。
```

这样同一代内的个体排名是公平的，因为个体之间不再因为抽到不同场景而产生随机排名偏差。

如果该阶段 `full_eval_elites=True` 且 `cases_per_individual < len(cases)`，每一代结束时还会把当代最优个体在该阶段全部 cases 上重新评估，记录 `best_validation_cost`。当前代码中：

```text
mixed_full_eval = len(cases) <= 100
```

因此完整 75 ODD 网格训练时会做每代全量最优验证；如果使用大规模 LHS 样本，例如 400 个 ODD 样本乘以 20 个 seed，默认不会每代全量验证。

### 6.7 `final_validation`

类型：`validation`

用途：用最终最优基因完整跑一遍训练场景集合，生成最终验证成本和曲线。

特点：

```text
generations = 1
cases_per_individual = len(cases)
不进行 GA 进化
```

## 7. GA 训练参数

默认 GA 参数如下：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `population_size` | `40` | 每代个体数 |
| `elite_count` | `2` | 直接保留的精英个体数 |
| `crossover_rate` | `0.8` | 交叉概率 |
| `mutation_rate` | `0.1` | 单个基因变异概率 |
| `patience` | `8` | 连续多少代最优无提升后提前停止 |
| `rng_seed` | `7` | GA 和场景抽样随机种子 |

初始种群构造方式：

```text
1. 如果有上一阶段最优基因，则把它作为种子个体；
2. 如果没有上一阶段最优基因，则使用 default_genes()；
3. 后续个体中约 50% 在种子附近扰动生成；
4. 其余个体在参数边界内均匀随机生成。
```

种子扰动范围：

```text
± 15% gene span
```

变异方式：

```text
每个基因以 mutation_rate 概率变异；
变异幅度为 ± 10% gene span；
变异后裁剪回参数边界。
```

交叉方式：

```text
对两个父代做连续算术交叉：
child_a = alpha * parent_a + (1 - alpha) * parent_b
child_b = alpha * parent_b + (1 - alpha) * parent_a
```

选择方式：

```text
锦标赛选择，候选数最多为 3；
按 fitness 降序选择。
```

适应度函数：

```text
fitness = 1 / (cost + 1e-6)
```

因此 GA 本质上最小化平均 `total_cost`。

## 8. 单个个体如何被评估

对一个 GA 个体，训练调度器执行以下过程：

```text
1. 将 genes 解码成 gfs_params；
2. 为该个体和该场景生成唯一 output_tag；
3. 写入 data_collect_info.json；
4. 启动 opencda.py 运行指定场景；
5. 读取 evaluation_outputs/.../trajectory.csv；
6. 计算 F_safe、J_B、J_L、J_man、total_cost；
7. 将逐 case 结果写入 case_results.csv；
8. 对该个体所有 selected cases 的 total_cost 取平均；
9. 返回 cost 和 fitness 给 GA。
```

如果某个场景已经存在同名输出文件，则会直接读取缓存结果。若场景运行失败，则该 case 成本记为失败惩罚。

失败回合默认：

```text
F_safe = 0
total_cost = 9999.0
```

## 9. GFS 输入特征

当前 GFS 使用 4 个事件级输入：

```text
R_lon
H_risk
C_lon
G_cap
```

历史字段 `C_space` 仍保留，但现在作为 `C_lon` 的兼容别名。

### 9.1 `R_lon`

`R_lon` 表示当前不改变队形时，纵向碰撞风险有多急。

对每辆车，先计算所需制动强度：

```text
a_req,i = delta_v_i^2 / (2 * D_eff,i)
```

其中 `D_eff,i` 是扣除了车辆包络、安全间距和时距项之后的有效可用纵向距离。

然后进行非饱和归一化：

```text
r_i = 1 - exp(-risk_softness * a_req,i / a_max)
```

当前：

```text
risk_softness = 2.0
a_max = 9.0
```

最后：

```text
R_lon = max_i r_i
```

因此 `R_lon` 是车队中最紧迫成员的纵向风险强度。

### 9.2 `H_risk`

`H_risk` 表示车队成员之间风险分布是否不均匀。

当前实现为归一化成员风险 `r_i` 的标准差：

```text
H_risk = clip(std(r_i) / 0.5, 0, 1)
```

如果所有成员风险相近，`H_risk` 较低；如果某些成员显著更危险，`H_risk` 较高。

### 9.3 `C_lon`

`C_lon` 当前表示纵向收缩可替代度，也就是虚拟全收缩相对于名义队形能释放多少额外纵向空间，以及这部分额外空间能覆盖多少纵向空间缺口。

对每辆车计算：

```text
D_req,i  = 在 base_accept_dece 下需要的闭合距离
D_nom,i  = 名义队形下可用距离
D_comp,i = 虚拟全收缩后可用距离

D_gap,i  = max(D_req,i - D_nom,i, 0)
D_gain,i = max(D_comp,i - D_nom,i, 0)
```

再计算单车覆盖率：

```text
C_lon,i = clip(D_gain,i / (D_gap,i + epsilon), 0, 1)
```

如果 `D_gap,i` 接近 0，则表示没有纵向空间缺口；当前实现中只有当 `D_gain,i` 有实际增益时才给 1，否则给 0。

全车聚合方式当前默认为平均值：

```text
C_lon = mean_i C_lon,i
```

代码也支持下分位数聚合 `compression_quantile`，但当前默认没有启用。

### 9.4 `G_cap`

`G_cap` 表示邻道可用性，也就是车队成员是否有可用横向解体空间。

对每辆车，分别检查左、右相邻车道：

```text
left_ok_i
right_ok_i
```

只要左或右有一个方向可行，该车横向可行标志为 1，否则为 0。

车队聚合采用位置加权：

```text
w_i = exp(-eta * i)
G_cap = sum_i normalized(w_i) * lane_ok_i
```

其中 `i=0` 是车队前方成员，`eta` 是 GA 可学习参数。`eta` 越大，越强调前方成员的邻道可用性；`eta` 越小，权重分布越平均。

## 10. 当前模糊系统结构

每个输入变量都使用固定的三角隶属函数：

```text
Low    = triangle(0.0, 0.0, 0.5)
Medium = triangle(0.0, 0.5, 1.0)
High   = triangle(0.5, 1.0, 1.0)
```

当前规则前件、规则数量和隶属函数形状都是人工固定的。GA 只优化三个 Sugeno 后件输出和 `eta`。

当前共有 5 条规则：

| 规则 | 前件 | 后件 |
|---|---|---|
| 1 | `min(R_lon is Low, C_lon is High)` | `high_output` |
| 2 | `min(H_risk is High, G_cap is High)` | `low_output` |
| 3 | `G_cap is Low` | `high_output` |
| 4 | `min(R_lon is High, G_cap is High)` | `medium_output` |
| 5 | `min(R_lon is High, G_cap is Low)` | `high_output` |

推理方式为 0 阶 Sugeno 加权平均：

```text
y* = sum(rule_weight_k * output_k) / sum(rule_weight_k)
```

如果所有规则权重都接近 0，则默认使用 `medium_output`。

规则含义可以解释为：

1. `R_lon` 低且 `C_lon` 高时，风险尚不急且纵向收缩资源充足，因此提高阈值，让 FSM 更愿意用纵向方式处理，避免过早解体。
2. `H_risk` 高且 `G_cap` 高时，成员风险差异明显且邻道有空间，因此降低阈值，让 FSM 更容易触发差异化解体。
3. `G_cap` 低时，邻道不可用，因此提高阈值，避免强行解体，优先纵向减速或等待。
4. `R_lon` 高且 `G_cap` 高时，风险紧急但邻道可用，因此使用中等阈值，保留收缩和解体之间的折中。
5. `R_lon` 高且 `G_cap` 低时，风险紧急且邻道不可用，因此提高阈值，迫使系统尽量依赖纵向制动和收缩。

需要注意的是，当前规则库对输入变量的利用并不完全均衡。`C_lon` 只直接出现在第 1 条规则中，`H_risk` 只直接出现在第 2 条规则中，因此现阶段策略很大程度上仍由 `R_lon` 和 `G_cap` 驱动。这是当前机制的一个明确人工设置边界。

## 11. GFS 如何作用于 FSM

GFS 事件在碰撞风险首次触发时启动。典型触发路径是头车检测到前方 TTC 低于阈值，进入 `leader_front_collision` 分支。

触发后执行：

```text
_start_gfs_event_if_needed(...)
```

该函数会：

```text
1. 构造车队级 GFSEventSnapshot；
2. 计算 R_lon、H_risk、C_lon、G_cap；
3. 调用 GFSRuntimePolicy 输出 d_adt^e；
4. 在 PlatooningManager 中创建共享事件上下文；
5. 将该阈值同步到所有相关车辆的 accept_dece。
```

事件上下文包含：

```text
event_id
threshold
normalized_output
trigger_ttc
source
start_time
end_time
snapshot
```

默认 GFS 事件持续时间：

```text
gfs_event_duration = 30.0 s
```

事件有效期间，`_sync_gfs_state()` 会把：

```text
self.accept_dece = d_adt^e
self.max_dece = d_adt^e
```

如果 GFS 未启用或事件过期，则恢复：

```text
self.accept_dece = base_accept_dece
```

FSM 中最关键的门控函数是：

```text
_deceleration_is_enough(dece_needed)
```

当前逻辑为：

```text
if force_no_lane_change:
    return True
if force_full_dissolution:
    return False
return dece_needed <= accept_dece
```

因此：

```text
较高的 GFS 阈值 -> 更容易判定制动足够 -> 倾向纵向减速/收缩；
较低的 GFS 阈值 -> 更容易判定制动不足 -> 倾向等待换道/解体。
```

## 12. 成本函数

当前训练目标采用两层避撞成本。

第一层先判断是否安全可行：

```text
若 F_safe = 0，则 total_cost = M_fail
若 F_safe = 1，则 total_cost = J_man
```

当前失败惩罚：

```text
M_fail = 9999.0
```

安全可行性当前检查以下内容：

```text
1. 是否存在碰撞标志；
2. debug_dece_needed 是否超过物理制动上限；
3. debug_hazard_gap 或 debug_selected_front_gap 是否低于最小安全间距；
4. 换道状态下横向加速度是否超过执行上限；
5. 换道状态下横向 jerk 是否超过执行上限；
6. 是否没有 CAV 轨迹行。
```

当前物理和舒适参考值：

| 参数 | 值 |
|---|---:|
| `DEFAULT_FAIL_COST` | `9999.0` |
| `DEFAULT_BRAKE_REF` | `9.0` |
| `DEFAULT_LONGITUDINAL_JERK_REF` | `10.0` |
| `DEFAULT_LATERAL_ACCEL_REF` | `3.0` |
| `DEFAULT_LATERAL_JERK_REF` | `10.0` |
| `DEFAULT_BRAKE_TIME_REF` | `18.0 s` |
| `DEFAULT_LANE_CHANGE_TIME_REF` | `2.5 s` |
| `DEFAULT_LANE_CHANGE_COST` | `0.15` |
| `DEFAULT_JERK_WEIGHT` | `0.10` |

第二层只在安全可行时比较机动成本：

```text
J_man = w_B * J_B + w_L * J_L
```

默认：

```text
w_B = 1.0
w_L = 1.0
```

### 12.1 `J_B`

`J_B` 是纵向制动干预成本，衡量实际使用了多少制动资源。

它基于轨迹中每辆 CAV 的速度差分计算纵向加速度：

```text
a_x = delta speed / delta time
b = max(-a_x, 0)
```

成本密度包括制动强度和纵向 jerk：

```text
rho(b / b_ref) + lambda_j * rho(j_x / j_x_ref)
```

默认 `rho` 使用平方损失。只在有效纵向机动窗口累计。当前会排除：

```text
1. debug_gfs_cost_active = False 的行；
2. 已进入 SINGLE 状态的行；
3. 已经近似停车且控制输入为零的保持阶段。
```

归一化分母使用：

```text
vehicle_count * 18.0 s
```

这里的 `18.0 s` 对应当前训练数据窗口 `17.0-35.0 s`，不再使用仿真绝对时间的 `max(time)` 作为分母。

### 12.2 `J_L`

`J_L` 是横向解体机动成本，包括：

```text
1. 是否发生换道的固定成本；
2. 换道状态下横向加速度成本；
3. 换道状态下横向 jerk 成本。
```

只有如下状态被视为横向机动状态：

```text
EMERGENCY_LANE_CHANGING
LEADER_LANE_CHANGING
```

只要某辆车在有效窗口内进入过上述状态，就加一次固定换道成本：

```text
lane_change_cost = 0.15
```

横向动态成本按 `2.5 s` 换道时域归一化。

### 12.3 兼容字段

为了兼容旧的 CSV 和绘图脚本，当前仍保留旧列名：

```text
J_lon = J_B
J_lat_comfort = J_L
J_wait = 0.0
```

`J_wait` 当前不再作为主成本项。

## 13. 训练日志与输出文件

每个训练 run 默认输出到：

```text
data_outputs/gfs/training_runs/<run_id>/
```

主要文件：

| 文件 | 内容 |
|---|---|
| `run_manifest.json` | 本次训练的阶段、case 配置和输出路径 |
| `case_results.csv` | 每个个体在每个 case 上的逐场景结果 |
| `generation_summary.csv` | 每代最优成本、平均成本、平均阈值、最优规则参数 |
| `checkpoint.json` | 最近一次 checkpoint |
| `progress.json` | 最近完成的阶段和全局最优 |
| `checkpoints/<stage>/best_individual.json` | 每个阶段的最优个体 |
| `final_gfs_policy.json` | 可直接写入 YAML 的最终 GFS policy |
| `final_gfs_params.json` | 包含 `gfs_policy` 和 `gfs_gap_eta` 的完整参数 |
| `plots/training_cost_curve.png` | 训练成本曲线 |
| `plots/gfs_output_curve.png` | 平均阈值和归一化输出曲线 |
| `plots/cost_components_curve.png` | 成本分项曲线 |

`case_results.csv` 中关键列包括：

```text
stage
phase
generation
individual_id
case_id
flow
ttc_threshold
speed_kmh
lane_change_time
seed
F_safe
J_B
J_L
J_man
total_cost
avg_gfs_threshold
avg_gfs_output
rule_low
rule_medium
rule_high
eta
genes_json
trajectory_path
```

## 14. 常用训练命令

查看当前场景网格：

```powershell
python scripts\gfs\train_gfs.py --mode emit-grid
```

查看训练计划：

```powershell
python scripts\gfs\train_gfs.py --mode emit-plan
```

完整训练：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id gfs_full_001
```

使用 LHS 抽样训练，例如 400 个 ODD 样本，每个样本 20 个 seed：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --sample-count 400 `
  --seed-count 20 `
  --batch-episodes `
  --batch-timeout-sec 7200 `
  --odd-split train `
  --run-id gfs_lhs400_seed20_train
```

开启 `--batch-episodes` 后，训练调度器不会再为每个 case 单独启动一次 `opencda.py`。它会把同一代需要评估的所有 episode 打包成一个 request，由 `scripts/gfs/batch_episode_runner.py` 在同一个 Python 进程中顺序执行。每个 episode 开始前会清理 CARLA 中残留的 `vehicle.*`、`sensor.*` 和 `walker.*` 动态 actor；每个 episode 结束后仍会清理本回合车辆、SUMO 映射和 OpenCDA 管理对象，然后重新初始化下一回合车辆信息。

batch 模式的中间文件位于：

```text
data_outputs/gfs/training_runs/<run_id>/batch_episodes/<stage>/
```

主要包括：

```text
*.request.json   本批 episode 请求
*.progress.json  已完成、失败和当前正在运行的 episode
*.result.json    本批 episode 结果
episode_info/    每个 episode 独立的 data_collect_info
```

如果 batch 运行中途卡死，可通过 `--batch-timeout-sec` 让调度器停止等待，并清理残留 SUMO/SUMO-GUI 进程。已经完成的 episode 会保留 `trajectory.csv` 和 progress 记录；恢复训练时，调度器重新提交同一个 batch request，runner 会跳过已有输出，从未完成的 episode 继续。当前实现为了避免 SUMO 状态残留，每个 episode 仍重建 SUMO/co-sim 管理器，但会尽量复用已加载的 Town06 world，减少 CARLA 地图重载和 Python 冷启动开销。

为避免中断恢复时误用旧轨迹，训练输出的 `output_tag` 会包含当前基因向量的短哈希。也就是说，即使 stage、generation、individual 和 case 名称相同，只要 genes 不同，就会写到不同的 `trajectory.csv` 目录。这样 checkpoint 恢复或重跑某个 stage 时，不会把旧个体的仿真结果当作新个体结果。

从中断处继续：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id gfs_full_001 `
  --resume
```

只运行某个阶段：

```powershell
python scripts\gfs\train_gfs.py `
  --mode train `
  --run-id gfs_full_001 `
  --resume `
  --stage mixed_all_scenarios `
  --only-stage
```

重新绘图：

```powershell
python scripts\gfs\train_gfs.py `
  --mode plot `
  --run-dir data_outputs\gfs\training_runs\gfs_full_001
```

## 15. 后训练验证

训练完成后，固定最终策略进行验证。入口为：

```powershell
python scripts\gfs\post_training_validation.py
```

当前后训练验证分两类。

第一类是动作机制对比：

```text
full_longitudinal_contraction
full_dissolution
gfs_fsm_combined
```

其中：

```text
full_longitudinal_contraction: force_no_lane_change = True
full_dissolution: force_full_dissolution = True
gfs_fsm_combined: 不强制，使用完整 GFS-FSM
```

第二类是 GFS ablation：

```text
gfs_fsm_combined
fixed_b1p0 ... fixed_b9p0
```

固定阈值默认网格：

```text
1.0, 1.5, 2.0, ..., 9.0
```

在固定阈值策略中：

```text
gfs_enabled = False
accept_dece = 固定 b_tol
FSM 和轨迹规划保持一致
```

当前 oracle 计算方式为：

```text
对每个测试场景，遍历 b_tol 网格；
先筛选 F_safe = 1 的固定阈值策略；
在安全可行策略中选 J_man 最低者作为 b_e*；
比较 GFS 输出对应成本 J_e(b_GFS) 与 J_e(b_e*)。
```

输出指标包括：

```text
output_distance = abs(b_GFS - b_e*)
cost_regret = J_e(b_GFS) - J_e(b_e*)
relative_regret = (J_e(b_GFS) - J_e(b_e*)) /
                  (J_e(b_fixedbest) - J_e(b_e*))
```

`gfs_ablation_oracle.csv` 会额外记录：

```text
gfs_feasible
oracle_feasible
global_fixed_best_feasible
feasible_fixed_count
fixed_feasible_costs_json
```

这样可以区分“GFS 输出确实变化”和“GFS 输出是否接近安全可行网格最优”。

## 16. 当前人工设置的逻辑规则

当前系统中人工设置较多，主要包括以下几类。

### 16.1 模糊隶属函数固定

所有输入变量都固定使用三组三角隶属函数：

```text
Low, Medium, High
```

GA 不优化隶属函数中心、宽度或形状。

### 16.2 规则库固定

当前规则库固定为 5 条，规则前件组合不参与训练。GA 只优化三个后件输出。

这意味着当前训练更像是在调节：

```text
低输出、中输出、高输出分别应该对应多大的阈值倾向
```

而不是完整学习 `R_lon / H_risk / C_lon / G_cap` 到策略边界的复杂非线性映射。

### 16.3 FSM 状态机固定

GFS 只改变 `accept_dece`，不改变 FSM 的状态集合和状态转移结构。

仍由 FSM 决定：

```text
EMERGENCY_DECELERATING
WAITING_LANE_CHANGING
LEADER_LANE_CHANGING
EMERGENCY_LANE_CHANGING
SINGLE
```

### 16.4 横向可行性检查固定

`G_cap` 依赖当前 `lane_change_feasible()` 和 `check_block()`。这些函数根据相邻车道是否存在、目标车道是否被阻挡来判断，不由 GA 学习。

### 16.5 后训练策略开关固定

用于验证的动作机制策略由人工开关构造：

```text
force_no_lane_change
force_full_dissolution
gfs_enabled
accept_dece
dec_algo
```

这些不是 GA 学出来的，而是为了做消融验证和对照实验设置的策略边界。

## 17. 当前机制的局限

第一，可学习自由度仍然较小。当前 GA 只优化 4 个数，规则数量、隶属函数、规则前件和规则权重都固定。

第二，输入变量利用不均衡。`C_lon` 和 `H_risk` 只直接出现在少数规则中，策略可能主要由 `R_lon` 和 `G_cap` 驱动。

第三，当前安全可行性依赖 trajectory CSV 中已有字段。车辆包络重叠、邻道预测包络冲突等更严格判据，需要后续继续补充日志字段后才能完全自动化检查。

第四，`dry-run` 只是命令行和训练流程 smoke test，不代表真实 CARLA/SUMO 物理结果。论文结果应使用真实仿真输出。

第五，b_tol 网格 oracle 是离散参照。如果网格步长较粗，GFS 输出可能落在两个固定阈值之间，出现轻微优于网格 oracle 的结果。因此正式实验中建议使用足够细的 b_tol 网格。

## 18. 一句话总结

当前训练机制可以概括为：

```text
在 Town06 静态障碍物触发的车队避险场景中，
用课程学习加 GA 优化 GFS 的事件级减速度阈值分配参数；
训练成本先硬筛安全可行性，再比较纵向制动和横向解体机动代价；
GFS 输出只改变 FSM 的制动可接受阈值，
最终通过后训练 b_tol 网格 oracle 验证其输出是否接近逐场景安全可行最优。
```

## 19. 主要代码位置

| 内容 | 文件 |
|---|---|
| 训练入口和命令行参数 | `scripts/gfs/train_gfs.py` |
| 场景网格、LHS 抽样和课程学习阶段 | `opencda/core/application/platooning/gfs/training/plan.py` |
| GA 主循环 | `opencda/core/application/platooning/gfs/training/ga_loop.py` |
| 训练调度、同代 common cases、仿真运行 | `opencda/core/application/platooning/gfs/training/scheduler.py` |
| 基因编码和解码 | `opencda/core/application/platooning/gfs/training/parameter_codec.py` |
| 成本和安全可行性计算 | `opencda/core/application/platooning/gfs/training/fitness.py` |
| GFS 输入特征计算 | `opencda/core/application/platooning/gfs/feature_extraction/extractor.py` |
| GFS 模糊规则和阈值输出 | `opencda/core/application/platooning/gfs/policy/runtime.py` |
| FSM 接入 GFS 阈值 | `opencda/core/application/platooning/platoon_behavior_agent.py` |
| 车队级 GFS 事件上下文 | `opencda/core/application/platooning/platooning_manager.py` |
| Town06 场景覆盖和 SUMO 随机扰动 | `opencda/scenario_testing/platoon_split_town06_cosim.py` |
| 后训练动作机制和 b_tol oracle 验证 | `scripts/gfs/post_training_validation.py` |
