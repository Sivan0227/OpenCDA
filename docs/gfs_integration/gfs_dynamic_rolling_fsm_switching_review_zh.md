# GFS 动态滚动与 FSM 可切换状态机制审阅稿

本文档用于审阅拟新增机制。目标是在不立即改代码的前提下，基于当前 GFS 和 FSM 实现，梳理已有逻辑、缺失逻辑、应补充的状态切换规则、建议开关参数和后续验证重点。

## 1. 目标机制

希望新增两个可以开关控制的机制。

第一，GFS 动态滚动。

在一次避险事件激活后，GFS 不再只在事件触发时计算一次，而是每 0.5 s 基于当前车队、障碍物、邻道可用性和车队状态重新构造风险状态，重新输出事件级最大允许减速度 `b_tol` 或 `d_adt^e`。

第二，FSM 可切换状态。

在新的 `b_tol` 基础上，FSM 每一帧都重新判断当前状态是否还合理。车辆不应在进入减速、等待或换道状态后被锁死，而应允许在安全约束下进行如下切换：

```text
减速收缩 -> 继续减速或切换换道
等待换道 -> 继续等待、切回减速、开始换道
换道中   -> 未越过车道线前可切回减速、换另一侧、或退回等待
```

新增机制必须保持可关闭。关闭后应恢复当前一触发一计算、当前 FSM 规则的行为，便于与旧策略做公平对比。

## 2. 当前代码现状

### 2.1 相关文件

当前主要相关代码在以下文件中：

```text
opencda/core/application/platooning/platoon_behavior_agent.py
opencda/core/application/platooning/platooning_manager.py
opencda/core/application/platooning/fsm.py
opencda/core/application/platooning/gfs/feature_extraction/extractor.py
opencda/core/application/platooning/gfs/policy/runtime.py
opencda/core/common/vehicle_manager.py
opencda/scenario_testing/evaluations/evaluate_manager.py
```

### 2.2 当前 GFS 事件机制

当前 GFS 相关初始化位于 `PlatooningBehaviorAgent.__init__()`。

已有配置包括：

```text
gfs_enabled
gfs_output_min
gfs_output_max
gfs_event_duration
gfs_gap_eta
gfs_policy.rule_outputs
```

当前没有如下配置：

```text
gfs_dynamic_rolling_enabled
gfs_roll_period
fsm_dynamic_switch_enabled
fsm_switch_hysteresis
fsm_switch_cooldown
```

当前 GFS 事件由 `_start_gfs_event_if_needed()` 启动。它的关键逻辑是：

```text
如果 gfs_enabled = False：
    使用 base_accept_dece

如果已有 active GFS event：
    直接返回当前 context
    不重新构造 snapshot
    不重新计算 threshold

如果没有 active event：
    构造一次 GFS snapshot
    调用 GFSRuntimePolicy.compute_event_threshold()
    将 threshold 写入 platoon_manager 或本地 context
```

因此，当前 GFS 是事件级一次性决策，不是动态滚动决策。避险事件开始后，即使车队间距、邻道可用性、风险分布发生变化，`R_lon / H_risk / C_lon / G_cap` 和 `b_tol` 也不会自动刷新。

### 2.3 当前 GFS 阈值同步

每帧 `run_step()` 开始时会调用 `_sync_gfs_state()`。

如果 GFS 未启用：

```text
accept_dece = base_accept_dece
max_dece = base_accept_dece
```

如果 GFS 启用且 context active：

```text
accept_dece = context.threshold
max_dece = context.threshold
```

所以当前控制层已经具备“每帧读取当前 context.threshold”的基础。如果未来 context.threshold 被动态刷新，减速控制函数理论上可以使用新的阈值。

但当前问题是：

```text
context.threshold 不会滚动刷新。
FSM 不会在所有紧急状态中统一重判状态。
```

### 2.4 当前 GFS 输入

当前 `_build_gfs_snapshot()` 会构造：

```text
R_lon
H_risk
C_lon / C_space
G_cap
member_risks
required_decels
compression_profile
lane_feasibility_flags
raw_vehicle_states
```

其中：

```text
R_lon：纵向风险强度
H_risk：成员风险异质性
C_lon：纵向收缩可替代度
G_cap：邻道可用能力
```

`G_cap` 依赖每辆车左右邻道是否可用。邻道可用性来自 `lane_change_feasible()`，该函数调用 `check_block()`，主要基于邻道车辆当前位置和当前速度做恒速近似预测，不包含邻道车辆加速度趋势。

### 2.5 当前 FSM 状态

`fsm.py` 中与本机制最相关的状态包括：

```text
LEADING_MODE
MAINTINING
EMERGENCY_DECELERATING
WAITING_LANE_CHANGING
LEADER_LANE_CHANGING
EMERGENCY_LANE_CHANGING
LANE_CHANGING_FINISH
SINGLE
```

其中：

```text
EMERGENCY_DECELERATING：紧急减速或纵向收缩
WAITING_LANE_CHANGING：等待邻道窗口，同时仍执行安全减速
LEADER_LANE_CHANGING：头车紧急解体换道
EMERGENCY_LANE_CHANGING：非头车紧急解体换道
SINGLE：完成解体后脱离车队
```

`platooning_plugin.set_platoon()` 目前会保护紧急状态。车辆处于以下状态时，不会被普通编队维护逻辑覆盖为 `LEADING_MODE` 或 `MAINTINING`：

```text
EMERGENCY_DECELERATING
WAITING_LANE_CHANGING
LEADER_LANE_CHANGING
EMERGENCY_LANE_CHANGING
SINGLE
```

这一点对动态 FSM 是有利的，因为紧急状态不会被普通编队更新意外抹掉。

### 2.6 当前减速是否足够的判据

当前统一判据是 `_deceleration_is_enough(dece_needed)`：

```text
如果 force_no_lane_change = True：
    总是认为减速足够

如果 force_full_dissolution = True：
    总是认为减速不足

否则：
    dece_needed <= accept_dece
```

这里 `accept_dece` 会由 GFS threshold 覆盖。因此从机制上讲，`b_tol` 越大，越容易判定减速足够，FSM 越倾向减速收缩或等待；`b_tol` 越小，越容易判定减速不足，FSM 越倾向换道或解体。

### 2.7 当前状态切换逻辑

当前 `run_step()` 前半段包含一大段紧急 FSM 判断。简化后可以理解为：

```text
LEADING_MODE + 前方碰撞风险：
    启动 GFS event
    计算 dece_needed
    若减速不足 -> LEADER_LANE_CHANGING
    若减速足够 -> EMERGENCY_DECELERATING

MAINTINING + 前车正在换道或前方有危险：
    计算 dece_needed
    若减速不足 -> EMERGENCY_LANE_CHANGING
    若减速足够 -> EMERGENCY_DECELERATING

EMERGENCY_DECELERATING：
    如果新的危险仍存在：
        若减速不足 -> lane changing
        若减速足够 -> 继续 decelerating
    如果危险解除：
        根据头车或前车状态恢复 LEADING_MODE / MAINTINING

EMERGENCY_LANE_CHANGING / LEADER_LANE_CHANGING / WAITING_LANE_CHANGING：
    进入 run_step_emergency_changing()
```

因此，当前 `EMERGENCY_DECELERATING` 状态已经具备部分“每帧重判是否需要换道”的逻辑。只要 `accept_dece` 每帧更新，它可以利用新的阈值进行一部分动态切换。

但当前 `WAITING_LANE_CHANGING` 和 `LANE_CHANGING` 的动态重判明显不足。

### 2.8 当前等待与换道动作逻辑

`run_step_emergency_changing()` 同时处理：

```text
LEADER_LANE_CHANGING
EMERGENCY_LANE_CHANGING
WAITING_LANE_CHANGING
```

当前逻辑大致为：

```text
如果 vehicle_manager.lane_choice 已经存在：
    认为已经选定换道方向
    持续沿该方向设置或跟踪目标车道
    若到达目标车道且稳定若干帧 -> LANE_CHANGING_FINISH
    否则继续换道

如果 lane_choice 为空：
    如果前车状态或前车位置不允许本车启动换道：
        返回 WAITING_LANE_CHANGING
    否则检查左右邻道：
        单侧可用 -> 选择该侧
        双侧可用 -> 按 platoon_manager.lane_choice 交替选择
        双侧不可用 -> WAITING_LANE_CHANGING
```

等待状态下，如果返回 `WAITING_LANE_CHANGING`，外层会设置车辆状态为等待，并调用 `run_step_emergency_deceleration()`，所以等待期间并不是完全不控制，而是“等待邻道窗口 + 继续纵向减速兜底”。

当前缺口是：

```text
等待状态不会根据新的 b_tol 主动切回 EMERGENCY_DECELERATING。
换道状态不会在未越线前根据新的 b_tol 主动切回 EMERGENCY_DECELERATING。
换道状态一旦选定 lane_choice，基本不重新检查当前方向是否仍可用。
换道状态一旦选定 lane_choice，不会尝试切换到另一侧。
如果两侧都不可用，已选定换道状态不会主动退回 WAITING_LANE_CHANGING。
```

## 3. 新机制总体设计原则

### 3.1 两个开关分离

建议至少设置两个独立开关：

```text
gfs_dynamic_rolling_enabled: true / false
fsm_dynamic_switch_enabled: true / false
```

原因是两者作用不同。

`gfs_dynamic_rolling_enabled` 只决定事件激活后是否每 0.5 s 重新计算 `b_tol`。

`fsm_dynamic_switch_enabled` 决定是否允许车辆在紧急事件中途，根据新的 `b_tol` 和新的邻道状态重新切换 FSM 状态。

这样可以形成四种实验组合：

```text
旧机制：GFS 不滚动，FSM 不增强
仅滚动 GFS：GFS 更新阈值，但 FSM 切换仍按现有逻辑
仅动态 FSM：阈值不滚动，但每帧允许更完整的状态重判
完整机制：GFS 滚动 + FSM 动态重判
```

这对消融验证很重要。

### 3.2 关闭后必须等价于当前行为

当新增开关关闭时，必须保持：

```text
GFS 事件只在触发时计算一次。
active context 存在时 _start_gfs_event_if_needed() 仍直接返回。
run_step_emergency_changing() 不做新增的切回减速、换另一侧、退回等待逻辑。
日志字段可以为空，但不能改变控制行为。
```

### 3.3 GFS 更新频率低于 FSM 重判频率

建议：

```text
GFS refresh period = 0.5 s
FSM dynamic reconsider = 每一帧
```

原因是 GFS snapshot 构造需要遍历车队成员和邻道可行性，计算成本高于简单状态判断。FSM 每帧可以读取最近一次 GFS 输出的 `b_tol`，再结合当前障碍物和邻道状态做局部切换。

### 3.4 状态切换必须有滞回和冷却

如果直接用：

```text
dece_needed <= b_tol
```

每帧切换，容易在临界值附近出现反复横跳。例如：

```text
WAITING -> DECELERATING -> WAITING -> DECELERATING
```

建议增加：

```text
fsm_decel_hysteresis = 0.2 m/s^2
fsm_switch_cooldown = 0.2 到 0.5 s
```

可采用两个阈值：

```text
从减速切向换道：dece_needed > b_tol + margin
从等待/换道切回减速：dece_needed <= b_tol - margin
```

安全兜底例外。如果当前状态明显不可行，例如目标邻道突然不可用且尚未越线，可以绕过冷却，立即退回等待或切换另一侧。

## 4. GFS 动态滚动需要补充的逻辑

### 4.1 扩展 GFS event context

当前 context 只有：

```text
active
event_id
threshold
normalized_output
trigger_ttc
source
start_time
end_time
snapshot
```

建议增加：

```text
update_seq
last_update_time
next_update_time
last_threshold
threshold_delta
rolling_enabled
refresh_source
hazard_loc
hazard_spd
hazard_box
hazard_source
threshold_history
feature_history
```

其中：

```text
event_id：一次避险事件内保持不变
update_seq：同一事件内每次 GFS 刷新递增
last_update_time：最近一次刷新时刻
threshold_delta：新旧 b_tol 差值
```

不建议每 0.5 s 刷新都创建新的 `event_id`。否则后处理时很难判断这是同一次避险事件中的滚动更新，还是多个事件。

### 4.2 新增 refresh 入口

建议把当前 `_start_gfs_event_if_needed()` 拆成两个概念：

```text
start_gfs_event_if_needed()
refresh_gfs_event_if_due()
```

或者保留原函数名，但内部明确分支：

```text
如果没有 active event：
    start

如果已有 active event 且 rolling 关闭：
    return context

如果已有 active event 且 rolling 开启：
    如果 current_time - last_update_time >= gfs_roll_period：
        rebuild snapshot
        recompute threshold
        update context
    否则：
        return context
```

默认参数建议：

```text
gfs_dynamic_rolling_enabled: false
gfs_roll_period: 0.5
```

如果论文实验要启用新机制，再在对应实验配置中打开。

### 4.3 只允许一个车辆刷新共享 context

当前车队共享 GFS context 存在 `PlatooningManager` 中。每个车辆的 `run_step()` 都会调用 `_sync_gfs_state()`。如果直接让所有车辆都刷新 GFS，会产生重复刷新和顺序依赖。

建议规则：

```text
只有 platoon leader 或本帧第一个进入刷新逻辑的车辆可以更新 manager context。
其他成员只读取 manager context。
```

更稳的方式是把刷新函数放到 `PlatooningManager` 层，由 manager 维护：

```text
last_update_time
update_seq
active_hazard
threshold
snapshot
```

车辆 agent 负责提供 snapshot 构造能力，但最终是否刷新由 manager 判断。

### 4.4 需要统一危险目标选择器

当前 GFS start 主要在：

```text
LEADING_MODE + emergency_collision_status
```

触发。其他状态中，车辆可能通过以下来源获得危险目标：

```text
leader_front_collision.nearest_veh_info
vehicle_manager.informed 中继的 obstacle_veh_loc / spd / box
check_stopping_vehicle()
_consume_emergency_obstacle_memory()
front_vehicle_manager 当前状态和位置
```

如果要动态滚动，不能每个状态自己临时决定 hazard。需要新增统一接口，例如：

```text
select_active_gfs_hazard(status, leader_front_collision)
```

它返回：

```text
has_hazard
hazard_loc
hazard_spd
hazard_box
hazard_source
```

推荐优先级：

```text
1. 当前 safety_manager / leader_front_collision 中仍存在的真实非 CAV 障碍物
2. 当前 vehicle_manager.informed 中继的障碍物
3. check_stopping_vehicle() 重新扫描得到的障碍物
4. emergency obstacle memory 中短时保留的障碍物
5. 对 follower 而言，必要时以前车为局部纵向约束
```

这样 GFS refresh 和 FSM 重判使用同一个危险目标，避免出现“GFS 根据旧障碍物刷新，FSM 根据新前车切换”的不一致。

### 4.5 需要决定事件何时结束

当前事件通过 `gfs_event_duration` 到期释放，默认 30 s。

动态滚动后建议保留时间上限，但增加安全结束条件：

```text
所有成员不再处于紧急状态
所有成员完成解体进入 SINGLE 或恢复 LEADING_MODE / MAINTINING
危险目标不存在并持续若干帧
超过 gfs_event_duration
```

其中“危险目标不存在”也需要滞回，例如连续 0.5 s 或 1.0 s 没有 hazard 后才结束，避免检测闪烁导致事件反复开关。

## 5. FSM 每帧动态重判需要补充的公共逻辑

建议新增一个统一的动态重判入口，而不是把逻辑散落到多个 if 分支中。

例如概念上可以是：

```text
_dynamic_reconsider_emergency_state(
    status,
    leader_front_collision,
    current_b_tol,
)
```

它只负责输出建议状态和原因：

```text
recommended_status
recommended_lane_choice
recommended_reason
dece_needed
lane_options
```

真正的动作执行仍由现有：

```text
run_step_emergency_deceleration()
run_step_emergency_changing()
lane_changing_finish_manager()
```

负责。

### 5.1 公共判断量

每帧动态重判至少需要以下量：

```text
current_status
current_b_tol
dece_needed
has_hazard
left_feasible
right_feasible
current_lane_choice
current_lane_choice_feasible
front_order_clear
has_crossed_lane_line
lane_change_committed
cooldown_satisfied
```

其中：

```text
dece_needed = calcu_decele(active_hazard)
left_feasible / right_feasible = lane_change_feasible()
front_order_clear = 前车是否已经换道或已经脱离，不会阻塞本车启动
```

### 5.2 未越线与已提交换道的判定

用户要求“换道状态在没有越过车道线时可以重判”。因此必须定义未越线。

当前代码已有以下变量：

```text
_lc_tail_origin_lane_id
_lc_target_lane_id
_lc_target_lane_locked
_lc_destination_set
_lc_finish_stable_count
vehicle_manager.lane_choice
```

建议定义：

```text
origin_lane_id = _lc_tail_origin_lane_id
target_lane_id = _lc_target_lane_id
ego_lane_id = get_ego_waypoint().lane_id
```

可中止换道条件：

```text
ego_lane_id == origin_lane_id
且 _lc_target_lane_locked = False
且 lateral_offset_from_origin_center < lane_change_abort_offset
```

建议参数：

```text
lane_change_abort_offset = 0.5 到 0.8 m
```

一旦满足以下任一条件，应认为已进入换道提交阶段，不再随意切回减速或换另一侧：

```text
ego_lane_id != origin_lane_id
或 _lc_target_lane_locked = True
或 lateral_offset_from_origin_center >= lane_change_commit_offset
```

建议参数：

```text
lane_change_commit_offset = 1.2 到 1.5 m
```

这可以避免车辆已经明显横向偏移后突然反向回原车道，造成轨迹不连续。

## 6. 各状态需要补充的逻辑

### 6.1 LEADING_MODE

现有逻辑：

```text
如果头车前方有碰撞风险：
    启动 GFS event
    计算 dece_needed
    减速不足 -> LEADER_LANE_CHANGING
    减速足够 -> EMERGENCY_DECELERATING
```

需要补充：

```text
如果 gfs_dynamic_rolling_enabled 开启：
    启动事件后记录 update_seq = 0
    记录 active hazard
    后续不再只依赖首次 obstacle
```

该状态本身不需要复杂反向切换，因为它是事件入口。

### 6.2 MAINTINING

现有逻辑：

```text
如果前车正在换道，或本车检测到前方危险：
    计算 dece_needed
    减速不足 -> EMERGENCY_LANE_CHANGING
    减速足够 -> EMERGENCY_DECELERATING
```

需要补充：

```text
如果当前没有 active GFS event，但 follower 先检测到危险：
    应允许启动或请求启动 GFS event
```

目前 GFS event 主要由头车前方风险启动。若存在局部 follower 风险，而 leader 没有先触发事件，则 follower 可能只使用 base_accept_dece。动态机制最好统一由 manager 接收任一成员上报的 active hazard。

### 6.3 EMERGENCY_DECELERATING

现有逻辑已经会在部分分支中重新计算危险和 `dece_needed`，并根据 `_deceleration_is_enough()` 决定是否转向换道。

需要补充的完整逻辑：

```text
每帧：
    1. 获取最新 b_tol
    2. 选择当前 active hazard
    3. 重新计算 dece_needed
    4. 如果无 hazard 且恢复条件满足：
           leader -> LEADING_MODE
           follower -> MAINTINING
    5. 如果 dece_needed <= b_tol - margin：
           保持 EMERGENCY_DECELERATING
           减速控制使用新的 b_tol 限幅
    6. 如果 dece_needed > b_tol + margin：
           检查左右邻道和前车顺序约束
           若可换道 -> LEADER_LANE_CHANGING 或 EMERGENCY_LANE_CHANGING
           若不可换道 -> WAITING_LANE_CHANGING
```

注意：如果切到 `WAITING_LANE_CHANGING`，仍应继续调用减速控制作为安全兜底。

### 6.4 WAITING_LANE_CHANGING

这是当前最需要补的状态之一。

当前逻辑：

```text
等待状态进入 run_step_emergency_changing()
如果邻道仍不可用或前车顺序不允许：
    返回 WAITING_LANE_CHANGING
    外层继续执行 run_step_emergency_deceleration()
如果邻道可用：
    开始换道
```

当前缺失：

```text
没有根据新的 b_tol 判断是否已经可以不换道、改回减速收缩。
```

建议补充：

```text
每帧：
    1. 获取最新 b_tol
    2. 获取当前 active hazard
    3. 重新计算 dece_needed
    4. 如果无 hazard：
           恢复 LEADING_MODE 或 MAINTINING
    5. 如果 dece_needed <= b_tol - margin：
           清空 lane_choice
           清空待换道 destination/session
           切换 EMERGENCY_DECELERATING
           使用新的 b_tol 继续纵向收缩或减速
    6. 如果 dece_needed > b_tol + margin：
           检查左右邻道
           若某侧可用且前车顺序允许：
               切换 LEADER_LANE_CHANGING 或 EMERGENCY_LANE_CHANGING
           若两侧不可用或顺序不允许：
               保持 WAITING_LANE_CHANGING
               继续执行纵向减速兜底
```

等待状态下不能因为邻道可用就必然换道。应该先判断新的 `b_tol` 是否已经允许纵向避险。如果新的阈值足够高，或风险已经下降，等待状态应允许退回减速收缩。

#### 6.4.1 动态等待中的重新选择车道

动态机制中，`WAITING_LANE_CHANGING` 必须具备重新选择换道方向的能力。等待状态不应被上一次尝试的 `lane_choice` 绑定，否则车辆可能因为旧方向曾经可用而持续等待旧方向，即使另一侧已经出现更安全的窗口。

建议将等待状态中的方向选择设计为“候选评估”和“执行锁定”两层。

第一层是候选评估。只要车辆处于 `WAITING_LANE_CHANGING`，且新的 `b_tol` 仍不足以支持纵向减速避撞，就每帧重新评估左右两个候选方向：

```text
left_candidate
right_candidate
```

每个候选方向至少检查：

```text
1. 对应相邻车道是否存在
2. lane_change_feasible(direction) 是否为真
3. 目标车道前车预测包络是否无冲突
4. 目标车道后车预测包络是否无冲突
5. 对 follower 而言，前车顺序约束是否满足
6. 使用固定首次换道时间 emgc_lc_time 时，换道轨迹是否无冲突
```

这里要强调：等待状态下重新选择方向时，首次换道时间仍然固定为 `emgc_lc_time`。不能在等待阶段为了让候选方向可行而缩短换道时间。缩短换道时间只允许用于“已经开始换道、已经越过车道线、且突发风险出现”的应急重规划。

第二层是执行锁定。等待状态可以每帧计算左右候选分数，但只有在决定真正启动换道时，才写入：

```text
vehicle_manager.lane_choice
_lc_target_lane_id
_lc_destination_set
set_destination()
```

也就是说，等待阶段可以记录一个临时变量，例如：

```text
debug_waiting_preferred_direction
```

但不应提前设置正式 `lane_choice`。正式 `lane_choice` 一旦写入，就意味着车辆进入换道执行阶段。

候选方向选择建议采用安全优先的排序：

```text
1. 先筛掉不可行方向
2. 若只有一个方向可行，选择该方向
3. 若左右都可行，优先选择预测安全裕度更大的方向
4. 若安全裕度接近，再沿用 platoon_manager.lane_choice 的交替偏好
5. 若仍相同，优先保持上一帧 waiting preferred direction，避免左右抖动
```

安全裕度可以由目标车道前后车预测最小间距构成，例如：

```text
score(direction) =
    min_gap_front(direction)
  + min_gap_rear(direction)
  - conflict_risk_penalty(direction)
  - direction_switch_penalty(direction)
```

该分数不需要作为学习目标，只用于等待状态下的专家式方向选择。

为了防止等待状态中左右方向每帧抖动，建议增加轻量滞回：

```text
waiting_direction_confirm_time = 0.2 s
waiting_direction_switch_margin = 0.5 m
```

含义是：如果当前首选方向仍然可行，另一方向只有在安全裕度明显更高时才替换它；如果当前首选方向已经不可行，则立即重新选择。

因此，动态等待状态的完整逻辑应为：

```text
WAITING_LANE_CHANGING:
    更新 GFS threshold
    计算 dece_needed

    如果 dece_needed <= b_tol - margin:
        清空等待候选方向
        切回 EMERGENCY_DECELERATING

    否则:
        清空正式 lane_choice
        重新评估 left_candidate / right_candidate

        如果无方向可行:
            保持 WAITING_LANE_CHANGING
            继续纵向减速兜底

        如果存在可行方向且满足确认时间或安全裕度优势:
            写入 lane_choice 和 destination
            切换 LEADER_LANE_CHANGING 或 EMERGENCY_LANE_CHANGING
```

这样等待状态既可以重新选择换道方向，又不会在尚未真正启动换道前把车辆绑定到某个旧方向。

### 6.5 LEADER_LANE_CHANGING

这是头车解体换道状态。

当前逻辑：

```text
如果 lane_choice 已经存在：
    基本持续执行该方向换道
    到达目标车道后 finish -> SINGLE

如果 lane_choice 不存在：
    选择左右邻道
    如果都不可用 -> WAITING_LANE_CHANGING
```

需要补充：

```text
换道未越线前，每帧重新判断：
    1. 新 b_tol 下是否可以通过减速避撞
    2. 当前换道方向是否仍可用
    3. 另一侧是否更可用
```

建议规则：

```text
如果未越线且 dece_needed <= b_tol - margin：
    中止换道计划
    清空 lane_choice
    重置 lane-change session
    切换 EMERGENCY_DECELERATING

如果未越线且当前方向不可用：
    检查另一侧
    如果另一侧可用：
        切换 lane_choice 到另一侧
        重新 set_destination()
    如果另一侧也不可用：
        清空 lane_choice
        切换 WAITING_LANE_CHANGING
        同时执行减速兜底

如果已越线或已提交：
    不再切回减速或换另一侧
    继续完成换道
```

### 6.6 EMERGENCY_LANE_CHANGING

这是非头车解体换道状态。

逻辑与 `LEADER_LANE_CHANGING` 类似，但还必须考虑前车顺序。

需要补充：

```text
如果未越线且前车尚未清空目标空间：
    保持或退回 WAITING_LANE_CHANGING

如果未越线且新的 b_tol 足够：
    切回 EMERGENCY_DECELERATING

如果未越线且当前方向不可用：
    先检查前车顺序是否允许本车启动另一侧换道
    再检查另一侧是否可用
    可用则换方向，不可用则 WAITING_LANE_CHANGING

如果已越线或已提交：
    继续完成当前换道，不做反向切换
```

需要特别注意：非头车不能只看自身左右邻道，还要看前车是否正在同车道附近换道。当前 `run_step_emergency_changing()` 已经有：

```text
lane_change_wait_front_status
lane_change_wait_front_clear_lane
```

这两个顺序约束必须保留，并纳入动态重判。

#### 6.6.1 已越线后的突发冲突与换道时间压缩

还需要增加一个区别于“未越线可撤销”的机制：当前方向原本满足无冲突换道条件，车辆已经开始执行换道，但在执行过程中实时监测到目标车道出现突发碰撞风险。

此时分两类处理。

第一类，车辆尚未越过车道线。

这说明换道尚未提交，应取消当前换道尝试，清空 `lane_choice` 和换道会话，回到 `WAITING_LANE_CHANGING`，同时继续纵向减速兜底。下一帧等待状态会重新评估左右方向，而不是继续被旧方向绑定。

第二类，车辆已经越过车道线。

这说明换道已进入 committed 阶段，不建议简单反向撤销，也不建议直接切换到另一侧。此时应在当前目标方向上做应急轨迹重规划。

应急重规划的关键是：首次换道规划不能改变换道时间，只有已经换道并且已经越过车道线后，才允许为了避免突发碰撞风险缩短换道时间。

推荐逻辑如下：

```text
1. 保持当前目标车道方向不变
2. 基于当前车辆位置、速度、横向偏移、航向角重新生成轨迹
3. 先尝试原剩余换道时间或名义 emgc_lc_time 对应的平滑轨迹
4. 如果预测存在冲突，再逐步缩短换道完成时间
5. 换道时间最短不得小于 1.0 s
6. 选择满足无碰撞约束的最长可行时间
7. 如果缩短到 1.0 s 仍不可行，则认为当前目标车道不能安全接纳，回到 WAITING_LANE_CHANGING
```

选择“最长可行时间”是为了避免不必要的横向加速度和横向 jerk。缩短换道时间是已越线后的应急自由度，不是常规策略变量。

当前代码并没有独立的“目标车道前后都不安全”规则。它实际表达为目标车道候选轨迹的预测包络检查失败：只要 `check_block()` 或动态候选评估认为该目标轨迹不可行，就不应继续强行推进换道。

因此在最终逻辑中不需要把“前后都不安全”写成一个并列策略，只需要保留统一失败出口：

```text
若目标车道前后预测包络约束下不存在任何可行轨迹，
包括缩短换道时间到 1.0 s 后仍不可行，
则放弃当前 committed 重规划尝试，进入 WAITING_LANE_CHANGING。
```

这里的 `WAITING_LANE_CHANGING` 表示车辆不再继续推进当前目标车道轨迹，而是执行纵向减速兜底，并等待下一次可行横向窗口。后续实现时需要进一步明确等待状态下的横向保持轨迹，例如保持当前横向位置、停止进一步横向侵入，或以低横向速度向最近安全车道中心收敛。

### 6.7 SINGLE

完成换道后车辆进入 `SINGLE`。当前代码会：

```text
set_platoon_status(FSM.SINGLE)
记录 single start time
清空 lane_choice
重设 destination 到当前车道
关闭 SINGLE 状态下的主动超车
```

建议动态 FSM 不要让 `SINGLE` 自动切回紧急车队状态。`SINGLE` 是解体完成后的终态，应保持当前逻辑。

如果未来要考虑重新加入车队，应该作为单独机制，不应混在本次避险动态切换里。

## 7. 需要新增或调整的函数

以下是后续实现时建议补充的逻辑单元。

### 7.1 GFS 相关

建议新增或调整：

```text
PlatooningManager.refresh_gfs_event(...)
PlatooningManager.should_refresh_gfs_event(current_time)
PlatooningManager.update_gfs_event_context(...)
PlatooningBehaviorAgent._refresh_gfs_event_if_due(...)
PlatooningBehaviorAgent._select_active_gfs_hazard(...)
```

`begin_gfs_event()` 保持用于新事件启动。刷新同一事件时不建议调用 `begin_gfs_event()` 递增 `event_id`，而应调用新的 update/refresh 函数。

### 7.2 FSM 相关

建议新增：

```text
_dynamic_reconsider_emergency_state(...)
_evaluate_current_deceleration_feasibility(...)
_evaluate_lane_options(...)
_score_waiting_lane_candidates(...)
_lane_change_abort_allowed(...)
_lane_change_committed(...)
_lane_change_replan_needed(...)
_replan_committed_lane_change(...)
_reset_lane_change_session_for_dynamic_switch(...)
_switch_lane_choice_during_dynamic_lc(...)
```

其中 `_reset_lane_change_session_for_dynamic_switch()` 至少要处理：

```text
vehicle_manager.lane_choice = None
_lc_destination_set = False
_lc_target_lane_id = None
_lc_target_lane_locked = False
_lc_finish_stable_count = 0
必要时重新 set_destination() 回当前车道前方
```

否则车辆虽然状态切回了减速，但 local planner 可能仍然沿旧换道 destination 继续横向偏移。

### 7.3 日志相关

当前日志已有：

```text
debug_gfs_threshold
debug_gfs_normalized_output
debug_gfs_r_lon
debug_gfs_h_risk
debug_gfs_c_lon
debug_gfs_g_cap
debug_status_before
debug_status_after
debug_reason
debug_dece_needed
left_block
right_block
lane_choice
```

建议新增：

```text
debug_gfs_update_seq
debug_gfs_last_update_time
debug_gfs_threshold_prev
debug_gfs_threshold_delta
debug_gfs_refresh_due
debug_gfs_refresh_source
debug_fsm_dynamic_enabled
debug_fsm_dynamic_candidate
debug_fsm_dynamic_reason
debug_fsm_dynamic_suppressed_reason
debug_lc_abort_allowed
debug_lc_committed
debug_lc_current_direction_feasible
debug_lc_alternative_direction
```

这些字段对后续验证非常关键。否则只能看到状态结果，看不到为什么切或为什么没切。

## 8. 建议配置项

建议在 `platoon_base` 中增加：

```yaml
gfs_dynamic_rolling_enabled: false
gfs_roll_period: 0.5

fsm_dynamic_switch_enabled: false
fsm_dynamic_switch_cooldown: 0.3
fsm_dynamic_decel_hysteresis: 0.2

fsm_dynamic_abort_lane_change_enabled: true
fsm_lane_change_abort_offset: 0.7
fsm_lane_change_commit_offset: 1.3

gfs_event_end_no_hazard_hold_time: 1.0
```

默认建议全部关闭或只关闭两个主开关：

```text
gfs_dynamic_rolling_enabled = false
fsm_dynamic_switch_enabled = false
```

这样当前已有实验不会被新逻辑影响。

## 9. 推荐的每帧执行顺序

建议未来实现后，每帧顺序改为：

```text
1. 更新 sim_time、debug 初始字段

2. 选择或更新 active hazard

3. 如果没有 active GFS event 且检测到避险触发：
       start GFS event

4. 如果 active GFS event 且 rolling 开启且到达 0.5 s：
       refresh GFS snapshot 和 threshold

5. _sync_gfs_state()
       将最新 threshold 写入 accept_dece / max_dece

6. 如果 fsm_dynamic_switch_enabled：
       对当前紧急状态做动态重判
       必要时更新 FSM 状态和 lane_choice

7. 执行动作函数：
       EMERGENCY_DECELERATING -> run_step_emergency_deceleration()
       WAITING_LANE_CHANGING  -> run_step_emergency_changing() 或 decel fallback
       LANE_CHANGING          -> run_step_emergency_changing()

8. 写入 debug 字段
```

关键点是：GFS refresh 必须发生在 FSM 重判之前，否则 FSM 本帧仍然使用旧阈值。

## 10. 状态切换表

建议最终逻辑表如下。

| 当前状态 | 条件 | 下一状态 | 动作 |
| --- | --- | --- | --- |
| `EMERGENCY_DECELERATING` | `dece_needed <= b_tol - margin` | 保持 `EMERGENCY_DECELERATING` | 用新 `b_tol` 限幅减速 |
| `EMERGENCY_DECELERATING` | `dece_needed > b_tol + margin` 且邻道可用 | `LEADER_LANE_CHANGING` 或 `EMERGENCY_LANE_CHANGING` | 选择方向并换道 |
| `EMERGENCY_DECELERATING` | `dece_needed > b_tol + margin` 且邻道不可用 | `WAITING_LANE_CHANGING` | 等待并继续减速兜底 |
| `WAITING_LANE_CHANGING` | `dece_needed <= b_tol - margin` | `EMERGENCY_DECELERATING` | 放弃等待，清空换道会话，继续减速 |
| `WAITING_LANE_CHANGING` | `dece_needed > b_tol + margin` 且邻道可用且顺序允许 | lane changing | 开始换道 |
| `WAITING_LANE_CHANGING` | `dece_needed > b_tol + margin` 且邻道不可用或顺序不允许 | 保持 `WAITING_LANE_CHANGING` | 继续等待并减速兜底 |
| `LEADER_LANE_CHANGING` | 未越线且 `dece_needed <= b_tol - margin` | `EMERGENCY_DECELERATING` | 中止换道，回到纵向避险 |
| `LEADER_LANE_CHANGING` | 未越线且当前方向不可用且另一侧可用 | `LEADER_LANE_CHANGING` | 改换另一侧 |
| `LEADER_LANE_CHANGING` | 未越线且两侧不可用 | `WAITING_LANE_CHANGING` | 放弃当前换道计划，等待 |
| `LEADER_LANE_CHANGING` | 已越线或已提交 | 保持 `LEADER_LANE_CHANGING` | 继续完成换道 |
| `EMERGENCY_LANE_CHANGING` | 未越线且 `dece_needed <= b_tol - margin` | `EMERGENCY_DECELERATING` | 中止换道，回到纵向避险 |
| `EMERGENCY_LANE_CHANGING` | 未越线且当前方向不可用且另一侧可用且顺序允许 | `EMERGENCY_LANE_CHANGING` | 改换另一侧 |
| `EMERGENCY_LANE_CHANGING` | 未越线且两侧不可用或顺序不允许 | `WAITING_LANE_CHANGING` | 等待并减速兜底 |
| `EMERGENCY_LANE_CHANGING` | 已越线或已提交 | 保持 `EMERGENCY_LANE_CHANGING` | 继续完成换道 |
| 任一紧急状态 | 无 hazard 且恢复保持时间满足 | `LEADING_MODE` 或 `MAINTINING` | 恢复编队状态 |
| `SINGLE` | 任意 | 保持 `SINGLE` | 不自动回到车队避险 FSM |

## 11. 当前实现中容易遗漏的边界点

### 11.1 换道 destination 必须重置

如果车辆已经调用过 `set_destination()` 开始换道，仅仅把 FSM 状态改回 `EMERGENCY_DECELERATING` 不够。local planner 可能仍保留旧目标车道路径。

所以从换道切回减速或等待时必须：

```text
清空 lane_choice
清空 _lc_target_lane_id
清空 _lc_destination_set
重新设置 destination 到当前车道前方
清空 planner history 或 clean_history
```

### 11.2 platoon_manager.lane_choice 与 vehicle_manager.lane_choice 要一致

当前 `platoon_manager.lane_choice` 用于左右交替选择，`vehicle_manager.lane_choice` 用于单车当前方向。动态切换方向时，不能只改车辆方向，也要考虑 platoon_manager 的下一次偏好，否则后车可能按旧方向交替逻辑走。

### 11.3 前车顺序约束不能丢

非头车开始换道前，当前代码会检查：

```text
front_status 是否处于换道或 SINGLE
front_lane_id 是否还与本车同车道
front_yaw_abs 和 front_center_offset 是否表示前车还未清空
```

动态 FSM 也必须保留这些顺序约束。否则后车可能在前车尚未清空车道时提前换道，造成车队内部横向冲突。

### 11.4 等待状态必须继续减速

`WAITING_LANE_CHANGING` 不是空等。当前外层会在等待时调用 `run_step_emergency_deceleration()`。动态机制不能因为等待状态重构而丢掉这个纵向安全兜底。

### 11.5 GFS 刷新使用的危险目标必须统一

如果 GFS refresh 用的是 leader 的旧障碍物，而 FSM 判断用的是 follower 当前前车，则 `b_tol` 与 `dece_needed` 不一致。必须引入统一 active hazard。

### 11.6 切换不能覆盖 SINGLE

完成换道进入 `SINGLE` 后，应保持脱离状态。不要因为 GFS event 仍 active 而把车辆重新拉回 `EMERGENCY_DECELERATING` 或 `WAITING_LANE_CHANGING`。

### 11.7 注意速度单位

当前代码中：

```text
agent._ego_speed 通常是 km/h
CARLA vehicle.get_velocity().x 通常是 m/s
GFS feature 中 ego_speed 使用 m/s
calcu_decele() 中 front_spd 期望与 ego_speed/3.6 一致，即 m/s
```

动态机制应统一 hazard speed 单位。建议所有 GFS 和 `calcu_decele()` 输入都使用 m/s，并在日志字段名或 helper 中明确。

## 12. 建议验证机制

### 12.1 关闭开关回归测试

必须先证明：

```text
gfs_dynamic_rolling_enabled = false
fsm_dynamic_switch_enabled = false
```

时，轨迹、状态序列、GFS threshold 与当前旧机制一致或在可接受误差内一致。

### 12.2 GFS 滚动单元测试

需要验证：

```text
active event 内 event_id 不变
update_seq 每 0.5 s 递增
0.5 s 内重复调用不会重复刷新
threshold 会随输入特征变化而更新
所有车辆读取同一个 manager context
```

### 12.3 FSM 动态切换单元测试

用 mock 状态和 mock lane feasibility 验证：

```text
EMERGENCY_DECELERATING -> EMERGENCY_LANE_CHANGING
EMERGENCY_DECELERATING -> WAITING_LANE_CHANGING
WAITING_LANE_CHANGING -> EMERGENCY_DECELERATING
WAITING_LANE_CHANGING -> EMERGENCY_LANE_CHANGING
未越线 LANE_CHANGING -> EMERGENCY_DECELERATING
未越线 LANE_CHANGING -> 另一侧 LANE_CHANGING
未越线 LANE_CHANGING -> WAITING_LANE_CHANGING
已越线 LANE_CHANGING 不允许切回
cooldown / hysteresis 抑制来回振荡
```

### 12.4 仿真级验证

建议设置至少以下场景：

```text
场景 A：初始 b_tol 低，后续 C_lon 上升或 R_lon 下降，等待状态应切回减速。
场景 B：初始减速足够，后续 R_lon 上升或 b_tol 下降，减速状态应切换换道。
场景 C：换道刚开始但未越线，目标侧突然被 HDV 占用，应换另一侧或退回等待。
场景 D：换道已越线，目标侧变化时不应反向切回，避免轨迹振荡。
场景 E：邻道长时间不可用，车辆应等待并继续减速，不应停止控制。
```

当前仓库中可先生成 20 个差异化闭环验证任务：

```text
python scripts/gfs/build_dynamic_fsm_validation_request.py --output-dir data_outputs/gfs/dynamic_fsm_validation
```

该命令会生成 `dynamic_fsm_validation_request.json`，并打印可交给 `scripts/gfs/batch_episode_runner.py` 的运行命令。20 个任务覆盖 5 个 TTC 水平、5 个邻道流率水平和 3 个速度水平，且通过 `strategy_overrides` 显式开启：

```text
gfs_dynamic_rolling_enabled = true
fsm_dynamic_switch_enabled = true
```

因此它用于验证“动态机制开启后”的闭环稳定性；默认配置文件中这两个开关仍为 `false`，用于关闭开关回归测试。

### 12.5 当前可执行轻量验证

当前仓库中增加了一个不依赖 CARLA 和 pytest 的轻量验证脚本：

```text
python scripts/gfs/verify_dynamic_fsm.py
```

该脚本直接执行 `test/test_gfs_dynamic_fsm.py` 中的纯逻辑检查，覆盖：

```text
GFS event rolling refresh 不重开 event_id
gfs_dynamic_rolling_enabled = false 时不重建 snapshot
fsm_dynamic_switch_enabled = false 时不探测 hazard、不改变状态
WAITING_LANE_CHANGING -> EMERGENCY_DECELERATING
EMERGENCY_DECELERATING -> WAITING_LANE_CHANGING
WAITING_LANE_CHANGING -> LEADER_LANE_CHANGING
未越线换道 -> 减速
未越线换道 -> 另一方向
未越线换道 -> 等待
已越线换道 -> 缩短换道时间重规划
已越线换道重规划失败 -> WAITING_LANE_CHANGING
20 个合成动态 FSM 场景稳定性
```

这个脚本只能证明新增状态机逻辑在离线纯逻辑层面自洽，不能替代 CARLA/SUMO 闭环仿真。最终提交前仍应执行不少于 20 个差异化闭环场景，验证车辆轨迹、实时碰撞包络、20 Hz 帧率和默认关闭回归行为。

### 12.6 日志验证

每个动态切换样本都应能从 trajectory.csv 中看出：

```text
GFS 第几次更新
更新前后的 b_tol
更新时 R_lon / C_lon / G_cap / H_risk
FSM 当前状态
FSM 候选状态
最终是否切换
如果没有切换，抑制原因是什么
是否未越线
当前方向和另一方向是否可用
```

否则论文中很难证明机制确实按设计运行。

## 13. 建议实施顺序

建议后续实现分四步，不要一次性把所有状态都改完。

第一步，只加配置和日志字段，默认关闭，不改变行为。

第二步，实现 GFS rolling context，但 `fsm_dynamic_switch_enabled` 仍关闭。验证 0.5 s 刷新、event_id 不变、update_seq 递增、阈值变化可记录。

第三步，实现 `EMERGENCY_DECELERATING` 和 `WAITING_LANE_CHANGING` 之间的双向切换。这个风险最低，因为等待状态本来就会执行减速兜底。

第四步，实现换道未越线前的中止、换侧和退回等待。这个风险最高，因为涉及 local planner destination、lane_choice、target lane lock、前车顺序约束和轨迹连续性。

## 14. 总结

当前代码已经具备 GFS 事件上下文、阈值同步、紧急减速限幅和部分紧急状态切换基础。但现有机制本质上仍是“事件触发时一次性 GFS + FSM 局部单向切换”。

要实现用户期望的动态机制，不能只把 GFS 改成每 0.5 s 输出一次新阈值。还必须补齐：

```text
1. 同一事件内的 GFS rolling context
2. 统一 active hazard 选择器
3. FSM 每帧动态重判入口
4. 等待状态切回减速逻辑
5. 换道未越线前切回减速、换另一侧、退回等待逻辑
6. 换道 destination 和 lane_choice 的安全重置
7. 滞回、冷却和越线提交保护
8. 足够详细的 debug 日志
```

只有这些逻辑同时补齐，动态滚动 GFS 才能真正影响车队避险策略，而不是只在日志中看到 `b_tol` 变化。
