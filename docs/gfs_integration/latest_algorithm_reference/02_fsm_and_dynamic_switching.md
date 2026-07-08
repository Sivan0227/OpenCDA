# FSM 避撞策略与动态切换机制

## 1. FSM 的职责

FSM 负责把 GFS 输出的事件级阈值 `b_tol` 转换为每个车队成员的具体避险状态。GFS 判断“最大允许纵向制动阈值应该是多少”，FSM 判断“每辆车此刻应该减速、等待还是解体换道”。

当前主要状态包括：

- `LEADING_MODE`：车队头车正常领队。
- `MAINTINING`：车队成员正常跟驰。
- `EMERGENCY_DECELERATING`：保持当前车道进行应急减速或纵向收缩。
- `WAITING_LANE_CHANGING`：横向换道暂不可用，车辆继续减速等待邻道间隙。
- `LEADER_LANE_CHANGING`：头车执行应急解体换道。
- `EMERGENCY_LANE_CHANGING`：非头车执行应急解体换道。
- `LANE_CHANGING_FINISH`：换道稳定完成的过渡返回值。
- `SINGLE`：车辆已经离开车队，进入单车控制。

## 2. 基本收缩-等待-解体逻辑

当检测到前方障碍物或来自前车的避险信息时，车辆计算当前所需减速度 `dece_needed`。

如果：

```text
dece_needed <= b_tol
```

则车辆进入或保持 `EMERGENCY_DECELERATING`，优先通过纵向减速和收缩解决风险。

如果：

```text
dece_needed > b_tol
```

则说明当前纵向制动容忍度不足，车辆会尝试寻找可行邻道。如果邻道可用，进入 `LEADER_LANE_CHANGING` 或 `EMERGENCY_LANE_CHANGING`；如果邻道不可用，则进入 `WAITING_LANE_CHANGING`，继续减速并等待新的横向间隙。

因此当前策略不是简单的全队换道，也不是简单的全队急刹，而是按成员风险和横向资源进行分配。

## 3. 车道选择逻辑

换道方向由局部可行性和车队层面的方向偏好共同决定。

首次进入换道时，车辆检查左右候选车道是否存在，以及目标车道在换道时域内是否被 HDV 或其他障碍车辆阻塞。可行性检查使用当前目标车道内车辆的位置、速度和预测位置，判断换道时域内是否存在包络冲突风险。

车队管理器中维护一个方向偏好，使相邻车辆倾向交替选择不同方向。典型逻辑是：如果前一辆车或车队偏好已经选择右侧，则下一辆优先左侧；反之亦然。这样可以减少同一目标车道的车辆聚集。

当前修正后的前车清空门控是：如果前车正在换道，但本车计划方向与前车方向不同，则不再等待前车完全清空原车道。只有当前车和本车计划进入同一方向，且前车仍可能遮挡本车目标包络时，才等待前车状态和位置清空。

## 4. WAITING_LANE_CHANGING

`WAITING_LANE_CHANGING` 表示车辆还未开始有效换道，或当前换道方向暂时不可用。等待状态下车辆继续执行应急减速，同时周期性重新评估左右车道可用性。

动态机制开启后，等待状态下还会根据新的 `b_tol` 和新的 `dece_needed` 判断是否返回 `EMERGENCY_DECELERATING`：

```text
dece_needed <= b_tol - hysteresis
```

若满足上述条件，说明新的纵向阈值足够，车辆可以放弃等待换道，回到减速收缩状态。

若仍然需要换道，则等待状态会重新选择可行方向。方向切换有确认时间和切换裕度，避免每帧左右摇摆。

## 5. 换道执行与提交

车辆进入 `LEADER_LANE_CHANGING` 或 `EMERGENCY_LANE_CHANGING` 后，会设置目标车道 waypoint 和同车道终点。当前版本已经修正了一个重要问题：换道终点会投影到目标车道或当前车道，不再使用可能落回原车道的全局 platoon destination。

换道过程中记录：

- `lane_choice`：当前换道方向。
- `_lc_target_lane_id`：目标车道 ID。
- `_lc_tail_origin_lane_id`：本次换道会话开始时的参考原车道。
- `_lc_destination_set`：是否已经设置过换道轨迹。
- `_lc_target_lane_locked`：是否已经进入目标车道并锁定。
- `_lc_committed_latched`：是否已经提交换道。
- `_dynamic_lc_time_override`：动态重规划后的换道时间。

一旦车辆已经开始换道，当前策略要求继续执行换道。即使中间由于可行性检查返回等待，外层逻辑也会恢复换道上下文并保持换道状态，避免车辆换到一半又回到原车道。

## 6. 换道完成判定

当车辆到达 `_lc_target_lane_id` 后，不再用目标车道占用检查把它打回等待。车辆会锁定目标车道上的同车道终点，并继续控制到稳定。

换道完成需要同时满足：

- 车辆已经处于目标车道。
- 车辆航向角绝对值小于阈值。
- 车辆相对当前车道中心线的横向偏移小于阈值。
- 稳定计数连续达到 3 帧。

满足后返回 `LANE_CHANGING_FINISH`，随后执行 `lane_changing_finish_manager()`，车辆进入 `SINGLE`。

## 7. 动态 GFS 滚动机制

动态 GFS 滚动由 `gfs_dynamic_rolling_enabled` 控制。开启后，GFS 事件启动后不会只使用初始阈值，而是按 `gfs_roll_period` 周期重新构造事件快照并更新 `b_tol`。

当前默认滚动周期：

```text
gfs_roll_period = 0.5 s
```

新的 GFS 阈值会记录到 debug 字段，包括：

- `debug_gfs_threshold`
- `debug_gfs_normalized_output`
- `debug_gfs_trigger_ttc`
- `debug_gfs_r_lon`
- `debug_gfs_c_lon`
- `debug_gfs_g_cap`
- `debug_gfs_h_risk`
- `debug_gfs_rule_set_id`
- `debug_gfs_rule_activations_json`
- `debug_gfs_rule_contributions_json`

当前还有一个关键保护：如果最接近障碍物的领队车辆处于 `EMERGENCY_DECELERATING`，且速度已经接近 0，则冻结 GFS 滚动更新。这样可以避免车辆已经停稳后，继续用越来越短或异常的几何距离刷新风险状态，造成后车重新触发不必要换道。

## 8. 动态 FSM 状态重判

动态 FSM 由 `fsm_dynamic_switch_enabled` 控制。开启后，在应急相关状态中，每帧都会重新计算当前危险对象、所需减速度和当前 `b_tol`，再决定是否切换状态。

当前默认保护参数：

```text
fsm_dynamic_switch_cooldown = 0.3 s
fsm_dynamic_decel_hysteresis = 0.2 m/s^2
```

冷却时间用于避免状态频繁切换，滞回区用于避免 `dece_needed` 在阈值附近抖动。

动态重判只作用于：

- `EMERGENCY_DECELERATING`
- `WAITING_LANE_CHANGING`
- `LEADER_LANE_CHANGING`
- `EMERGENCY_LANE_CHANGING`

普通 `LEADING_MODE`、`MAINTINING` 和 `SINGLE` 不参与动态重判。

## 9. 动态重判的状态规则

### 9.1 从 EMERGENCY_DECELERATING 出发

如果新的 `dece_needed <= b_tol + hysteresis`，继续减速收缩。

如果新的 `dece_needed` 超过上界，则检查左右车道。若有可行车道，等待方向确认后切换到换道状态。若没有可行车道，则切换到 `WAITING_LANE_CHANGING`，继续减速等待。

### 9.2 从 WAITING_LANE_CHANGING 出发

如果车辆实际上已经提交换道，优先恢复换道会话，不允许把已经开始的换道误判为等待。

如果尚未提交换道，且新的 `dece_needed <= b_tol - hysteresis`，则回到 `EMERGENCY_DECELERATING`。

如果仍需要换道，则重新评估左右车道，经过方向确认后进入换道状态。

### 9.3 从换道状态出发

如果车辆已经处于目标车道，动态重判不再打断换道，不再重新选择车道，不再回到等待。车辆继续完成稳定收敛。

如果车辆尚未到达目标车道，且当前换道时长下目标车道预测不可行，则只更新当前换道时间，不改变换道方向，不回退到减速状态。

## 10. 换道时间自适应重规划

当前首次换道时间仍使用基础值：

```text
emgc_lc_time = 2.5 s
```

只有已经进入换道会话后，动态机制才允许缩短换道时间。当前最小值：

```text
fsm_committed_lc_min_time = 1.0 s
```

搜索步长：

```text
fsm_committed_lc_time_step = 0.1 s
```

如果当前换道时间下预测目标车道存在冲突，代码会从当前时间逐步缩短，寻找可行换道时间。若未找到更好的可行值，则使用最小换道时间作为紧急兜底，并继续执行换道。

这个机制的含义是：已经开始的换道不再被轻易取消，而是通过缩短时域提高完成换道的紧迫性。

## 11. 恢复普通状态

当前版本保留原有恢复逻辑。对于头车，只有在不再存在应急碰撞风险，且 `check_dis() > 150` 时，才从 `EMERGENCY_DECELERATING` 恢复到 `LEADING_MODE`。

对于后车，恢复主要依赖前车状态：

- 如果前车已经恢复 `MAINTINING` 或 `LEADING_MODE`，本车可以恢复 `MAINTINING`。
- 如果前车已经是 `SINGLE`，本车会继续检查真实危险对象或短时保留的障碍物记忆，避免前车刚离队后本车丢失障碍物上下文。
- 如果前车仍在换道、等待或应急减速，本车继续保持应急相关状态。

动态 GFS 冻结不是恢复机制本身。它只是防止头车停稳后继续滚动更新 GFS 阈值。真正恢复普通领队或跟驰仍由原有 FSM 恢复分支完成。
