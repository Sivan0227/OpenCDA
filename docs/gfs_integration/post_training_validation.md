# GFS-FSM 后训练验证实验

本文档记录训练结束后固定策略的两组验证实验。两组实验分层呈现，不混入同一张平均成本表。

## 实验 1：收缩-解体动作机制对比

目的：证明完整 GFS-FSM 的自适应收缩-解体策略优于单一动作策略。

默认比较三类策略：

- `full_longitudinal_contraction`：使用同一纵向应急规划器和同一 GFS 参数，但设置 `force_no_lane_change=True`，不允许车队成员解体。
- `full_dissolution`：使用同一侧向规划器和安全检查，但设置 `force_full_dissolution=True`，只要 FSM 进入避险判定且邻道条件允许，就优先解体。
- `gfs_fsm_combined`：完整 GFS-FSM 策略，不强制禁止或强制触发解体，由 GFS 输出的制动阈值和 FSM 状态共同决定收缩、等待或解体。

正式运行示例：

```powershell
python scripts\gfs\post_training_validation.py `
  --experiment action_mechanism `
  --sample-count 0 `
  --odd-split all `
  --seed-count 20 `
  --run-id action_mechanism_75odd_20seed
```

输出目录：

```text
data_outputs/gfs/post_training_validation/<run-id>/action_mechanism/
```

主要文件：

- `action_mechanism_cases.csv`：逐场景、逐策略成本。
- `action_mechanism_summary.csv`：三类策略的平均成本和分项成本。
- `action_mechanism_manifest.json`：策略开关、ODD 数量和运行配置。

## 实验 2：GFS 不可替代性对比

目的：证明 GFS 模块不是一个固定阈值 FSM 可以简单替代的经验参数。

比较对象：

- `gfs_fsm_combined`：训练完成后的固定 GFS 策略。
- `fixed_b1p0` 到 `fixed_b9p0`：关闭 GFS，FSM 使用固定可接受减速度阈值。阈值为 `1.0, 1.5, ..., 9.0`，包含端点，因此共有 17 个固定阈值策略。

逐事件指标：

- 输出距离：`abs(b_GFS - b_e*)`
- 成本 regret：`J_e(b_GFS) - J_e(b_e*)`
- 相对 regret：`(J_e(b_GFS)-J_e(b_e*)) / (J_e(b_fixedbest)-J_e(b_e*))`

其中 `b_e*` 是该事件上固定阈值网格中的 oracle 最优阈值，`b_fixedbest` 是所有事件平均成本最低的单一固定阈值。

正式运行示例：

```powershell
python scripts\gfs\post_training_validation.py `
  --experiment gfs_ablation `
  --sample-count 0 `
  --odd-split all `
  --seed-count 20 `
  --run-id gfs_ablation_75odd_20seed
```

输出目录：

```text
data_outputs/gfs/post_training_validation/<run-id>/gfs_ablation/
```

主要文件：

- `gfs_ablation_cases.csv`：GFS 策略和所有固定阈值策略的逐场景成本。
- `gfs_ablation_oracle.csv`：逐事件 oracle、输出距离、cost regret 和 relative regret。
- `gfs_ablation_summary.csv`：平均输出距离、平均 regret、全局最佳固定阈值等汇总。
- `gfs_ablation_manifest.json`：固定阈值网格和策略开关。

## ODD 与随机性

默认 ODD 网格为：

- TTC 触发提前量：`2.0, 2.5, 3.0, 3.5, 4.0 s`
- 邻道主线流率：`0, 600, 1200, 1800, 2400 veh/h/lane`
- 车队速度：`80, 90, 100 km/h`
- 换道时间：`2.5 s`

因此全组合为 `5 x 5 x 3 = 75` 个 ODD 组合。正式验证建议使用 `--seed-count 20`，所有策略共享同一组 `case_id`、ODD 和随机种子。SUMO 随机种子和 `flow_0_l2` 的 `departPos=20±10m` 扰动都由同一个场景信息文件下发，从而保证不同策略之间的随机性一致。

当前数据采集窗口保持 `17.0-35.0 s`，因为 `TTC=4.0, speed=100 km/h` 的最早触发已经落在窗口内。

## 调试运行

不启动 CARLA 的 dry-run：

```powershell
python scripts\gfs\post_training_validation.py `
  --experiment all `
  --dry-run `
  --max-cases 2 `
  --run-id smoke_post_training_validation `
  --rerun `
  --no-auto-launch-carla
```

如果论文后续决定把纵向收缩实现从当前默认 `idm` 切到 `phc`，两组实验可以统一加：

```powershell
--decel-algo phc
```
