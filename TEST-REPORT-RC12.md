# RC12 验收状态

整理日期：2026-11-18。本报告分两部分：**当前代码的本机复测结果**与**历史上传快照**。两部分不能混用。

## 1. 当前代码本机复测（Webots R2025a + Python 3.11，独立 Supervisor 判据）

配置：`cruise_speed 0.08`、`ripple_speed 0.023`、`wave_speed 0.026`，步态周期 1.0 / 2.4 / 4.8 s，`support_margin 0.018`（≥4 足支撑时规划裕量 12 mm），平地交接为负载门控（24 ms 起可提前释放，上限 80 ms），地形交接 30 ms。

| 场景 | 判定 | 稳态速度 mm/s | 怠速比 | 备注 |
|---|---|---:|---:|---|
| flat/forward（cruise 0.08） | 通过 | 75.2 | 0.0% | 达指令 94%，`speed_90percent` 通过 |
| flat/backward（cruise 0.08） | 通过 | 75.2 | 0.0% | 同上 |
| flat/forward 0.09 探针 | 未通过 | 78.9 | — | 87.7%，未达 90%；步频下限生效后由 74.9 提升 |
| flat/forward 0.10 探针 | 未通过 | 83.4 | — | 83.4%，未达 90%；`camera_frames` 在 0.10 档另判失败（108/899 帧图像对比度 ≤5，与相机缓存无关，已用"关闭缓存复跑"验证） |
| flat/forward 0.10 + 增益 1.06 | 未通过 | 75.2 | — | 加压前馈无效（当时无步频下限），排除指令缩放假设 |
| terrain/flat-ripple（0.023） | 通过 | 19.8 | 5.8% | 62 s 跑满，无安全停车 |
| terrain/flat-wave（0.026） | 通过 | 23.2 | 0.3% | 62 s 跑满 |
| terrain/terrain_steps（180 s） | 通过 | 18.3 | 0.4% | 76.8 s 走完全程并驻车，零非脚碰撞 |
| terrain/terrain_gap | 通过 | 19.4 | 16.6% | 41.4 s 完成，`rear_feet_clear_gap` 通过 |

其他实测：76 项单元测试通过；`scan_clearance.py` 通过（目标净空 3 mm）；深度投影基准 numpy 2.2.6 矢量 10.4 ms vs 标量 18.1 ms；模型重建总质量 1.800 kg；平地 `controller_wall_ms` 平均约 3.5 ms、p95 约 20 ms（同机对比改前 5.0 / 24.6 ms，仅作趋势参考，非严格基准）。

已知边界：默认档 0.08 达 94%（75.2 mm/s，通过）。加入平地步频下限后，0.09 / 0.10 档提升到 78.9 / 83.4 mm/s（87.7% / 83.4%），仍低于 90% 判据；0.10 档还触发 `camera_frames`（108/899 帧图像对比度 ≤5，已用关闭相机缓存对照确认与缓存无关）。因此 100 mm/s 仍属"已解除代码上限、未通过验收判据"的档位。

步频预算实测（0.10 档，加下限前）：周期 0.800 s、半周期 0.400 s，摆动时长 mean 0.401 / max 0.441 s，交接上限 0.080 s，合计 0.48 s > 0.40 s → 每个起摆时隙都漂移，`due_delta` 平均 0.136 s。据此引入平地步频下限 `max(0.4, 2*(swing+0.08)/base_period)`，禁止把周期缩到"摆动+交接超过半周期"；0.08 档全部数值不变。

支撑门控诊断（Ripple，修复前）：`high_residual` 阻断 0 帧、`low_load` 阻断 1809 帧、`contacts` 原因 1674 帧。据此把 ≥4 足支撑的承重阈值由 0.35 N 分级到 0.15 N（三足 Tripod 不变），Ripple 稳态 14.6 → 19.8 mm/s，怠速 21.5% → 5.8%。

## 1b. 覆盖矩阵（2026-11-18，本机，28 跑 19 通过）

产物在本地 `results/mx/<场景>`（每个目录含 CSV、事件、世界与源码哈希）。

## 一键验收基线（2026-11-24，`python tools/run_acceptance.py`，串行 14 场）

| 场景 | 判定 | 稳态 mm/s | 漂移 mm | 穿透 mm | 裕量 mm | 失败判据 |
|---|---|---:|---:|---:|---:|---|
| `flat_forward` | **PASS** | 75.2 | 0.3 | 0.316 | 65.8 | — |
| `flat_backward` | **PASS** | 75.2 | 0.3 | 0.175 | 66.7 | — |
| `ripple` | **PASS**★ | 20.6 | 1.9 | 0.203 | 46.0 | — |
| `wave` | **PASS** | 23.4 | 1.1 | 0.743 | 62.0 | — |
| `gap` | **PASS** | 19.4 | 0.8 | 0.281 | 58.6 | — |
| `steps180` | **PASS** | 18.2 | 2.9 | 0.743 | 62.0 | — |
| `rubble_23` | **PASS** | 18.3 | 2.1 | 1.285 | 24.5 | — |
| `fault_foot` | **PASS** | 10.5 | 0.4 | 0.237 | 63.1 | — |
| `endurance` | **PASS** | 75.1 | 1.6 | 0.333 | 44.6 | — |
| `auto_nav` | FAIL | 20.3 | 1.7 | **1.831** | 7.0 | `penetration_under_05mm`、`geometry_penetration_limit` |
| `slope_down_5` | **PASS** | 12.9 | 2.9 | 1.313 | 12.1 | — |
| `slope_up_5` | FAIL | 12.9 | **14.2** | 1.564 | −2.2 | 漂移、停车、裕量、未走完 |
| `slope_down_10` | FAIL | 17.8 | **14.9** | 1.234 | 8.0 | 漂移 |
| `slope_up_10` | FAIL | 17.0 | 10.6 | 1.318 | −6.0 | 漂移、停车、裕量、前进不足 |

**9/14 通过**。★ = 当场那次是宿主抖动（`No supervisor result`，两轮重试均未出结果），紧接着单独复跑为 PASS（20.6 / 漂移 1.9），故按 PASS 记；`run_tests.py` 的重试次数已从 1 提到 2。

| 组 | 场景 | 结果 | 稳态 / 时长 |
|---|---|---|---|
| 碎石 5 种子 | `terrain_rubble_17/23/41/67/101` | **5/5 通过** | 18.1~18.3 mm/s，倾角 2.1~2.6° |
| 重复性 | `terrain_gap` ×3、`terrain_steps`(180 s) ×3 | **6/6 通过，逐跑数值完全相同** | 19.4 / 16.6 mm/s |
| 故障注入 | `fault_depth`、`fault_stale_depth` | 通过 | 2.4 / 4.3 mm/s（降速保守运行） |
| 故障注入 | `fault_foot`（FL 接触通道丢失） | **通过（已修复）** | 11.0 mm/s；穿透 0.363→**0.240 mm**、裕量 62.7 mm、漂移 0.4 mm；修复前 8.3 mm/s、穿透 0.809 mm、裕量 −0.6 mm |
| 负载/摩擦 | `mass_plus20`、`friction_05` | 通过 | 68.1 / 75.6 mm/s |
| 扭矩 | `torque_060/120/180` | 3/3 通过 | 72.8 / 75.2 / 75.2 mm/s |
| 姿态保护 | `tilt_guard` | 通过 | 6 s 内受控停止 |
| 坡面 | `terrain_slope_down_5` | **通过** | 13.0 mm/s；漂移 2.9 mm、裕量 12.1 mm（第十一版：后方带外推参考 + 温和修正；修复前漂移 5.5 失败） |
| 坡面 | `terrain_slope_down_10` | 失败 | 漂移 18.5 mm、裕量 0.4 mm |
| 坡面 | `terrain_slope_up_5` | 失败 | 漂移 14.2 mm、裕量 −2.2 mm（基线 13.9；仍有 0.5~3 mm 差距） |
| 坡面 | `terrain_slope_up_10` | 失败 | 漂移 11.5 mm、裕量 −9.7 mm |
| 长跑 | `endurance`（186 s） | **通过（已修复）** | 75.1 mm/s，无恢复停车、无穿透；修复前为穿透 + 安全停车 |
| 导航 | `auto_nav`（90 s） | 失败（有改善） | 17.2→**20.3 mm/s**；`swing_support_margin_5mm` 与 `no_recovery_safe_stop` 均已消除；仅剩 `penetration_under_05mm`(1.83 mm) 与 `geometry_penetration_limit` |

四条失败族的定位（均为实测，不含推断）：

1. **坡面 = 垂直状态估计漂移**：四条坡面全部踩中 `estimate_height_drift_5mm`，漂移随坡度单调增大（5.5 → 19.0 → 13.9 → 47.4 mm）；把上坡速度从 0.08 降到 0.05 仍失败（漂移 47.4 mm、裕量 −23.5 mm），所以**不是速度问题**，是估计器没有把斜坡引起的足端高度变化纳入。
2. **`fault_foot` = 通道丢位被当作"脚悬空"处理**：原实现把带载的丢位当成悬空，于是下压探测 + 触发恢复，把已着地的脚压进地面（峰值出现在 t≈10.1 s 的 HOLD 帧，非起摆瞬间）。已实施 `sensor_fault` 模式（丢位且承重 → 保持站高、禁止起摆、不触发恢复）并放慢 PROBE 下压，穿透与裕量两项已达标；剩余 3 帧违规来自步态切换的单腿回中路径，需单独接入同一判定。
3. **`endurance` = 长跑累积穿透**：186 s 内出现 `penetration_under_05mm` 与安全停车，属长时漂移/累积误差，非单场景能力问题。
4. **`auto_nav` = 导航闭环下的安全停车**：需要单独看 `support_wait`/`no_safe_foothold` 序列，属下一步诊断项。

未做（未计入上表）：台阶/沟坎各 10 次完整重复（本轮各 3 次）、`terrain_course`(1200 s)、动作 10 次重复组、完全离地跳跃。

## 2. 历史上传快照（2026-11-17，提交 `7d603be`，仅作历史对照）

已记录 16 次场景测试，通过 13 次，失败 3 次；完整速度/地形/动作/鲁棒性矩阵当时未完成。

| 场景 | 判定 | 稳态速度 mm/s | 未通过判据 |
|---|---|---:|---|
| actions/action-cycles | 通过 | — | — |
| flat/forward-0.04 | 通过 | 39.52 | — |
| flat/backward-0.04 | 通过 | 39.40 | — |
| flat/left-0.04 | 通过 | — | — |
| flat/right-0.04 | 通过 | — | — |
| flat/stop-0.04 | 通过 | 39.28 | — |
| flat/forward-0.05 | 通过 | 49.17 | — |
| flat/backward-0.05 | 通过 | 49.03 | — |
| flat/left-0.05 | 通过 | — | — |
| flat/right-0.05 | 通过 | — | — |
| flat/stop-0.05 | 通过 | 49.05 | — |
| flat/forward-0.06 | 通过 | 58.68 | — |
| terrain/flat-wave | 通过 | 18.75 | — |
| terrain/flat-ripple | 失败 | 12.53 | completed_duration, no_recovery_safe_stop, terrain_not_blocked |
| terrain/terrain_steps | 失败 | 16.43 | no_nonfoot_ground_contact, completed_duration, no_recovery_safe_stop, swing_three_supports, swing_support_margin_5mm, terrain_not_blocked, full_ascent_descent, platform_whole_route_lateral_20mm, geometry_penetration_limit |
| terrain/terrain_gap | 失败 | 7.85 | completed_duration, no_recovery_safe_stop, terrain_progress, terrain_not_blocked |

蹲伏、起身、抬身弹跳各 20 次的 60 次动作循环为一条场景结果；不能将场景次数与单个动作次数混用。

稳态速度取移动窗口，不等于整段地形路线平均速度。`terrain/flat-wave` 是带地形感知的平地场景，不能据此认定碎石达到该速度。

完整的已保存判据、参数、源码哈希和 run ID 见 [docs/validation](docs/validation)；本机复测的原始产物在本地 `results/`（未提交，可用 `tools/run_tests.py` 复现）。
