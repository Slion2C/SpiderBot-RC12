# RC12 验收状态

整理日期：2026-11-18。本报告分两部分：**当前代码的本机复测结果**与**历史上传快照**。两部分不能混用。

## 1. 当前代码本机复测（Webots R2025a + Python 3.11，独立 Supervisor 判据）

配置：`cruise_speed 0.08`、`ripple_speed 0.023`、`wave_speed 0.026`，步态周期 1.0 / 2.4 / 4.8 s，`support_margin 0.018`（≥4 足支撑时规划裕量 12 mm），平地交接为负载门控（24 ms 起可提前释放，上限 80 ms），地形交接 30 ms。

| 场景 | 判定 | 稳态速度 mm/s | 怠速比 | 备注 |
|---|---|---:|---:|---|
| flat/forward（cruise 0.08） | 通过 | 75.2 | 0.0% | 达指令 94%，`speed_90percent` 通过 |
| flat/backward（cruise 0.08） | 通过 | 75.2 | 0.0% | 同上 |
| flat/forward 0.09 探针 | 未通过 | 74.9 | 0.0% | 83.2%，未达 90% 判据 |
| flat/forward 0.10 探针 | 未通过 | 74.3 | 0.7% | 74.3%，未达 90% 判据 |
| flat/forward 0.10 + 增益 1.06 | 未通过 | 75.2 | — | 加压后仅 +0.9 mm/s，确认平地实测上限 ≈75 mm/s |
| terrain/flat-ripple（0.023） | 通过 | 19.8 | 5.8% | 62 s 跑满，无安全停车 |
| terrain/flat-wave（0.026） | 通过 | 23.2 | 0.3% | 62 s 跑满 |
| terrain/terrain_steps（180 s） | 通过 | 18.3 | 0.4% | 76.8 s 走完全程并驻车，零非脚碰撞 |
| terrain/terrain_gap | 通过 | 19.4 | 16.6% | 41.4 s 完成，`rear_feet_clear_gap` 通过 |

其他实测：76 项单元测试通过；`scan_clearance.py` 通过（目标净空 3 mm）；深度投影基准 numpy 2.2.6 矢量 10.4 ms vs 标量 18.1 ms；模型重建总质量 1.800 kg；平地 `controller_wall_ms` 平均约 3.5 ms、p95 约 20 ms（同机对比改前 5.0 / 24.6 ms，仅作趋势参考，非严格基准）。

已知边界：平地实测上限约 75 mm/s，0.09 与 0.10 m/s 指令均达不到 `speed_90percent`；提高前馈增益到 1.06 无效。因此 100 mm/s 属于"已解除代码上限、未通过验收判据"的档位。

支撑门控诊断（Ripple，修复前）：`high_residual` 阻断 0 帧，`low_load` 阻断 1809 帧，`contacts` 原因 1674 帧。据此把 ≥4 足支撑的承重阈值由 0.35 N 分级到 0.15 N（三足 Tripod 不变），Ripple 稳态 14.6 → 19.8 mm/s，怠速 21.5% → 5.8%。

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
