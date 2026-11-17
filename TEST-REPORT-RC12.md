# RC12 上传快照验收状态

整理日期：2026-11-17。本报告汇总已经保存的仿真结果，没有在上传时重新宣称完成全部验收。

已记录 16 次场景测试，通过 13 次，失败 3 次。完整速度/地形/动作/鲁棒性矩阵尚未完成。

模型和控制器作为候选版发布。平地提速已取得结果，复杂地形、持续运行和完全离地实验仍需继续验证。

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

完整的已保存判据、参数、源码哈希和 run ID 见 [docs/validation](docs/validation)。25 Hz 原始 CSV、8 ms 碰撞/接触事件和开发过程证据保留在原本地工程；未上传这些大型数据。

最后一次试验中的台阶摆腿选择问题尚待修订和物理回归。本上传快照保留当前主工程代码，不将独立试验副本的未验证改动合并为已通过版本。
