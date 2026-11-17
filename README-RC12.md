# SpiderBot RC12 六足速度与动作候选版

RC12 是独立仿真工程，六足、24 个主动关节、总质量 1.8 kg。打开前先阅读本目录的 `TEST-REPORT-RC12.md`，其中区分已通过、失败和未完成的验收项目。目标速度、配置速度和物理实测速度分别记录。

## 打开与操作

使用 Webots R2025a、64 位 Python 3.11，Webots 默认安装在 `D:\Webots`。双击 `Launch-RC12-Visual.cmd` 打开平地场景，或 `Launch-RC12-Terrain.cmd` 打开复杂地形场景。启动器先从配置重建本地 PROTO 和世界，不下载外部模型。

点击 Webots 的三维画面取得键盘焦点：

| 按键 | 动作 |
|---|---|
| W / S | 前进 / 后退，松开后完成当前摆腿再停车 |
| A / D | 左转 / 右转 |
| Q / E | 左右横移 |
| 1 / 2 / 3 / 0 | Tripod / Ripple / Wave / 地形自适应 |
| C / T | 蹲伏并保持 / 起身 |
| J | 抬身弹跳，默认不要求腾空 |
| U / O | 上 / 下台阶任务，只在地形模式接收 |
| 空格 | 停车并取消动作 |
| R | 在姿态和触地条件满足时重试恢复 |
| M / N / P | 自动巡航 / 手动接管 / 保存相机照片 |

动作请求先停车，待当前摆腿落地、姿态和触地条件满足后执行。未知地形不会当作平地。上台阶任务要求六只脚都获得至少 20 mm 的高度提升；下台阶任务要求六脚都降低至少 20 mm。跨沟任务按估计进度执行，是否真的没有踩沟底由独立 Supervisor 验证。

`worlds/action_pose_lab.wbt` 用于手动姿态动作；`action_step_up.wbt`、`action_step_down.wbt`、`action_gap_cross.wbt` 和 `action_airborne_jump_experimental.wbt` 是自动运行后退出的独立动作测试场景。最终通过范围见测试报告。

实验跳跃没有默认快捷键，使用 `python tools/run_tests.py airborne_jump_experimental` 调用。腾空不足 100 ms 会明确失败，禁止用机身抬升幅度替代腾空时间。实验失败结果保留在报告中。

## 配置与接口

`config.json` 集中保存三档速度、`gait_periods`、`gait_duty_factors`、抬脚高度、悬挂、质量和电机参数。主关节最大扭矩 2.4 N·m、最大角速度 3.5 rad/s，踝关节 0.4 N·m。RC12 将轨迹加速度上限由 12 调整为 20 rad/s²，并将可见踝壳及对应碰撞球半径同步调整为 8 mm；质量与扭矩基线保持原值。

内部统一使用 m、rad、s、N·m；速度反馈使用接触里程计，控制器没有 Supervisor 权限，不读取世界真实坐标。测试器才读取真实位姿、接触对象及脚掌穿透。

推荐的新速度接口为 `speed_manager.MotionCommand(vx, vy, wz, target_height, gait_hint, stop_requested)`，前三项单位分别为 m/s、m/s、rad/s。`target_height` 表示脚底支撑面以上的名义踝部站高，限于 80–140 mm；机身中心参考另包含脚垫厚度。旧接口 `[前后, 左转, 横移]` 归一化指令保持可用。

通过 Emitter 的频道 1 发送 JSON，例如：

```json
{"command":[1,0,0],"motion":{"vx":0.05,"vy":0,"wz":0,"gait_hint":"tripod","stop_requested":false}}
```

`motion` 优先进入运动控制；测试遥测中的 `command` 保留旧归一化指令。停止可发送 `motion.stop_requested=true`；自动测试环境超过 300 ms 没有新指令会停车。非法或非有限数值指令会停车。

动作 JSON 使用 `action` 和唯一 `action_id`，例如 `{"command":[0,0,0],"action":"body_hop","action_id":"demo-1"}`。同一 ID 不重复启动。动作类型：`crouch`、`stand`、`body_hop`、`step_up`、`step_down`、`gap_cross`、`recovery`、`airborne_jump_experimental`，兼容旧名 `hop`。

频道 2 的遥测包含 `robot_state`、`control_status`、`speed_status`、原始关节角与扭矩、规划/估计足端、地图覆盖、悬挂行程和动作结果。真实速度仅写入 Supervisor 的 `truth_vx/vy/vz`，不回传给运动控制器。

## 仿真速度与验证

GitHub 版本不提交 `vendor` 二进制依赖。可执行 `python -m pip install -r requirements-optional.txt` 安装 NumPy 2.2.6，用于全分辨率深度投影的可选加速；不安装时自动回退到标准库算法。设置环境变量 `SPIDER_DEPTH_ACCEL=0` 可进行同场对照，不减少图像像素、碰撞检查或物理采样。

```powershell
python -m unittest discover -s tests -v
python tools/benchmark_depth.py
python tools/scan_clearance.py
python tools/run_tests.py forward backward --gait tripod --speed .06
python tools/run_tests.py forward --si --speed .05
python tools/run_tests.py terrain_flat --gait wave
python tools/run_tests.py terrain_steps terrain_rubble_23 terrain_deep_gap
python tools/run_tests.py action_cycles
python tools/run_rc12_suite.py flat terrain actions robustness
```

每个测试使用新世界、独立端口和独立进程，保存源码快照、配置、run ID、25 Hz CSV、8 ms 事件、JSON 判据及图像。测试时不要编辑其源码或参数。若要并行运行，使用独立工程目录；验收脚本的 `--resume` 可以继续已记录的矩阵。

重复动作出现物理安全检查失败时，后续重复项标为未运行；不会计入成功率。物理检查安全但未完成任务的情况仍继续重复，保留每次失败。项目属于仿真候选版，200 元实物成本目标尚未验证，本阶段不采购。

速度反馈在大幅换向时重新开始统计，给正常减速和反向留出时间。持续跟踪不足触发停车后，先停止发起新摆腿，尝试在 2 秒内落脚，再锁定安全停车；超时会报告 `speed_stop_touchdown_timeout`。自动地形模式的 Ripple 首次速度不足会降为 Wave，60 秒内不再自动尝试 Ripple。手动锁定步态保留完整失败判据。

实验跳跃执行前要求六足接触、倾斜不超过 3°、悬挂未到止挡，并对蹲伏至伸展的姿态包络检查关节余量。未腾空或落地失败会进入恢复流程。地形摆腿基础净空调整为 18 mm，仍按沿途高程增加抬脚高度；高抬腿的上升、顶部和下降段重新分配时间以限制峰值速度与加速度。
