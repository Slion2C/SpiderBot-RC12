# SpiderBot RC12

基于 Webots R2025a 和 Python 3.11 的六足侦察机器人仿真工程：六条腿、24 个主动关节、摄像头、深度感知和接触闭环控制。

**当前状态：RC12 候选版。** 平地前进/后退、台阶、浅沟、Wave、Ripple 六个场景本机复测通过；平地稳态 **75.2 mm/s**（指令 80，达 94%）。`0.09`–`0.10 m/s` 档已解除代码上限，但未达 90% 判据，实测平地上限约 75 mm/s。完全离地跳跃与碎石矩阵仍未验收。详见 [测试报告](TEST-REPORT-RC12.md)。

## 启动

1. 安装 Webots R2025a 和 Python 3.11，并确认终端可运行 `python`。
2. 可选：`python -m pip install -r requirements-optional.txt`，加速深度投影。不安装也可使用标准库回退。
3. 在项目根目录执行 `python tools/build_model.py`，重建本地模型、场景和 Python 运行路径。
4. 用 Webots 打开 `worlds/spider_demo.wbt`。复杂地形使用 `worlds/terrain_lab.wbt`。

Windows 默认 Webots 路径为 `D:\Webots`。该路径与本机一致；其他安装位置需修改启动脚本和测试工具中的 Webots 路径。模型资源均在本地，无需下载外部模型。

## 操作

| 按键 | 功能 |
|---|---|
| W / S | 前进 / 后退 |
| A / D | 左右转向 |
| Q / E | 左右横移 |
| C / T / J | 蹲伏 / 起身 / 抬身弹跳 |
| U / O | 地形模式上 / 下台阶任务 |
| 1 / 2 / 3 / 0 | Tripod / Ripple / Wave / 自适应 |
| 空格 / R | 停车 / 条件允许时重试恢复 |

完全离地跳跃是独立实验，没有默认快捷键。运行 `python tools/run_tests.py airborne_jump_experimental`；未达到 100 ms 六足同时离地会明确判为失败。

## 验证

```powershell
python -m unittest discover -s tests -v
python tools/scan_clearance.py
python tools/run_tests.py forward backward --gait tripod --speed .06
python tools/run_acceptance.py --fast          # 6 场景快速回归，约 10 分钟
python tools/run_acceptance.py                 # 全部 14 场景，串行，写入 results/acceptance/status.json
```

`run_acceptance.py` 逐场串行执行并汇总 `status.json`：**退出码 0 仅当全部场景通过**。请勿并行跑多个 Webots 实例——本机会间歇性出现 "No supervisor result"（`run_tests.py` 已内置单次自动重跑，但仍建议串行）。

测试使用独立 Supervisor 测量真实位姿和接触；普通控制器仅通过关节驱动机器人。质量为 1.8 kg，主关节扭矩 2.4 N·m；配置速度不能替代实测速度。

## 文件

- [开发交接文档](HANDOFF.md)：工程入口、证据边界、已知问题、待办优先级与复现命令。
- [详细中文使用说明](README-RC12.md)
- [当前测试结论](TEST-REPORT-RC12.md)和[机器可读测试索引](docs/acceptance-index.json)
- [步态配置](GAIT-PARAMETERS.json)与集中参数 `config.json`
- `lib/`：运动学、估计、感知、落脚、步态、速度与动作模块
- `controllers/`：机器人控制器和独立测量控制器
- `protos/`、`worlds/`：机器人模型与测试场景
- `tests/`、`tools/`：单元测试、模型生成和仿真测试
- [开源参考来源](OPEN-SOURCE-REFERENCES.md)与[第三方说明](THIRD-PARTY-NOTICES.md)

原始实物成本 200 元的目标尚未验证；本项目当前交付仿真模型与代码。
