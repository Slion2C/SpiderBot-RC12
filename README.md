# SpiderBot RC12

29 自由度轮足机器人：24 个腿关节、4 个轮毂、1 个桅杆俯仰。在 Webots R2025a 里切换五种形态，并用本机地面站做嵌入式链路答辩。原 RC12 六足验收保持不变，见文末。`config.json` 与 `protos/SpiderBot.proto` 未改。

## 五态

| 形态 | 按键 | 行为 |
|---|---|---|
| 轮式 `WHEEL_ROVER` | V | 四轮差速，腿收拢，桅杆折叠 |
| 六足 `HEXAPOD_WALK` | H | 展开站立后按 Morph 步态行走 |
| 低姿 `STEALTH_CRAWL` | X | 72 mm 站高，Tripod，过 175 mm 门洞 |
| 哨兵 `SENTRY_GIMBAL` | G | 足端锁地，机身扫描红色信标 |
| 招手 `WAVE_GREET` | B | 重心移入五足支撑后抬起 FR |

K 启动或中止自动赛道。地面站按钮发送同一组形态名，`自动答辩剧本` 发送 `{mission: "start"}`。

## 一键启动

- Windows 双击：`Launch-Morph-Capstone.cmd`
- 跨平台（Windows / Linux / macOS）：`python tools/launch_capstone.py`（可选 `--world capstone|sandbox|demo|terrain`、`--no-gcs`、`--dry-run`）

启动器自动重建 Morph 模型、按需启动地面站，并打开 `worlds/capstone_morph_arena.wbt`（可用 `WEBOTS_HOME` 或 `WEBOTS_BIN` 指定安装位置）。8765 已在监听时只打开浏览器，不再启动第二个地面站。

地面站：<http://127.0.0.1:8765>（机器人 UDP 47801，地面站 UDP 47800），提供实时 FPV 图传与信标框、功耗/速度/8 ms 周期抖动双通道示波器、控制源仲裁徽章（地面站 UDP / 键盘优先 / 自动剧本 / 看门狗超时）、六足接触与 `sensor_fault` 容错指示及在线故障注入。重复运行时若 HTTP 已存活则退出码 0；UDP 端口被占用时打印占用信息并退出码 1。

## 档位 2 实测

| 项目 | 结果 |
|---|---|
| 轮式巡航稳态 | 0.750 m/s（垂向颠簸 0.000 mm，巡航倾角 < 0.01°） |
| Morph 六足平地均值 / 指令上限 | 0.143 m/s（窗口均值）/ 0.180 m/s（平地指令）、1.05 rad/s（转向） |
| 5.2 m 五阶段全赛道 | **56.2 s**，终点 x = 5.148 m，任务 DONE，信标闭环锁定，无自碰撞 |
| 沙盒 / 全赛道最大倾角 | 8.83° / **2.89°** |
| RC12 平地基线 | 75.2 mm/s，与 `92869bb` 一致 |

证据在 `results/morph-verify-20261204-081332` 和 `results/acceptance-speed-recheck`。单元测试 102 项，覆盖控制器安全判据、Morph 状态机、哨兵云台视觉伺服/手动指向、C99 协议与运动学跨进程互测、地面站遥测历史与端口保护。

## 固件与架构

- [firmware/](firmware/)：无 `malloc` 的 ANSI C99 参考固件，含与 [lib/embedded_protocol.py](lib/embedded_protocol.py) 字节一致的二进制协议、看门狗/8 ms 周期统计，以及与 Python 误差 $< 10^{-5}$ 的单精度 29 自由度正/逆运动学与差速轮解算（`spider_kinematics.c`）。`firmware/freertos_tasks_template.c` 串联了 125 Hz 控制步进并在无 RTOS 头文件时可独立编译审阅。
- [docs/EMBEDDED-ARCHITECTURE.md](docs/EMBEDDED-ARCHITECTURE.md)：STM32H743 + ESP32-S3 映射、任务预算、总线带宽、降级状态机、选型与问答。

```powershell
D:\Webots\msys64\mingw64\bin\gcc.exe -std=c99 -O2 -Wall -Wextra -Werror firmware\spider_protocol.c firmware\spider_watchdog.c firmware\spider_kinematics.c firmware\test_c_interop.c -lm -o firmware\build\test_c_interop.exe
.\firmware\build\test_c_interop.exe --self-test
python -m unittest discover -s tests -v
```

---

## 原 RC12 六足验收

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
