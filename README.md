# SpiderBot RC12

29 自由度轮足机器人：24 个腿关节、4 个轮毂、1 个桅杆俯仰。在 Webots R2025a 里切换五种形态，并用本机地面站做嵌入式链路答辩。原 RC12 六足验收保持不变，见文末。`config.json` 与 `protos/SpiderBot.proto` 未改。

2026-12-15 升级（参考《三角洲行动》比特的机械蜘蛛）：外观重做为白甲 / 深骨架 / 关节圆盘 / 内置后甲板（原悬空顶板删除）；足端改为钢后掌 + 黑橡胶底 + 两爪分趾（被动趾关节，弹簧 0.15 N·m/rad、阻尼 0.003、限位 −0.55~+0.20 rad）；新增巡猎任务 `HUNT`（L 键：发现→1.4 m/s 追猎→1.25 m 捕网）与母巢多机场景。巡猎流程**不使用云台**；云台保留为哨兵模式（对应比特的哨兵蜘蛛）。六足 29 自由度是本项目平台与游戏四足设定的差异；不做爆炸/腐蚀、智能烟雾与投掷部署。

## 仿真环境与工具

| 项 | 使用到的软件 / 版本 | 说明 |
|---|---|---|
| 仿真软件 | **Webots R2025a**（Cyberbotics；<https://cyberbotics.com/>，发布页 <https://github.com/cyberbotics/webots/releases/tag/R2025a>） | 世界与 PROTO 文件头均为 `#VRML_SIM R2025a`；本机安装在 `D:\Webots`（可用 `WEBOTS_HOME` / `WEBOTS_BIN` 覆盖）；物理用 Webots 内置 ODE 引擎，渲染用其 OpenGL 视口；模型全部为本地原生几何体，无需下载外部模型/插件 |
| 脚本运行时 | **Python 3.11** | 控制器、地面站、验证与渲染脚本均用 Python 3.11；本机为 `D:\Python311\python.exe`，控制器在各自 `runtime.ini` 中指定解释器；除可选 `numpy`（`requirements-optional.txt`，深度投影加速，未装时走标准库回退）外均为标准库 |
| 固件校验 | C99（ANSI C）；本机 `D:\Webots\msys64\mingw64\bin\gcc.exe` | `firmware/` 参考固件无 `malloc`，与 Python 侧协议/运动学做跨进程互测（见下）；目标 MCU 映射与交叉编译方案见 `docs/EMBEDDED-ARCHITECTURE.md`，尚未上板 |
| 无头验收 | Webots CLI：`webots --batch --mode=fast --no-rendering` | 由 `tools/verify_morph_physics.py` 调用：不弹窗、快进、不渲染；判据由独立 Supervisor 用真值计算；结果写入 `results/morph-verify-*` |
| 现场演示 | `tools/launch_capstone.py --mode realtime` + `tools/ground_station.py`（HTTP 地面站，浏览器打开） | 启动器自动重建模型、拉起 Webots GUI 与地面站；8765 被占用时自动回退到下一个空闲端口 |
| 演示视频 | Webots R2025a 45° 固定机位实录 → Python（Pillow / imageio-ffmpeg）+ ffmpeg 合成 | 80.6 s / 1920×1080 / 25 fps / 无声版，在 `D:\robot\demo-video\out\spiderbot-showcase-45deg-silent.mp4`，已内嵌答辩 PPT 第 6 页 |
| 答辩 PPT | Python `python-pptx` 生成，视频内嵌 mp4；LibreOffice 仅用于逐页预览校验 | `D:\robot\pptx_rebuild\`（`update_deck2.py` → `restructure_v2.py` 管线），与仓库代码分开存放 |

验证平台为 Windows 11（本机）；跨平台启动器见下节。所有验收数字（75.6 s / 5.44 m / 2.96°、巡猎 4.6 s 等）均来自上表 Webots R2025a 的无头验收；仿真软件版本即此表所列，未使用其它仿真器或外部定位/动捕。

## 五态

| 形态 | 按键 | 行为 |
|---|---|---|
| 轮式 `WHEEL_ROVER` | V | 四轮差速，腿收拢，桅杆折叠 |
| 六足 `HEXAPOD_WALK` | H | 展开站立后按 Morph 步态行走 |
| 低姿 `STEALTH_CRAWL` | X | 72 mm 站高，Tripod，过 175 mm 门洞 |
| 哨兵 `SENTRY_GIMBAL` | G | 足端锁地，机身扫描红色信标 |
| 招手 `WAVE_GREET` | B | 重心移入五足支撑后抬起 FR |

K 启动或中止自动赛道；L 启动或中止巡猎任务。地面站按钮发送同一组形态名，`自动答辩剧本` 发送 `{mission: "start"}`，`巡猎蜘蛛` 发送 `{mission: "hunt"}`。巡猎状态机：`SCAN 发现 → CHASE 追猎（收腿上车、1.4 m/s、加速/制动 90 rad/s²）→ CAPTURE 捕网（距离 ≤1.25 m、中心偏差 ≤0.18、持续 0.20 s）→ DONE`；`capture_commit_s 0.90` 用于制动，末距约 0.78 m。巡猎时相机周期从 128 ms 降到 64 ms（15.6 Hz）。

## 一键启动

- Windows 双击：`Launch-Morph-Capstone.cmd`
- 跨平台（Windows / Linux / macOS）：`python tools/launch_capstone.py`（可选 `--world capstone|sandbox|hunt|nest|demo|terrain`、`--no-gcs`、`--dry-run`）

启动器自动重建 Morph 模型、按需启动地面站，并打开 `worlds/capstone_morph_arena.wbt`（可用 `WEBOTS_HOME` 或 `WEBOTS_BIN` 指定安装位置）。8765 已在监听时只打开浏览器，不再启动第二个地面站。

地面站：<http://127.0.0.1:8765>（机器人 UDP 47801，地面站 UDP 47800），提供实时 FPV 图传与信标框、功耗/速度/8 ms 周期抖动双通道示波器、控制源仲裁徽章（地面站 UDP / 键盘优先 / 自动剧本 / 看门狗超时）、六足接触与 `sensor_fault` 容错指示及在线故障注入。重复运行时若 HTTP 已存活则退出码 0；UDP 端口被占用时打印占用信息并退出码 1。若 8765 被**其它程序**占用（启动器探测 `/api/state` 不是本地面站），启动器会自动改用下一个空闲端口（如 8766）并打开对应 URL；`--dry-run` 会打印实际 `gcs_url`。

现场演示操作：双击 `Launch-Morph-Capstone.cmd`（会打开 Webots 与浏览器地面站）→ 在地面站点「自动答辩剧本」（或 Webots 里按 K）→ 跑完五态后点「巡猎蜘蛛」（或按 L，机器人在哨兵位对红灯塔射网）→ 手动 H/V 等形态。要看 1.4 m/s 追猎 0.9 m/s **蛇形靶**（含转向、近距减速、捕网），另开 `python tools/launch_capstone.py --world hunt`（在页面点「巡猎蜘蛛」或按 L）；巡猎验收证据在 `morph-verify-*` 的 `--only hunt` 目录。

## 档位 2 实测

| 项目 | 结果 |
|---|---|
| 轮式巡航稳态 | 0.750 m/s（垂向颠簸 0.000 mm，巡航倾角 < 0.01°） |
| Morph 六足平地均值 / 指令上限 | 0.164 m/s（窗口均值）/ 0.180 m/s（平地指令）、1.05 rad/s（转向） |
| 5.4 m 五阶段全赛道 | **75.6 s**，终点 x = 5.44 m，任务 DONE，信标闭环锁定，五态齐全，无自碰撞 |
| 巡猎（0.90 m/s 蛇形动态靶 ±0.6 m） | 捕获 **4.6 s**（4.60 s capture delta），峰值 **1.39 m/s**（极速 1.6 m/s），末距 **1.12 m**（1.25 m 射网+近距减速），倾角 0.07°，无自碰撞，相机 64 ms |
| 母巢多机（A + 两名守卫） | A 捕获 4.6 s；GUARD 前移 0.35 m、倾角 3.2°；无自碰撞 |
| 沙盒 / 全赛道最大倾角 | 8.83°（含哨兵云台俯仰）/ **2.96°** |
| RC12 平地基线 | 75.2 mm/s，与 `92869bb` 一致 |

证据（最终配置）在 `results/morph-verify-20261215-033433`（沙盒）、`results/morph-verify-20261215-033202`（全赛道）、`results/morph-verify-20261215-033401`（巡猎）、`results/morph-verify-20261215-033524`（母巢）。单元测试 121 项 / 15 个文件，覆盖控制器安全判据、Morph/巡猎状态机、哨兵云台视觉伺服/手动指向、C99 协议与运动学跨进程互测、地面站遥测历史与端口保护。

运行最新验证：`python tools/verify_morph_physics.py`（默认沙盒→全赛道→巡猎，全过才返回 0）、`python tools/verify_morph_physics.py --only nest`（母巢多机）。

轮式为四轮差速，**轮距 0.10 m、轴距缩短到 0.06 m**（轮 x=±0.03、y=±0.05；轮地接触各向异性 `[0.65, 0.18]`，纵向/横向），直行 0.75 m/s 不变；0.55 m/s、wz=0.8 时约 **44°/0.7 s** 的转向（轮距 > 轴距才有转向力矩；轮 y 不加大，避免抬高侧倾惯量拖慢六足）。巡猎靶改为 **0.9 m/s 蛇形（±0.6 m，约 2.4 m 波长）**，机器人按相机 `cx` 转向、近距减速、1.25 m 射网；SCAN 时靶冻结，失联 0.8 s 回 SCAN。`--world hunt` 看追猎；`--world capstone` 的 L 是哨兵位补网（靶距约 0.66 m）。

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



