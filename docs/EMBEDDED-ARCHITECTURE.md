# 嵌入式软硬件架构与 MCU / FreeRTOS 移植说明

本文把 SpiderBot-RC12 的 Webots 控制器映射到一套可答辩的实机划分：STM32H743 做 8 ms 运动控制，ESP32-S3 做相机与 Wi-Fi，腿和轮走总线舵机 / 轮毂驱动。文中的 WCET、带宽和图像大小是**分配预算**，不是已在芯片上测得的时间或流量。

仿真侧的字节合同在 [lib/embedded_protocol.py](../lib/embedded_protocol.py)，运动学与整机姿态求解在 [lib/kinematics.py](../lib/kinematics.py) 与 [lib/body_controller.py](../lib/body_controller.py)。MCU 参考实现在 [firmware/](../firmware/)，无 `malloc`，协议帧字节与 Python 一致，29 自由度单精度正/逆运动学与差速轮解算与 Python 误差小于 $10^{-5}$ rad/m。电池焦耳积分和温升积分仍在 [lib/embedded_runtime.py](../lib/embedded_runtime.py)；C 模块消费 SOC 和温度告警，并给出同一套速度比例。

## 1. 分层映射

```mermaid
flowchart LR
  subgraph host [仿真或上位机]
    GCS[ground_station.py HTTP 8765]
    PY[controller_v3.py 8 ms]
  end
  subgraph link [链路]
    UDP[UDP 47800 / 47801 CRC-16]
  end
  subgraph mcu [实机]
    ESP[ESP32-S3 相机与 Wi-Fi]
    STM[STM32H743 运动控制]
    BUS[总线舵机 24 关节 + 轮毂 4]
  end
  GCS <-- UDP --> ESP
  PY --- UDP
  ESP <-- 命令队列 --> STM
  STM --> BUS
```

| Webots / Python | 实机 |
|---|---|
| `controllers/spider_controller/controller_v3.py` 的 8 ms 循环 | `Task_Control_125Hz`（调用 `spider_control_step_once`） |
| `kinematics.py` + `BodyController.solve` + `MorphController.differential` | `spider_kinematics.c`（`spider_pose_solve_6legs`、`spider_leg_inverse`、`spider_wheel_differential`） |
| `FrameDecoder`、`pack_*` | `spider_decoder_t`、`spider_pack_*` |
| `EmbeddedRuntime` 看门狗与周期统计 | `spider_watchdog_t`、`spider_cycle_monitor_t` |
| UDP 47801 机器人 / 47800 地面站 | ESP32-S3 Wi-Fi UDP，不走经典 CAN |
| 320×200 相机，`camera_period_s = 0.2` | ESP32-S3 编码后按 900 字节分包 |
| 24 个腿关节 | 总线舵机 |
| 4 个轮毂，半径 0.020 m | 轮毂驱动，加速度预算 22 rad/s² |
| 桅杆俯仰 | 一路总线舵机，限位 −1.45 到 +0.05 rad |
| `ground_station.py` | 答辩用的操作员电脑 |

RC12 世界仍加载 `protos/SpiderBot.proto`。只有发现 `wheel_FL/FR/RL/RR`、对应传感器和 `mast_pitch` 时，控制器才打开 Morph 路径。

## 2. FreeRTOS 任务预算

控制周期 8 ms，即 125 Hz。下表是分配给各任务的优先级、栈和最坏执行时间，用来说明 CPU 还剩多少，不是示波器测量。

| 任务 | 频率 | 优先级 | 栈（字） | WCET 预算 | CPU 预算 |
|---|---|---|---|---|---|
| `Task_Control_125Hz` | 125 Hz | 5 | 512 | 2500 µs | 31.25% |
| `Task_Comms_RX` | 事件，按 200 包/s 估算 | 4 | 384 | 400 µs | 8% |
| `Task_Watchdog_50Hz` | 50 Hz | 3 | 256 | 200 µs | 1% |
| `Task_Telemetry_12Hz` | 12 Hz | 2 | 384 | 800 µs | 0.96% |

合计约 41%。控制任务不阻塞在串口或套接字上；通信任务只把短命令送进队列。`spider_decoder_t` 约 9 KB，放静态区，不放进 384 字的通信栈。周期统计保留最近 250 拍（2 秒）。超过 `1.25 × 8 ms = 10 ms` 记一次超限。

参考骨架是 [firmware/freertos_tasks_template.c](../firmware/freertos_tasks_template.c)。未定义 `SPIDER_FREERTOS_AVAILABLE` 时用空函数占位，主机上可以 `-c` 编译。

## 3. 总线与链路带宽

应用层每拍要刷新 24 个腿关节和 4 个轮。每个目标按 4 字节位置或速度估算：

`(24 + 4) × 4 × 125 = 14000` 字节/秒。

### 经典 CAN，1 Mbit/s

一关节一帧时，24 × 125 = 3000 帧/秒。标准帧加填充大约 130 bit，1 Mbit/s 大约能过 7700 短帧/秒，3000 / 7700 ≈ 39%。有效载荷 24 × 4 × 125 = 12 kB/s，只占带宽的约 10%。绑定约束是帧率，不是字节数。轮命令若再各占一帧，再加 500 帧/秒。

### CAN-FD

64 字节数据场可以把多关节打进同一帧。96 字节腿目标大约两帧，加轮目标后每 8 ms 数帧以内，125 Hz 下大约几百帧/秒。预算上明显松于经典 CAN。

### RS485 1 Mbit/s，8N1，半双工

字节率约 100 kB/s。14 kB/s 应用载荷约占 14%。半双工还要回读位置，若回包与命令同量级，预算约 28%，再留出转向间隔。CRC-16 的 UDP 帧不叠在这条总线上。

### 地面站帧开销

帧布局：`AA 55 | MsgID u8 | Seq u16le | Len u16le | Payload | CRC16 u16le`。CRC-16/CCITT-FALSE，多项式 0x1021，初值 0xFFFF，不反射，不异或输出，覆盖魔数在内的全部前序字节。`crc16(b"123456789") = 0x29B1`。固定开销 9 字节。

| 帧 | 载荷 | 线上长度 | 开销占比 |
|---|---|---|---|
| 速度 `0x10` | 12 | 21 | 43% |
| 形态 `0x11` | 1 | 10 | 90% |
| 故障 `0x12` | 2 | 11 | 82% |
| 任务 `0x13` | 1 | 10 | 90% |
| 心跳 `0x20` | 4 | 13 | 69% |

地面站约 10 Hz 重发速度和心跳，二者合计约 340 字节/秒。12 Hz 遥测若每包 1 KB 量级，约 12 KB/s。这条流量走 Wi-Fi UDP。

### 5 Hz 图传

仿真相机 320×200，原始 RGBA 为 `320 × 200 × 4 = 256000` 字节/帧。控制器发送的是 PNG 分包，不是原始 RGBA。每片载荷上限 900 字节，前面有 10 字节 `<HHHI` 头（帧号、片号、片数、总长）。

按一张约 20 KB 的 PNG、5 Hz 估算：`20 × 1024 × 5 × 8 ≈ 0.8 Mbit/s`。这是预算，不是某次仿真测到的 PNG 大小。图传留在 ESP32-S3 的 Wi-Fi 上，不进经典 CAN。

## 4. 安全与降级

```mermaid
stateDiagram-v2
  [*] --> Run
  Run --> LinkLoss: 看门狗超过 500 ms
  LinkLoss --> Run: 新的有效帧
  Run --> FootFault: FR 接触通道被注入断线
  FootFault --> Run: 清除故障
  Run --> DepthSkip: 深度黑屏或桅杆竖起
  DepthSkip --> Run: 清除且桅杆回位
  Run --> Slow: SOC 低于 8% 或低电或过温
  Slow --> Run: 告警解除
```

速度比例与 Python 一致，且只由电量和温度决定：

| 条件 | `speed_scale` |
|---|---|
| 正常 | 1.0 |
| SOC &lt; 0.08，或低电位置位 | 0.25 |
| 温度告警，且上面没有更小的比例 | 不超过 0.7 |
| 温度限制 | 不超过 0.4 |
| 足端断线、深度黑屏 | 不改变比例 |

看门狗默认 500 ms。第一次 `feed` 之前视为未武装，`expired` 为假，避免没有地面站时一上电就清空指令。超时后控制器丢掉 UDP 速度指令；键盘仍然优先。相等的 500 ms 不算超时，必须严格大于。

故障位：

| 注入名 | 代码 | 控制器行为 |
|---|---|---|
| `foot_sensor_dropout` | 1 | 强制 FR 接触为假。若该足仍有载荷并持续 0.3 s，步态把它记为 `sensor_fault`：保持站高，不探地，不为此进入恢复 |
| `depth_blackout` | 2 | 跳过深度。桅杆绝对角度大于 0.05 rad 时同样跳过 |
| `low_battery` | 3 | 速度比例 0.25。Python 功率模型还会把 SOC 钳到不超过 0.05 |
| `clear` | 0 | 清空故障位 |

低电和过温同时存在时取更小的比例。足端断线和深度黑屏不降速，避免一个传感器位把巡航速度改掉。

## 5. 选型参考

价格和供货不在本仓库的验收范围内。200 元实物目标仍未验证。下表只说明功能划分。

| 功能 | 参考器件 | 理由 |
|---|---|---|
| 8 ms 运动控制、CAN 或 RS485 主机 | STM32H743 | 有 FPU，主频余量覆盖约 41% 的分配预算 |
| 相机、PNG、Wi-Fi UDP | ESP32-S3 | 图传和 0.8 Mbit/s 预算不占用控制 CAN |
| 24 个腿关节 + 桅杆 | 总线舵机 | 与 125 Hz 的 14 kB/s 量级匹配；RS485 半双工或 CAN-FD 均可 |
| 4 个驱动轮 | 轮毂电机驱动 | 仿真中半径 0.020 m，巡航 0.75 m/s，轮加速度 22 rad/s² |
| 姿态 | IMU | 与仿真中的滚转俯仰航向对应 |
| 操作员界面 | 浏览器地面站 | 仅 Python 标准库，HTTP 8765 |

电池模型使用 `config_morph.json` 的 3S 参数：2200 mAh，满电 12.6 V，放空 9.9 V。温度告警 70 °C，限制 85 °C。这些常数属于仿真模型，移植时要换成实机的采样公式。

## 6. 答辩问答

**为什么主体是 Python，还提供 C？**  
Webots 控制器和地面站用 Python。`firmware/` 是给 MCU 移植看的参考：不仅有同一套协议编解码、CRC-16、看门狗和速度比例，还包含完整的单精度 29 自由度正/逆运动学、六腿整机姿态 + 踝保平求解（`spider_pose_solve_6legs`）与四轮差速解算（`spider_wheel_differential`），主机单测跨进程逐项校验两边字节与浮点输出。

**为什么不能 malloc？**  
8 ms 任务使用静态解码缓冲和固定 250 拍的周期数组。解码器容量是 `7 + 8192 + 2` 字节，长度字段超过 8192 记一次 CRC 失败并丢弃 1 字节，不等待。

**半包和粘包怎么处理？**  
线性缓冲寻找 `AA 55`。不足一帧就留下；CRC 错误或超长长度丢 1 字节重同步。序号缺口按报文号分开统计，只累计大于 0 且小于 1000 的缺口。某个报文的第一帧不记丢包。

**图传为什么不进 CAN？**  
一张未压缩的 320×200 RGBA 就是 256 KB。即便压成约 20 KB 的 PNG，5 Hz 也大约 0.8 Mbit/s，和 3000 帧/秒的关节命令抢经典 CAN 不合适。

**RC12 会不会被 Morph 参数改掉？**  
不会。高速电机和步态覆盖只写在 `config_morph.json`，并且只在 Morph 设备探测成功后合并。`config.json`、`GAIT-PARAMETERS.json`、`protos/SpiderBot.proto` 保持基线。

**重复双击启动器会怎样？**  
8765 已可连接时，启动器和地面站都打开浏览器并以 0 退出。UDP 47800 被别的程序占用、HTTP 又没起来时，地面站打印端口占用并返回 1。

**巡猎任务在协议里怎么表示？**  
`MSG_MISSION_CTRL` 的 action 在原有 0 停 / 1 起 / 2 急停之外新增 **3 = hunt**；`lib/embedded_protocol.py`、`firmware/spider_protocol.h/.c`、`firmware/freertos_tasks_template.c` 与 C 互测（`tests/test_c_firmware_interop.py`）同步；C 侧对未知/越界 action 仍按原规则拒绝。巡猎状态机在 `lib/hunt_mission.py`，输入仍是相机信标（`area_ratio`/`cx_norm`/`cy_norm`）与 `range_front`，输出 `{active,phase,vx,wz,morph,terrain,done,sprint,range}`；`sprint=true` 时控制器把轮加速切到 90 rad/s²、相机降到 64 ms。

**巡猎为什么没有云台锁定段？**  
对照比特的巡猎蜘蛛（发现→发射捕网），捕网就是终止条件；`HOLD/SENTRY_GIMBAL` 锁定只保留给哨兵模式。巡猎流程：SCAN（用腿原地转）→ CHASE（收腿上车、1.4 m/s）→ CAPTURE（1.25 m / 0.18 / 0.20 s 后射网，制动 0.90 s）→ DONE。多机场景（`worlds/nest_arena.wbt`）里守卫生成时带 `link:false`、`no_emitter:true`，不抢地面站与频道；PROTO 的 `name` 字段用于区分机器人实例。

**足端/外观改了对固件契约有什么影响？**  
29 自由度口径不变：每腿 4 主动 + 3 被动（踝侧滚、悬挂、分趾趾关节）。分趾趾关节是纯弹性的 HingeJoint（无电机），不占控制通道；`spider_kinematics.c` 的 24 主动关节解算不变。`foot|floor` 接触材料与摩擦在 `config_morph.json` 的 `foot` 段；`config.json` 与 RC12 模型不变。
