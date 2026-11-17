# 六足机器人 GitHub 源码核对与 SpiderBot 参考建议

检索日期：2026-11-10。读取了公开仓库的 README、目录、许可证和关键源码，共核对9个主仓库及Interbotix控制工具库。以下是源码审阅结论；没有在本机安装ROS、执行第三方机器人程序或复现其物理性能。

## 优先参考的项目

| 项目 | 核实的能力 | 对当前工程的价值 | 条件与限制 |
|---|---|---|---|
| [Interbotix/interbotix_ros_crawlers](https://github.com/Interbotix/interbotix_ros_crawlers)＋[interbotix_ros_toolboxes](https://github.com/Interbotix/interbotix_ros_toolboxes) | 六足模型、Gazebo配置、Python姿态与行走接口；有非平整地面三脚步态 | 优先参考各腿分别下降、按实际承重结束落脚的组织方式 | 顶层BSD-3-Clause。核心依赖ROS/Dynamixel，不是Webots控制器；其电流阈值不是牛顿单位，不能直接替换我们的脚底力阈值。 |
| [dmweis/Hopper_ROS](https://github.com/dmweis/Hopper_ROS) | Python六足控制；包含touch_walker、blind_climb、scan_climb及腿部碰撞服务接口 | 优先参考“抬脚—向前—按接触停止下降”、分腿攀爬与机身移动的接口拆分 | MIT。README运行环境是ROS Kinetic/Ubuntu Xenial；部分攀爬是按给定障碍高度执行的脚本，不等于任意地形自主通行。 |
| [KevinOchs/hexapod_ros](https://github.com/KevinOchs/hexapod_ros) | 三脚与Ripple、IK、3/4关节腿结构、可选IMU机身调平、ROS建图接口 | 对照主动踝角度关系、机身补偿、腿/机身/伺服分层；与我们每腿4个主动关节较接近 | 顶层LICENSE为BSD三条款形式，仓库还包含第三方SDK。ROS Indigo年代代码；步态计算里程计不能替代我们的实测接触锚点估计。 |
| [mithi/hexapod-robot-simulator](https://github.com/mithi/hexapod-robot-simulator)／[mithi/hexapod](https://github.com/mithi/hexapod) | Python版及JavaScript版FK/IK、几何支撑与步态可视化；JS版展示Ripple与Tripod | 作为独立的运动学交叉检查，以及腿长、展开角、关节方向的可视化参考 | Python版MIT，JS版Apache-2.0。主要为运动学/几何仿真，不能据此判断力矩、摩擦、碰撞或越障性能。 |
| [HumaRobotics/phantomx_gazebo](https://github.com/HumaRobotics/phantomx_gazebo) | PhantomX六足Gazebo场景、Python关节与行走接口 | 参考URDF、模型与控制器配置的组织方式 | 顶层Simplified BSD（二条款）。依赖其他PhantomX包；README明确说明仿真代码还不能直接照搬到实物。 |

## Webots与研究代码

[XuelongSun/HexapodWebots](https://github.com/XuelongSun/HexapodWebots) 是最贴近当前平台的入门对照：Python控制器包含FK、身体IK和IK三脚步态，附中文视频教程。已读取的仓库中未发现明确许可证；可阅读学习其建模与坐标处理，不能仅因公开可见就当作已获复制分发授权。其源码展示的能力不能证明具备接触闭环、复杂地形落脚或可靠台阶上下。

[gsartoretti/TRO2018-hexapodLearning](https://github.com/gsartoretti/TRO2018-hexapodLearning) 包含六足身体稳定的分布式/集中式强化学习、支撑面高度、雅可比修正与重力补偿代码。README说明低层`hebiapi`模块没有公开，且本次未发现明确顶层许可证，故只作为算法研究线索，不作为可直接运行的现成方案。

[twwawy/Hexapod-Robot](https://github.com/twwawy/Hexapod-Robot) 的结构与我们当前问题很接近：18关节平台、触地适应、身体姿态控制、工作空间限制，另有MuJoCo/MJX训练与Jetson/STM32执行计划。README明确区分“代码实现”和“仍需实物验证”，并指出其部分Simulink指标来自固定机身模型。未找到明确顶层许可证，也未复现其自由行走结果；适合参考模块设计，不据此认定其已经可靠通过复杂地形。

## 已定位的关键源码

1. **Interbotix非平整地面实现**：[hexapod.py 的 move_in_world_rough](https://github.com/Interbotix/interbotix_ros_toolboxes/blob/af96d28bcdf23fccd94a922bd23fb74f8156d914/interbotix_xs_toolbox/interbotix_xs_modules/src/interbotix_xs_modules/hexapod.py#L538)。第597行起逐腿下落，第612行起读取femur电流决定停止下降。其循环还含固定等待时间、无全局5秒恢复预算；当前工程应保留自己的超时、力/地图检查和工作空间限位。
2. **Interbotix示例**：[uneven_terrain.py](https://github.com/Interbotix/interbotix_ros_crawlers/blob/eac72c7ae88715d87c4a59a6852a6a6b2032482f/interbotix_ros_xshexapods/examples/python_demos/uneven_terrain.py)。示例每两个周期重设脚点以抑制漂移。我们不能直接清空锚点或强改估计位姿；需要用真实移动身体/逐腿回中，重新确认接触后再更新锚点。
3. **Hopper触觉步态**：[touch_walker.py](https://github.com/dmweis/Hopper_ROS/blob/229d373305078640cd88984f12a9368f8ddf2347/hopper_climber/src/hopper_climber/touch_walker.py#L39)。第60、83行调用`move_legs_relative_until_hit`。这是值得参考的接口，是否可靠依赖底层接触判定，不能把服务名视为性能证明。
4. **Hopper攀爬流程**：[scan_climb.py](https://github.com/dmweis/Hopper_ROS/blob/229d373305078640cd88984f12a9368f8ddf2347/hopper_climber/src/hopper_climber/scan_climb.py#L113)。流程接收`obstacle_height`，安排身体和前/中/后腿运动；不能把这种给定高度流程等同于自主感知障碍。
5. **KevinOchs机身调平**：[control.cpp](https://github.com/KevinOchs/hexapod_ros/blob/3bfb202b6e4afa9589bbc15a09c220cc03655c59/hexapod_controller/src/control.cpp#L369)；**主动踝关系**：[ik.cpp](https://github.com/KevinOchs/hexapod_ros/blob/3bfb202b6e4afa9589bbc15a09c220cc03655c59/hexapod_controller/src/ik.cpp#L154)。坐标轴、符号和传感器模型与当前工程不同，借鉴前须通过自己的FK/IK和组合姿态测试。
6. **Webots身体IK**：[hexapod.py](https://github.com/XuelongSun/HexapodWebots/blob/a7a2cb2bd6b55dc3554869020d6974eb59414e2f/controllers/hexapod/hexapod.py#L147)。适合检查模型初始坐标和身体姿态变换；当前工程还需计入主动踝、被动侧滚和可测缓冲。
7. **Mithi支撑检查边界**：[HexapodSupportCheck.js](https://github.com/mithi/hexapod/blob/7adeb4bc4e3f4f7c10afcd0a3373d51bc21bbb1f/src/hexapod/solvers/ik/HexapodSupportCheck.js)。这段代码按离地腿数与左右分布提供粗检查，不是实际质量中心到真实接触凸包的5 mm裕量验收，不能替换当前Supervisor与接触规划。

## 对当前SpiderBot的实施建议

**优先采用“Interbotix的逐腿承重落脚思路＋Hopper的接触动作接口”，保留Webots和现有24主动关节模型。** 不需要为参考这些算法先迁移到ROS或Gazebo。

- 接触与落脚分开建模：每条摆腿独立记录提离地、提前触地、落脚受载和交接状态；在已验证的支撑和脚掌地图条件下结束下降。当前工程已有基础，可按这些项目的接口方式进一步整理。
- 将“机身偏差纠正”和“已经受载脚的保持”分开处理。当前RC9/RC10保留水平兼容落点、垂直锚点跟随实测地面，正是针对交接拖脚与高度上漂做的自有修复；不能倒称为已移植这些仓库源码。
- 对坡面/支撑等待，增加可验证的回中动作：先检查其他接触脚和质量中心裕量，再缓慢移动机身或重摆单脚；禁止通过重置参考中心/足端数组假装完成回中。
- 逐项对照已有测试：同一Webots模型和相同扭矩/质量，分别比较停车时间、实际支撑裕量、脚端滑移、估计高度漂移和整条路线完成。这样才能确认参考算法改善了当前问题。
- 当前控制器仍独立使用位置伺服，不把研究项目中的重力前馈直接叠加到Webots `setPosition`上。力矩模式需要独立验证。

本次只审阅和整理参考资料，未把第三方源码合入正在冻结测试的RC10，未安装其依赖。若后续复制获许可代码，应附原许可证与来源，并在相同验收条件下单独做对照。

## 记录与复查

GitHub公开API返回的更新时间反映仓库活动，不代表算法已被持续验证。上述老ROS项目多数依赖早期Ubuntu/ROS，运行迁移成本与算法参考价值分别评估。检索证据与已读源码的SHA-256留存在本次本地工作记录中；报告内链接可直接打开相应仓库与函数。



源码链接已固定到检索时的提交。9个主仓库中已读取的文件均核对Git blob校验值；Interbotix工具库的两份文件与固定提交的原始内容核对一致。
