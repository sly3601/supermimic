# SYSU219 SuperMimic 真机工作区

**数字键 5** 使用 SuperMimic 平地 V1。2026 年 12 月 18 日部署的是第 4200 轮单帧策略，检查点 SHA256 前缀为 `cf423efd5e79`。实际部署版本以[模型清单](ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/model/pure_hybrid_gait_key5.json)和启动日志为准。启动时指定 `policy:=flat_v1`，固定站立后按 `5`。控制器沿用成品 PPO 3 号的上层控制接口，模型权重来自 SuperMimic。停止指令下收步站定。缺少模型或接口不匹配时拒绝启动。

`policy:=hybrid` 使用原有站姿和步态时钟，保留 3 号（第 7625 轮）、4 号（第 10225 轮）和原有 6、7、9 号。此模式不再加载 5 号。原 5 号第 9750 轮的 741 维输入与平地 V1 不兼容。

## 导出 V1

在训练工作区运行，替换示例路径。检查点旁要保留同一轮训练的 `config.json`，且策略已实际更新。5 号的 ROS2 输入接口保持为 `sysu219.supermimic_flat76_history10.v1`。导出兼容的 `sysu219.supermimic_flat76_single.v1` 单帧策略时，工具会在 ONNX 内选取最新 76 维，并在清单中记录 `actor_history_length=1`。旧 9 号、仅世界模型预热的检查点以及 PPO 模型均不能导入 5 号。

```bash
cd /home/yzz/supermimic_training
/home/yzz/.local/anaconda3/envs/isaaclab/bin/python -B tools/export_supermimic_policy.py \
  /实际路径/model_轮号.pt --slot 5
```

导出工具会在本工作区控制器包的 `model/` 中生成 `pure_hybrid_gait_key5.onnx` 和 `pure_hybrid_gait_key5.json`。首次添加文件要重新构建并检查安装目录中的模型与清单成对更新。启动前校验编号、接口摘要、模型与清单是否相符，控制器再校验 ONNX 元数据、名称和维度。5 号的输入为 `obs[1,760]`，输出为 `actions[1,12]`，均为 float32。

## 编译

在真机的新终端进入本工作区。沿用原工程的 ROS 2 Humble、ONNX Runtime 1.18.1（`/opt/onnxruntime`）、ROS 2 `serial`、Eigen3 和 yaml-cpp。

```bash
cd /home/yzz/supermimic
source /opt/ros/humble/setup.bash
```

首次构建时，从下面两种完整构建方式中选一种。工程放在其他位置时，把上面的 `cd` 改成实际路径。

### 普通并行构建

```bash
colcon build \
  --base-paths ros2_ws/src \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 低负载串行构建

每次构建一个包，每个包最多运行一个编译任务。

```bash
MAKEFLAGS="-j1 -l1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build \
  --base-paths ros2_ws/src \
  --executor sequential \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 启动

在实际编译目录打开新终端执行 `source install/setup.bash`。先验证仿真。以下两种启动方式二选一，键盘节点在另一个终端加载同一环境后运行。

| 用途 | 命令 |
|---|---|
| Gazebo | `ros2 launch sysu219_guide_controller gazebo.launch.py policy:=flat_v1` |
| 真机 | `ros2 launch sysu219_guide_controller robot_hardware.launch.py policy:=flat_v1` |
| 键盘 | `ros2 run keyboard_input keyboard_input` |

- 每次等姿态到位再按 `2`，依次全趴、半趴、固定站立。站稳后按 `5`。
- `W/S` 前后，`Z/C` 左右，`A/D` 转向。可以组合，平移合速度上限 0.15 m/s，转向上限 0.30 rad/s。
- 空格清零运动请求。收步后站定，`2` 返回固定站立，`8` 半趴后全趴，`1` 被动阻尼。
- 回到旧模型时用 `policy:=hybrid` 单独启动，固定站立后按原键位。旧 3、4 号保留零速踏步和历史帧输入。

## 成品 PPO 3 号与 SuperMimic 5 号的对应关系

下表描述配置和源码执行路径。验收结果只属于 PPO 3 号。

对照时需区分两套姿态微调计算。本机 Isaac 复验中，原生 PPO 和 SuperMimic 训练环境的额外姿态力矩均为零，记录见[训练端足端行核查](../supermimic_training/V1_PPO_环境对照.md#成品训练端的姿态微调问题)。ROS 2 沿用 PPO 3 号自己的雅可比与承重判断。V1 检查每个原始动作是否为有限值且落在 [−3, 3] 内，拒绝越界动作。换算为关节目标后执行原有关节限位、转速与力矩保护。

| 环节 | 5 号的实现及启用条件 |
|---|---|
| 模型 | 只加载独立 SuperMimic Actor。共用原有 `FlatPpoTracker` 执行器，真机不加载世界模型、Critic 或 PPO 权重。 |
| 每帧 76 维 | 依次为三轴角速度、重力方向、三轴运动指令、12 个关节相对位置、12 个关节速度、12 个上次动作、26 个步态参考、3 个 InEKF 速度、目标俯仰和航向误差。无 XYZ 位置或原始加速度。 |
| 观测输入 | 控制器每次进入行走时用首帧填满十帧，之后每 20 ms 追加当前帧，按从旧到新排列为 760 维。当前 5 号单帧策略仅使用最新帧 `obs[:, 684:760]`，包含三轴指令和航向误差。 |
| 速度和航向 | 主里程计沿用 InEKF。真机按已有 IMU 与关节反馈序号识别新帧，最短修正间隔 4 ms。策略每 20 ms 在当前航向坐标取 XY 速度和世界 Z 速度，按 10 Hz 低通。入场后锁定 IMU 航向，随后积分整形后的转向指令，回传最短角差。 |
| 站姿与步态 | 使用 3 号水平固定站姿，横滚、俯仰目标均为 0°。左前与右后同相，右前与左后同相。周期 0.99 s，支撑 0.66 s，摆动 0.33 s，摆线抬高 7 cm。按下一次策略更新预览触地，未获准抬脚时保持支撑。 |
| 起停与落脚 | 平移、转向分别按 0.50 m/s² 和 0.75 rad/s² 限制变化。按关节几何计算整机质心前后位置，对名义落点作不超过 35 mm 的平滑补偿。零指令先完成已有摆动，若尚未收回名义姿势，允许在 1.5 s 内按条件补至多两次半高纠偏摆动。 |
| 关节目标 | 50 Hz 输出按髋、大腿、小腿分组，每组顺序为 FL、FR、RL、RR，乘 0.25 rad 后叠加水平站姿，关节限位、0.5 s 入场过渡、250 Hz 两级目标滤波和力矩限幅沿用成品接口。 |
| 5 号计时 | 每次进入行走时从第 0 拍开始。250 Hz 主控的每次有效回调更新一次滤波，第 0、5、10… 拍推理并更新历史。步态时钟和足端参考共用该拍数。滤波采用相邻回调的真实时间差，提前几微秒不会跳拍。迟到时不连续补发动作，时间停滞、倒退或间隔超过 20 ms 走故障处理。 |
| 关节增益 | 5 号行走使用 3 号实际生效的全腿 Kp 260、Kd 4.6。原 PPO 清单中的 3.8 在其代码里按模型指纹覆盖，5 号的清单直接记录 4.6。固定站立仍为 260/3.8，承重腿不额外增加 Kp。 |
| 三轴姿态微调 | 在 `launch/flat_v1.yaml` 固定成品的角度增益 12、12、4 和角速度增益 18.5、18.5、10.5。进场 0.5 s 后，250 Hz 控制器只给计划支撑且观测确认承重的脚分配补偿，限制力矩、变化率及 PD 与前馈合量。沿用单关节额外前馈 20.5 N·m 上限。 |
| 承重判断 | 真机使用原有电机反馈和雅可比估计支撑。该估计只参与微调，不替代主里程计。Gazebo 还须有接触插件确认。观测无效、支持不足、计算超过 600 µs 或退出行走时清零额外前馈。 |
| 检查生效 | 真机启动日志的 `[INEKF_FRESH]` 显示序号来源，缺少信号时会报告回退。切入 5 号后第一次写入非零姿态补偿时输出 `[SuperMimic V1] 首帧非零姿态补偿`。单看模型加载成功不能证明微调已经生效。 |

### 运动指令与训练的区别

- 5 号沿用成品 3 号的两档输入。带按键标记的 `/trotting_motion_input` 平移合速度上限为 0.15 m/s，未带标记的外部发布者为 0.20 m/s。两者都将前后、横移合成向量，超限时等比例缩小，保留方向。转向独立限幅到 ±0.30 rad/s。键盘两轴同时按满时，每个方向约 0.106 m/s。导出清单中的 0.15 m/s 描述键盘演示范围。
- 训练时局部足端参考按 0.18 s 时间常数平滑速度指令。ROS 2 沿用 PPO 真机做法，每 20 ms 先按上述加速度限制更新指令，更新结果直接交给足端规划，避免叠加第二层指令滤波。两端的起停瞬态会有差异。InEKF 速度的 10 Hz 滤波和关节目标滤波是独立环节，均保留。

### 保留的差异与边界

- 5 号只提供成品 3 号的行走路径。9 号位置速度 PD、额外支撑增益、历史速度估计器和在线 MPC/WBC 均不参与 5 号的控制。
- 姿态微调采用成品默认值，参数在启动时读取。PPO 的在线调参窗、打分窗、单点悬挂试验、其他对照策略与采集工具不属于这条行走控制链，未新增到 5 号。
- V1 的 Gazebo 场景 `launch/flat_v1.world` 与成品 PPO 的 `slippery_ground.world` 逐字节相同，地面双向摩擦系数均为 0.35。姿态补偿分配使用 0.28。旧模式仍用原有的 0.45 地面。
- 只在上层读取已有传感接口并生成关节目标、PD 增益与微调前馈。硬件驱动、串口、MIT 编码、电机零偏、物理参数、关节保护与 500 Hz 硬件读写均沿用本工作区。
