# SYSU219 SuperMimic 真机工作区

从 `sysu219_mpc_ppo/ros2_ws` 复制的 ROS 2 Humble 工作区。键盘 `3` 和 `4` 分别加载原训练的第 **7625 轮**和第 **10225 轮**。键盘 `5` 加载带航向误差反馈的第 **46775 轮**。该 Actor 在固定 2 ms 仿真指令延迟、250 Hz 机身逐拍计分的 9 号平地任务中训练。这版采用 suspend 低头 3.41° 的训练目标，支撑相 20%–80% 的滑移惩罚为原权重 −5.0 的 10 倍，软着陆权重为 2.0，训练时四分之一的环境使用低摩擦平地。

真机代码与部署模型位于本目录的 `ros2_ws`。训练代码、检查点和模型导出工具位于同级的 `supermimic_training`。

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

### 已构建工作区的增量更新

如果这个工作区已经完成完整构建，更新控制器、描述包或键盘代码后，在仓库根目录执行增量构建。

```bash
MAKEFLAGS="-j1 -l1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build --executor sequential \
  --base-paths ros2_ws/src \
  --packages-select sysu219_guide_controller sysu219_description keyboard_input \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 真机启动

构建完成后，在加载本工作区的终端启动真机控制器。

```bash
cd /home/yzz/supermimic
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch sysu219_guide_controller robot_hardware.launch.py policy:=hybrid rviz:=true
```

## Gazebo 仿真

使用已有的 Gazebo Classic、`gazebo_ros` 和 `gazebo_ros2_control`。在独立终端加载本工作区并启动仿真。

```bash
cd /home/yzz/supermimic
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch sysu219_guide_controller gazebo.launch.py policy:=hybrid
```

## 键盘操作

真机和 Gazebo 共用键盘节点。在另一个终端执行。

```bash
cd /home/yzz/supermimic
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run keyboard_input keyboard_input
```

按原操作逐次按 `2`，每次等姿态到位，直到进入固定站姿。站稳后按 `3`、`4` 或 `5` 选择模型，松开运动键时是零速踏步。`W/S` 前后移动，限速 ±0.30 m/s，`A/D` 转向，限幅 ±0.30 rad/s。踏步中按 `2` 回固定站姿，再选另一号进行对照。按 `1` 进入被动阻尼。

## 控制接口

主控、InEKF 和关节目标刷新按 250 Hz 运行。Actor 每 20 ms 推理一次，使用最近 10 帧 74 维观测，入场用第一帧填满历史。每次输出 12 个关节动作值，乘 0.25 rad 后叠加名义姿态作为关节位置目标。沿用原版 0.5 秒进场过渡、目标滤波、关节 PD 和电机限幅。底层硬件读写沿用原工作区的 500 Hz 配置。真机运行只加载 Actor。

5 号在历史观测后追加一项当前航向误差。误差是目标航向减估计航向所得的最短有符号角，以弧度表示。进入 5 号、结束转向或将运动指令归零时，控制器把当时的航向设为目标。执行转向指令期间，航向误差输入为零。

模型和清单位于控制器包的 `model/`，文件名以 `pure_hybrid_gait_key` 加键位编号命名，后缀为 `.onnx` 和 `.json`。启动时校验清单和模型，控制器加载日志显示 `SuperMimic` 和检查点 SHA-256。在训练机现有 Isaac Lab 环境用以下命令更新 `5` 号时，将检查点路径换成所需版本，同步 ONNX 和 JSON，然后重启控制器。

```bash
/home/yzz/.local/anaconda3/envs/isaaclab/bin/python -B \
  /home/yzz/supermimic_training/tools/export_supermimic_policy.py \
  /home/yzz/supermimic_training/outputs/sysu219-key9/resume-landing-body-zero-drift-fall-cost-80-integrated-slip-weight-5-stance-slide-x10-touchdown-2-low-friction-perturbation-bank-heading-feedback-body-stability-250hz-command-delay-2ms-2026-12-03_23-29-36_864577/model_46775.pt --slot 5
```

三个导出模型均通过模型预检和各自的 64 组 ONNX 参考推理对照。
