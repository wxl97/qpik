# qp_ik_solver ✅

**工业级基于二次规划 (QP) 的机械臂逆向运动学（IK）求解器**

> 简短说明（EN）: A QP-based IK solver for robotic arms with robustness, joint limits and demo examples.

---

## 目录 📚

- [概述](#概述-)
- [主要特性](#主要特性-)
- [系统要求](#系统要求-)
- [安装依赖](#安装依赖-)
- [编译与安装](#编译与安装-)
- [运行示例](#运行示例-)
- [使用示例（C++）](#使用示例C）)
- [配置与调优](#配置与调优-)
- [测试](#测试-)
- [贡献](#贡献-)
- [许可](#许可-)
- [致谢 & 联系](#致谢--联系-)

---

## 概述 💡

`qp_ik_solver` 是一个基于 **二次规划 (QP)** 的逆向运动学求解器，面向工业机械臂场景，强调：

- 数值稳定性与奇异点处理
- 支持软约束（软关节限制 / 优化 nullspace）
- 可作为独立的 ROS2 包或 C++ 库使用
- 包含演示（`ik_demo`）用于快速验证

---

## 主要特性 ✨

- QP IK 求解：灵活配置目标、约束、权重
- 多种 seed 策略（初值、home pose、随机附近等）
- 支持 KDL 正向运动学与雅可比计算
- 使用 OSQP + OSQP-Eigen 作为后端求解器
- 提供示例代码和演示程序（`ik_demo`）

## 系统要求 🧩

- Ubuntu + ROS2 Humble（或兼容版本）
- C++17
- Eigen3
- Orocos KDL (kdl_parser)
- OSQP >= 0.6.3
- OSQP-Eigen >= 0.8.1

---

## 安装依赖 🔧

建议先用 apt 安装常见依赖：

```bash
sudo apt update
sudo apt install -y build-essential cmake git libeigen3-dev liborocos-kdl-dev 
# ROS2 及其依赖请参考 ROS2 官方说明
```

如果系统中没有合适版本的 OSQP / OSQP-Eigen，请按下列步骤安装（仓库中已有说明）：

```bash
# OSQP
git clone https://github.com/oxfordcontrol/osqp.git
cd osqp 
git checkout v0.6.3
git submodule update --init --recursive
mkdir -p build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig

# OSQP-Eigen
git clone https://github.com/robotology/osqp-eigen.git
cd osqp-eigen
git checkout v0.8.1
git submodule update --init --recursive
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig

```

> 💡 Tip: 如果系统包管理中已有相应版本，可以直接安装对应的 `libosqp` / `libosqp-eigen` 包，省去源码编译。

---

## 编译与安装 ⚙️

在工作空间根目录（包含 `src/`）下：

```bash
# 构建
colcon build --symlink-install

# 编译完成后，source 安装环境
source install/setup.bash
```

---

## 运行示例 ▶️

构建并 source 后，可以运行内置的 demo：

```bash
# 运行演示程序
ros2 run qp_ik_solver ik_demo
```

`ik_demo` 对应源码中的 `examples/test_qp_ik.cpp`，演示了如何：
- 解析 URDF，构建 KDL chain
- 创建 `QpIkSolver`，设置 joint limits
- 对多个目标 pose 进行 IK 求解并计算 FK 误差
- **记录并统计每个目标点的求解耗时**（以毫秒计）

### 输出示例

运行后会显示每个目标点的详细求解信息，包括：
- **单个目标耗时**（毫秒）：`[TIMING] Target 1 solve time: 45.123 ms [SUCCESS]`
- **汇总统计表**（在所有目标求解后）：
  - 总耗时 / 平均耗时 / 最小耗时 / 最大耗时
  - 每个目标的成功/失败状态

例如：
```
[SUMMARY] IK Solving Statistics
============================================================
Total targets solved: 2
Successfully solved: 2 / 2

Timing Statistics (in milliseconds):
  Total time: 87.456 ms
  Average time: 43.728 ms
  Min time: 42.123 ms
  Max time: 45.333 ms

Detailed Results:
  Target 1: 42.123 ms [OK]
  Target 2: 45.333 ms [OK]
============================================================
```

---

## 使用示例（C++） 🧪

下面是一个简化示例（基于 `examples/test_qp_ik.cpp`）：

```cpp
// 构造 solver
QpIkSolver solver(chain, home_config, max_reach);
solver.setVerbose(true);
solver.setJointLimits(q_min, q_max);

// 求解
KDL::JntArray q_sol;
bool ok = solver.solve(q_init, target_frame, q_sol);
```

- `chain`：KDL::Chain
- `home_config`：用户提供的“home”位形
- `max_reach`：末端最大可达半径
- 返回值 `ok` 表示求解是否收敛

---

## 配置与调优 🛠️

- 使用 `solver.setVerbose(true)` 打印详细信息以帮助调试
- 合理设置 joint limits、初值 seed 会提高收敛性
- 对于难收敛的目标，可以尝试减小目标变化、使用不同初值或松弛权重

### 参数与调参指南 🔧

以下参数定义在 `qp_ik_solver.h`（类的私有成员），默认值与调参建议如下：

- **构造器参数（必需）**
  - `chain` (KDL::Chain)：机器人关节/连杆模型
  - `home_config` (KDL::JntArray)：home 位形，用于 nullspace seed
  - `max_reach` (double, 默认 1.0)：末端最大工作半径，设置为机械臂的近似工作半径

- **可选接口**
  - `setJointLimits(min_q, max_q)`：启用并设置关节上下限（开启 `has_joint_limits_`）
  - `setVerbose(true)`：开启详细输出，便于调试

- **内部可调参数（在源码中修改或添加 setter）**
  - `max_iter_` (int = **200**)：最大迭代次数。若经常不收敛，可增大（例如 500~2000）；若想更快返回结果，可减小。
  - `pos_tol_` (double = **2e-4**)：位置收敛阈值（米）。值越小精度越高但速度慢；典型范围 1e-4 ~ 1e-3（注：源码注释与数值可能存在不一致，请以变量值为准）。
  - `rot_tol_` (double = **1e-3**)：角度收敛阈值（弧度rad）。典型范围 1e-3 ~ 1e-2。
  - `dq_limit_` (double = **0.1**)：每次迭代最大关节角变化（弧度）。减小可以提高稳定性，增大可加速收敛（注意避免越界或震荡）。
  - `w_pos_` (double = **20.0**)、`w_rot_` (double = **5.0**)：位姿目标的权重，增大 `w_pos_` 会更优先满足位置；增大 `w_rot_` 会更优先满足姿态。
  - `w_reg_base_` (double = **5e-4**)：正则化基权重，增加可改善数值稳定性（避免病态矩阵）。
  - `w_ns_` (double = **0.01**)、`k_nullspace_` (double = **0.01**)：nullspace 优化相关权重/增益，用于驱动关节向 `home_config` 靠拢或完成次要目标。
  - `k_escape_` (double = **0.05**)：局部最优/陷入时的逃逸强度，适当增大可帮助跳出不良解。
  - `w_limit_` (double = **100.0**)：关节软限位权重，增大可更严格地避免违反关节限制。
  - `max_angle_` (double = **pi/4**)：每次迭代允许的最大角度变化（弧度），用于防止单步过大旋转。

> ⚠️ 说明：上面列出的参数目前在类中为私有成员；要在运行时修改它们，你可以：
> - **方法 A（立即）**：修改 `qp_ik_solver.h` / `qp_ik_solver.cpp` 中的默认值后重新编译。适合快速实验或本地调试。
> - **方法 B（推荐）**：为需要暴露的参数添加公共 setter（例如 `setMaxIterations(int)` 等），然后在用户代码中调用这些 setter，保持封装。

---

### 调参策略（快速排查与建议）

- 如果常常**不收敛**或收敛失败：尝试增大 `max_iter_`，放宽 `pos_tol_`/`rot_tol_`（增大到 1e-3 或 1e-2），或增大 `k_escape_`；同时启用 `setVerbose(true)` 观察迭代信息。
- 如果解**振荡或越界**：减小 `dq_limit_` 和 `max_angle_`，提高 `w_reg_base_` 来加强正则化；启用关节限并增大 `w_limit_`。
- 如果**位置满足但姿态差**：增大 `w_rot_`；反之若姿态优先，可增大 `w_pos_`。
- 在**奇异点/难点**处：尝试用不同初值（`home_config`、random nearby）多次求解以增加命中率；可加大 `w_ns_` 以引导到更安全的 nullspace 解。

---

若你希望，我可以：
- 直接为常用参数添加公共 setter 并提交 PR；或
- 把这些调参示例和推荐值补充分支到 README（也可同时补上实测的典型案例与 benchmark 表）。

---

## 测试 🔍

- 示例程序 `examples/test_qp_ik.cpp` 可作为基本验证用例
- 建议在不同初值与目标位姿下验证收敛率与误差

---

## 贡献 🤝

欢迎提交 issue 与 pull request！

- Fork 本仓库并创建分支
- 添加测试或示例以复现你的改进
- 提交 PR 并描述变更与测试结果

---

## 许可 ⚖️

当前仓库中未包含 LICENSE 文件。建议添加合适的开源许可（如 **MIT** 或 **Apache-2.0**）。

---

## 致谢 & 联系 ✉️

维护者: Xinlong Wang

参考：OSQP, OSQP-Eigen, Orocos KDL 等开源项目。

---





