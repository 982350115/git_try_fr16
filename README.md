# Fairino16 + CTPM2F20: ROS 2 Visual Manipulation Package

这是一个针对 **Fairino 16 机械臂** 与 **CTPM 2F-20 夹爪** 开发的综合性 ROS 2 功能包。项目涵盖了从底层**手眼标定**到上层**视觉伺服抓取**、**复杂轨迹规划（倒水）以及力位混合控制**的完整技术栈。

---

## 🏗️ 核心功能 (Key Features)

1. **鲁棒的手眼标定 (Robust Calibration)**:
* 提供了一套不依赖 `cv_bridge` 的稳健采集工具。
* 包含“暴力穷举法”解算器 (`abc.py`)，自动解决 Eye-to-Hand 坐标系定义不清的问题。
* 支持 SVD 刚体变换修正，用于消除系统性误差。


2. **智能视觉抓取 (Smart Grasping)**:
* 基于 OpenCV 的椭圆/圆柱体检测与吸附算法。
* 支持“点击即抓取”的交互式操作。


3. **高级运动规划 (Advanced Manipulation)**:
* **双杯倒水 Demo**: 实现了基于一致性 IK (Consistent IK) 的轨迹规划，防止机械臂在复杂动作中发生奇异点突变。
* **仿真交互**: 在 Gazebo 中实现了“魔术手”抓取逻辑，用于验证流程。


4. **力控装配 (Force Control)**:
* 实现了基于 PID 的力位混合控制节点，支持 F/T 传感器反馈闭环。



---

## 🛠️ 安装与依赖 (Installation)

### 1. 系统要求

* **OS**: Ubuntu 22.04 (ROS 2 Humble) 或 20.04 (Foxy)
* **Hardware**: Fairino 16 机械臂, RealSense (或其他 RGB-D 相机)

### 2. 依赖安装

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-moveit \
                 ros-$ROS_DISTRO-cv-bridge \
                 ros-$ROS_DISTRO-tf2-ros \
                 ros-$ROS_DISTRO-gazebo-ros-pkgs \
                 ros-$ROS_DISTRO-moveit-visual-tools

# Python 依赖
pip3 install opencv-python scipy numpy transforms3d

```

### 3. 编译工作空间

```bash
mkdir -p colcon_ws/src
cd colcon_ws/src
git clone https://github.com/982350115/git_try_fr16.git fairino16_ctpm2f20
cd ..
colcon build --symlink-install
source install/setup.bash

```

---

## 🚀 快速上手 (Quick Start)

### 场景一：Gazebo 仿真全流程

启动带有物理引擎、控制器和 MoveIt 的完整仿真环境：

```bash
# 终端 1: 启动基座环境
ros2 launch fairino16_ctpm2f20 gazebo_demo.launch.py

```

### 场景二：视觉引导抓取 (Visual Pick & Place)

在仿真或真机启动后，运行以下命令进行抓取测试：

```bash
# 终端 2: 启动抓取业务节点 (MoveIt Client)
ros2 launch fairino16_ctpm2f20 b_sim.launch.py

# 终端 3: 启动视觉识别脚本
# (确保你已经修改了 b.py 中的标定参数)
cd src/fairino16_ctpm2f20/scripts/2025_12/
python3 b.py

```

*操作：在弹出的视频窗口中，点击瓶盖/物体，机械臂将自动规划路径并抓取。*

---

## 📐 手眼标定指南 (Calibration Guide)

本包提供了一套极简的 Eye-to-Hand 标定流程。

### Step 1: 数据采集

将 Aruco 标定板固定在机械臂末端。

```bash
ros2 run fairino16_ctpm2f20 01_collect_data.py

```

* 按 `Enter` 采集一组数据（建议采集 15-20 组，覆盖不同姿态）。
* 按 `q` 保存并退出，生成 `calibration_data.json`。

### Step 2: 矩阵解算 (推荐)

使用我们提供的**自动寻优脚本**，它会穷举所有坐标系组合并根据物理高度验证结果：

```bash
python3 abc.py

```

*输出示例：*

```text
🏆 最终胜出的矩阵 T_base_cam:
self.T_base_cam = np.array([
    [-0.185, -0.766, ...],
    ...
])

```

### Step 3: 应用参数

将计算出的 `T_base_cam` (平移和四元数) 填入 `b.py` 或 `01_click_pick_place.py` 的配置区域即可。

---

## 📂 核心文件说明 (File Structure)

### C++ 节点 (`src/cpp_nodes/`)

* `ball_pick_place_controller.cpp`: 核心抓取逻辑。**注意**：包含 Gazebo 仿真专用的 `set_entity_state` 代码，真机运行时请务必禁用或宏定义隔离。
* `DualCupLoop_1.cpp`: 双杯倒水任务。展示了如何在笛卡尔空间生成圆弧路径以及使用 IK Seed 保持关节连续性。
* `force_controller_node.cpp`: 力控节点。订阅 `/ft_sensor_broadcaster/wrench` 并发布 Effort 指令。

### Python 工具 (`scripts/`)

* `collect_data.py`: **推荐**。移除了 `cv_bridge` 依赖的采集脚本，兼容性更强。
* `calc_new_tf.py`: SVD 修正工具。当标定结果有固定偏差时，通过采集 4 组点对进行刚体变换修正。
* `b.py`: 带有椭圆检测的视觉抓取前端。

---

## ⚠️ 注意事项 (Warnings)

1. **仿真代码残留**: `ball_pick_place_controller.cpp` 中包含仿真作弊代码（瞬移物体）。在连接真机前，请确保相关代码被注释，否则会导致节点卡死。
2. **硬编码参数**: 部分 Z 轴高度（如 `0.175m`）在代码中是硬编码的。如果更换了桌子或夹爪指尖，请务必检查 `simple_pick_place_5.cpp` 和 `DualCupLoop.cpp` 中的常量定义。
3. **坐标系定义**: 本项目采用 Eye-to-Hand 安装方式。如果更改为 Eye-in-Hand，需重新运行标定并修改 `01_collect_data.py` 中的 `BASE_FRAME` 和 `TOOL_FRAME`。

---

## 🤝 贡献与维护

**Maintainer**: Han

**Repo**: [GitHub Link](https://github.com/982350115/git_try_fr16)

如有问题，请提交 Issue 或检查 Launch 文件中的参数配置。
