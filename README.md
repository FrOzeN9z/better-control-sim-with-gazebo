# frozen9z — 六轴机械臂 FDM 3D 打印系统

六轴机械臂搭载 FDM 挤出头，通过空间路径运动实现非平面层 3D 打印。

**团队**：6 名机械工程专业本科生 | **课程**：机电系统控制

## 项目结构

```
frozen9z/
├── src/
│   ├── arm_description/          # Gazebo 仿真描述包 (URDF + 世界 + STL 模型)
│   │   ├── urdf/arm.xacro        #   机械臂 URDF (ros2_control + STL 支持)
│   │   ├── launch/sim.launch.py  #   仿真启动文件
│   │   ├── config/               #   控制器参数
│   │   ├── worlds/               #   Gazebo 世界文件
│   │   ├── meshes/               #   STL 模型文件 (SolidWorks 导出)
│   │   └── scripts/              #   辅助脚本
│   ├── arm_control/              # 机械臂控制包 (运动学 + 轨迹执行)
│   │   └── arm_control/
│   │       ├── kinematics.py     #   正/逆运动学 (DH 参数, Jacobian 伪逆)
│   │       ├── trajectory_server.py  # 轨迹服务器 (笛卡尔 → 关节角)
│   │       ├── shape_drawer.py   #   交互式图形绘制节点
│   │       └── joint_commander.py #  关节直接控制
│   ├── arm_host/                 # 上位机 GUI (PySide6)
│   └── mechatronics-system-control-project/  # 原始项目
│       ├── pra_2/                #   ★ SolidWorks 3D 模型 (装配体 + 零件)
│       │   └── stl/              #     STL 导出准备区
│       ├── print_arm/
│       │   ├── sim/              #   ★ 桌面仿真系统 (vedo 3D 可视化)
│       │   ├── robot/            #   STM32F407 固件 (FreeRTOS + CAN)
│       │   ├── print_host/       #   图形上位机
│       │   ├── arm_motion/       #   运动执行库
│       │   └── gzkj.py           #   工作空间蒙特卡洛可视化
│       ├── firmware/             # 其他固件 (51 例程)
│       ├── matlab/               # MATLAB 分析
│       └── 开题/                 # 开题文档 (原理/计算/方案)
├── .gitignore
└── README.md
```

## 快速开始

### 环境要求

- **ROS2 Humble** + **Gazebo Fortress (Ignition)**
- Python 3.10+, numpy, PySide6 (for arm_host)

### 构建

```bash
cd /home/nvidia/frozen9z
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 启动 Gazebo 仿真

```bash
# 默认圆柱几何体
ros2 launch arm_description sim.launch.py

# 加载 STL 模型 (需先将 STL 文件放入 src/arm_description/meshes/)
ros2 launch arm_description sim.launch.py use_mesh:=1
```

机械臂启动后自动进入"上凸"初始姿态（J2≈46°上抬，J3≈-46°后弯）。

### 交互控制

```bash
# 图形绘制交互界面
ros2 run arm_control shape_drawer
# 命令: move x y z | circle cx cy cz r | square x1 y1 z1 x2 y2 z2 | home | q

# 关节直接控制
ros2 run arm_control joint_commander
```

### 桌面仿真系统（无 ROS）

```bash
cd src/mechatronics-system-control-project/print_arm/sim
pip install vedo PySide6 numpy
python3 run_sim.py
```

## 关键技术

| 领域 | 技术方案 |
|------|---------|
| **运动学** | DH 参数建模，正运动学 + 数值逆运动学 (Jacobian 伪逆 + 阻尼最小二乘) |
| **传动** | J1/2/3/5 行星减速+同步带，J4/6 谐波减速 |
| **控制** | 位置控制 (ros2_control joint_trajectory_controller) |
| **通信** | 上位机 ←USART→ STM32 ←CAN→ 6× 步进驱动器 |
| **仿真** | Gazebo Fortress + ros2_control (本包) / vedo 独立仿真 (print_arm/sim) |

## 坐标系

- **X** → 红色（前方）| **Y** → 绿色（左侧）| **Z** → 蓝色（上方）
- `base_link` 原点位于底座底平面中心，z=0 贴地
- DH 参数采用 Standard DH 约定，与 `print_arm/sim/kinematics.py` 一致

## 机械臂约束

为保证机械臂始终向上凸起（打印时不干涉）：

| 关节 | 范围 | 说明 |
|------|------|------|
| J1 | ±180° | 底座旋转 |
| J2 | 0° ~ +90° | 大臂只上抬 |
| J3 | -90° ~ 0° | 肘部只后弯 |
| J4 | ±180° | 小臂旋转 |
| J5 | ±120° | 腕部俯仰 |
| J6 | ±180° | 末端旋转 |

## STL 模型

SolidWorks 导出 7 个段 STL 放入 `src/arm_description/meshes/`：

| 文件 | 内容 | 关节轴 |
|------|------|--------|
| `base.stl` | 底座（固定） | — |
| `link1.stl` | J1 旋转段 | Z |
| `link2.stl` | J2 大臂段 | Y |
| `link3.stl` | J3 肘部段 | Y |
| `link4.stl` | J4 小臂段 | Z |
| `link5.stl` | J5 腕部段 | Y |
| `link6.stl` | J6 + 挤出头 | Z |

每个 STL 原点应对齐对应关节的旋转中心。

## 开发笔记

详见 `src/mechatronics-system-control-project/CLAUDE.md`（仿真系统实现总结，包含 vedo 开发踩坑记录）。

## 许可证

课程项目，仅供学习和参考。
