# drone-explore: 三维自主探索系统

**ROS2 + Python 实现的无人机三维自主探索框架**

在完全未知的 3D 环境中，无人机自主建图、发现障碍物、规划安全路径、探索完整空间——全程无人干预。

## 核心特性

- **3D 占用栅格建图** — 基于八叉树的概率三维地图
- **Frontier 探索决策** — 自动发现前沿、信息增益评估、智能选择目标
- **3D 路径规划** — RRT* 全局规划 + B-spline 路径平滑
- **实时避障** — 碰撞检测 + 动态重规划
- **Web 3D 可视化** — Three.js 实时渲染地图、路径、无人机状态
- **纯 Python 实现** — 学习友好，代码可读

## 系统架构

```
┌─────────────────────────────────────────────────────────┐
│                    drone-explore                         │
│                                                          │
│  ┌────────────┐  ┌────────────┐  ┌────────────┐        │
│  │ mapper_3d  │  │  explorer  │  │ planner_3d │        │
│  │ 3D 占用    │  │ 前沿探索   │  │ 3D RRT*    │        │
│  │ 栅格建图   │→│ 决策引擎   │→│ +B-spline  │        │
│  └─────┬──────┘  └─────┬──────┘  └─────┬──────┘        │
│        │               │               │                │
│  ┌─────┴──────┐  ┌─────┴──────┐  ┌─────┴──────┐        │
│  │perception  │  │  flight_   │  │ visualizer │        │
│  │ 点云处理   │  │ controller │  │ Web 3D     │        │
│  │ 障碍物聚类 │  │ MAVROS控制 │  │ Three.js   │        │
│  └────────────┘  └────────────┘  └────────────┘        │
└─────────────────────────────────────────────────────────┘
        ↕                  ↕                ↕
   Gazebo SITL        MAVROS/PX4       Browser
```

## 快速开始

### 环境要求

| 项目 | 版本 |
|------|------|
| OS | Ubuntu 22.04 (WSL2 或原生) |
| ROS2 | Humble Hawksbill |
| Python | 3.10+ |
| PX4 (仿真) | v1.14+ |
| Gazebo | Harmonic |

### 安装

```bash
# 1. 安装 ROS2 Humble
sudo apt install ros-humble-desktop

# 2. 安装依赖
sudo apt install ros-humble-octomap-mapping ros-humble-tf2-ros
pip install numpy scipy open3d

# 3. 克隆并编译
mkdir -p ~/explore_ws/src
cd ~/explore_ws/src
git clone https://github.com/Qxy661/drone-explore.git
mv drone-explore/* . && rm -rf drone-explore
cd ~/explore_ws
colcon build --symlink-install
source install/setup.bash
```

### 运行 (仿真)

```bash
# 终端 1: PX4 SITL
cd ~/PX4-Autopilot && make px4_sitl gz_x500

# 终端 2: MAVROS
ros2 launch mavros px4.launch.py fcu_url:=udp://14540@14556

# 终端 3: 探索系统
ros2 launch drone_explore explore.launch.py
```

## 模块说明

### mapper_3d — 3D 占用栅格建图

订阅深度相机点云，构建概率三维占用地图。

- 基于八叉树的高效存储
- 概率更新模型（占据/空闲/未知）
- 支持射线投射查询

参考：OctoMap [10], Voxblox [9]

### explorer — Frontier 探索决策

从占用地图中检测前沿，评估信息增益，选择最优探索目标。

- 增量前沿检测（参考 FUEL 的 FIS 结构 [1]）
- 信息增益评估：前沿大小、距离、覆盖率
- TSP 优化探索顺序

参考：FUEL [1], Next-Best-View [11]

### planner_3d — 3D 路径规划

在占用地图上规划从当前位置到目标的无碰撞路径。

- 3D RRT* 全局规划
- B-spline 路径平滑（参考 Fast-Planner [3]）
- 碰撞检测：射线投射检查路径安全性
- 实时重规划：发现新障碍物时自动重新规划

参考：Fast-Planner [3], EGO-Planner [2], GCOPTER [6]

### flight_controller — 飞行控制器

MAVROS 接口，控制无人机按规划路径飞行。

- 位置控制模式
- 安全约束：最大速度、最大倾斜角、最低高度
- 状态机：起飞 → 探索 → 返航 → 降落

参考：Aerostack2 [13], MRS UAV System [14]

### perception — 深度相机感知

处理深度相机原始数据，提取障碍物信息。

- 点云滤波和降采样
- 地面分割
- DBSCAN 障碍物聚类

参考：Voxblox [9]

### visualizer — Web 3D 可视化

浏览器中实时查看探索过程。

- Three.js 渲染 3D 占用地图（体素）
- 实时显示：无人机位置、规划路径、前沿点
- WebSocket 推送状态更新

参考：rosbridge_suite [12]

## 技术参考

### 核心论文

本项目的算法设计参考了以下论文，在此致谢：

| # | 论文 | 作者 | 发表 | 核心贡献 |
|---|------|------|------|----------|
| [1] | FUEL: Fast UAV Exploration using Incremental Frontier Structure and Hierarchical Planning | Zhou, Zhang, Chen, Shen | IEEE RA-L 2021 | 增量前沿信息结构(FIS) + 层次化规划 |
| [2] | EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors | Zhou, Wang, Xu, Gao | IEEE RA-L 2020 | 无 ESDF 梯度规划，~1ms |
| [3] | Robust and Efficient Quadrotor Trajectory Generation for Fast Autonomous Flight | Zhou, Gao, Wang, Liu, Shen | IEEE RA-L 2019 | B-spline 轨迹优化 |
| [4] | Robust Real-time UAV Replanning Using Guided Gradient-based Optimization and Topological Paths | Zhou, Gao, Pan, Shen | ICRA 2020 | 拓扑路径 + 实时重规划 |
| [5] | RAPTOR: Robust and Perception-aware Trajectory Replanning for Quadrotor Fast Flight | Zhou, Pan, Gao, Shen | IEEE T-RO | 感知感知的轨迹重规划 |
| [6] | Geometrically Constrained Trajectory Optimization for Multicopters (GCOPTER) | Wang, Zhou, Xu, Gao | IEEE T-RO 2022 | MINCO 轨迹表示 + FIRI 走廊生成 |
| [7] | EGO-Swarm: A Fully Autonomous and Decentralized Quadrotor Swarm System in Cluttered Environments | Zhou, Zhu, Zhou, Xu, Gao | ICRA 2021 | 去中心化多机规划 |
| [8] | RACER: Rapid Collaborative Exploration with a Decentralized Multi-UAV System | Zhou, Zhou, Xu, Shen | 2022 | 快速多机协同探索 |
| [9] | Voxblox: Incremental 3D Euclidean Signed Distance Fields for On-Board MAV Planning | Oleynikova, Taylor, Fehr, Nieto, Siegwart | IROS 2017 | TSDF/ESDF 体素建图 |
| [10] | OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees | Hornung, Wurm, Bennewitz, Stachniss, Burgard | Autonomous Robots 2013 | 八叉树概率 3D 地图 |
| [11] | Receding Horizon Next-Best-View Planner for 3D Exploration | Bircher et al. | 2016 | NBV 视点规划 |
| [12] | Comparison of Volumetric Information Gain Metrics for Active 3D Object Reconstruction | Delmerico et al. | 2018 | 信息增益度量比较 |
| [13] | Aerostack2: A software framework for developing multi-robot aerial systems | Fernandez-Cortizas et al. | arXiv 2023 | ROS2 无人机框架设计 |
| [14] | The MRS UAV System: Pushing the Frontiers of Reproducible Research | Baca, Petrlik, Vrba et al. | JIRS 2021 | 完整工程化 UAV 系统 |

### 参考开源项目

本项目的实现参考了以下开源项目，在此致谢：

| # | 项目 | Stars | 来源 | 链接 |
|---|------|-------|------|------|
| 1 | Fast-Planner | 3,300 | HKUST | https://github.com/HKUST-Aerial-Robotics/Fast-Planner |
| 2 | EGO-Planner | 2,400 | ZJU | https://github.com/ZJU-FAST-Lab/ego-planner |
| 3 | EGO-Planner-Swarm | 2,000 | ZJU | https://github.com/ZJU-FAST-Lab/ego-planner-swarm |
| 4 | Voxblox | 1,600 | ETH Zurich | https://github.com/ethz-asl/voxblox |
| 5 | FUEL | 1,400 | HKUST | https://github.com/HKUST-Aerial-Robotics/FUEL |
| 6 | GCOPTER | 1,200 | ZJU | https://github.com/ZJU-FAST-Lab/GCOPTER |
| 7 | rosbridge_suite | 1,200 | ROS Community | https://github.com/RobotWebTools/rosbridge_suite |
| 8 | PX4-Avoidance | 737 | PX4 | https://github.com/PX4/PX4-Avoidance |
| 9 | MRS UAV System | 595 | CTU Prague | https://github.com/ctu-mrs/mrs_uav_system |
| 10 | OctoMap | 432 | TUM | https://github.com/OctoMap/octomap_mapping |
| 11 | Aerostack2 | 334 | UPM | https://github.com/aerostack2/aerostack2 |
| 12 | RTAB-Map | - | IntRoLab | https://github.com/introlab/rtabmap |

### 研究团队

本领域三大核心研究团队：

- **HKUST Aerial Robotics Lab** (港科大 沈少杰团队) — Fast-Planner, FUEL, RACER
  - 主页: http://uav.ust.hk/
- **ZJU FAST-Lab** (浙大 高飞团队) — EGO-Planner, EGO-Swarm, GCOPTER
  - 主页: https://zju-fast.com
- **ETH Zurich ASL** — Voxblox
  - 主页: https://ethz-asl.github.io/

## 项目结构

```
drone-explore/
├── README.md
├── package.xml / setup.py       # ROS2 包配置
├── launch/
│   └── explore.launch.py        # 探索系统启动文件
├── config/
│   └── explore_params.yaml      # 参数配置
├── drone_explore/
│   ├── __init__.py              # 公共 API 导出
│   ├── types.py                 # 共享类型定义和常量
│   ├── core/                    # 纯算法模块（无 ROS 依赖）
│   │   ├── occupancy_grid.py    # OccupancyGrid3D — 3D 占用栅格
│   │   ├── frontier.py          # Frontier 探测 + 评估
│   │   ├── rrt_star.py          # RRTStar3D — 3D 路径规划
│   │   ├── path_smoothing.py    # Bezier 平滑 + Douglas-Peucker 简化
│   │   └── perception.py        # 体素降采样 + 地面分割 + DBSCAN
│   ├── nodes/                   # ROS2 节点封装
│   │   ├── mapper_node.py       # Mapper3DNode
│   │   ├── explorer_node.py     # ExplorerNode
│   │   ├── planner_node.py      # Planner3DNode
│   │   ├── flight_controller_node.py  # FlightControllerNode
│   │   ├── perception_node.py   # PerceptionNode
│   │   └── visualizer_node.py   # VisualizerNode
│   └── utils/
│       └── helpers.py           # 共享工具函数
├── web/                         # Three.js 可视化前端
├── test/                        # 77 个单元测试
│   ├── conftest.py
│   ├── test_mapper_3d.py        # 19 tests
│   ├── test_explorer.py         # 10 tests
│   ├── test_planner_3d.py       # 17 tests
│   ├── test_perception.py       # 12 tests
│   ├── test_flight_controller.py # 7 tests
│   ├── test_visualizer.py       # 4 tests
│   └── test_utils.py            # 7 tests
└── docs/
    └── algorithm.md             # 算法详解
```

### 架构设计

模块分为三层，实现**算法与 ROS2 解耦**：

| 层 | 目录 | 职责 | ROS2 依赖 |
|----|------|------|-----------|
| **Core** | `drone_explore/core/` | 纯算法实现，可独立测试 | 无 |
| **Nodes** | `drone_explore/nodes/` | ROS2 节点封装，订阅/发布 | 有 |
| **Utils** | `drone_explore/utils/` | 共享工具函数 | 无 |

这种分层使得：
- 核心算法可在无 ROS2 环境下运行和测试
- 单元测试直接测试算法逻辑，不依赖 ROS2 运行时
- 算法模块可复用到其他框架（如直接 Python 脚本）

## 许可证

MIT License

## 致谢

感谢以上所有论文作者和开源项目贡献者的科研工作。本项目旨在将前沿算法以 Python + ROS2 的形式重新实现，降低学习门槛，促进无人机自主飞行技术的普及。
