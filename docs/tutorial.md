# drone-explore 技术教学文档

> **面向零基础科研学习者的全流程指南**
> 从环境搭建到跑通项目，从理解代码到动手修改

---

## 目录

1. [这个项目在做什么？](#1-这个项目在做什么)
2. [你需要提前知道什么](#2-你需要提前知道什么)
3. [环境搭建（一步一步来）](#3-环境搭建一步一步来)
4. [项目结构总览](#4-项目结构总览)
5. [核心算法逐模块讲解](#5-核心算法逐模块讲解)
6. [全流程跑通：从编译到可视化](#6-全流程跑通从编译到可视化)
7. [动手实验：修改参数观察效果](#7-动手实验修改参数观察效果)
8. [进阶：如何阅读和修改代码](#8-进阶如何阅读和修改代码)
9. [常见问题排查](#9-常见问题排查)

---

## 1. 这个项目在做什么？

### 一句话版本

让一架无人机在完全未知的 3D 空间里，**自己决定去哪里、自己规划路线、自己飞过去**，把整个空间探索完。

### 通俗比喻

想象你被蒙上眼睛放进一个大仓库，你的任务是搞清楚仓库里有什么。

你会怎么做？

1. **先伸出手指摸一摸**——摸到的东西就是"障碍物"，摸到的空间就是"空的"
2. **记住你摸过的地方**——这就是"建图"
3. **找一个还没去过、离你最近的地方**——这就是"前沿探索"
4. **想一条不会撞墙的路走过去**——这就是"路径规划"
5. **走过去，再重复 1-4**——直到整个仓库都探索完

这个项目就是让无人机自动完成上面所有步骤的软件系统。

### 技术术语对应

| 生活比喻 | 技术术语 | 本项目的模块 |
|---------|---------|------------|
| 伸出手指摸空间 | 深度相机点云 | `perception` |
| 记住摸过的地方 | 3D 占用栅格建图 | `mapper_3d` |
| 找没去过的地方 | Frontier 探索决策 | `explorer` |
| 想一条安全的路 | RRT* 路径规划 | `planner_3d` |
| 实际走过去 | 飞行状态机控制 | `flight_controller` |
| 在屏幕上看到过程 | Web 3D 可视化 | `visualizer` |

---

## 2. 你需要提前知道什么

### 必须知道的（否则看不懂代码）

- **Python 基础**：会写函数、类、for 循环、if 判断。如果你学过任何一门编程语言，看 Python 代码应该没问题。
- **坐标系概念**：知道 (x, y, z) 三维坐标是什么意思。x 和 y 是水平面，z 是高度。

### 最好知道的（有助于理解原理）

- **ROS2 是什么**：简单理解为一个"消息传递系统"。不同程序（节点）之间通过"话题"（topic）互相发消息。
  ```
  节点 A 发布消息 → 话题 /xxx → 节点 B 订阅接收
  ```
- **概率和贝叶斯更新**：不用精通，知道"根据新证据更新判断"这个概念就行。

### 不需要知道的

- 不需要会 C++
- 不需要会 Gazebo 仿真（测试模式不依赖仿真）
- 不需要有无人机硬件

---

## 3. 环境搭建（一步一步来）

### 3.1 你需要的东西

| 软件 | 为什么需要 | 怎么装 |
|------|----------|-------|
| Windows 11 | 你的电脑系统 | 已经有了 |
| WSL2 + Ubuntu 22.04 | 在 Windows 上跑 Linux | 下面教 |
| ROS2 Humble | 机器人操作系统 | 下面教 |
| Python 3.10+ | 运行代码 | Ubuntu 自带 |

### 3.2 安装 WSL2（如果还没装）

WSL2 是 Windows 的"Linux 子系统"，让你在 Windows 里运行 Linux 程序。

```powershell
# 在 Windows PowerShell（管理员模式）中运行
wsl --install -d Ubuntu-22.04
```

安装完成后会要求你设置用户名和密码。**记住这个密码**，后面要用。

重启电脑后，在开始菜单找到 "Ubuntu 22.04" 打开，你就进入了 Linux 终端。

### 3.3 安装 ROS2 Humble

进入 Ubuntu 终端后，依次执行：

```bash
# 1. 设置语言环境
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. 添加 ROS2 软件源
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) \
  signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. 安装 ROS2 Humble（桌面版，包含常用工具）
sudo apt update
sudo apt install ros-humble-desktop python3-colcon-common-extensions -y

# 4. 安装 Python 依赖
pip3 install numpy pytest

# 5. 让 ROS2 环境自动加载
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**验证安装**：
```bash
ros2 --help
# 如果看到帮助信息，说明安装成功
```

### 3.4 克隆项目

```bash
# 进入你的代码目录（WSL 中访问 Windows 文件）
cd /mnt/c/Users/你的用户名

# 克隆项目
git clone https://github.com/Qxy661/drone-explore.git
cd drone-explore
```

> **为什么要用 `/mnt/c/`？**
> WSL2 中，Windows 的 C 盘挂载在 `/mnt/c/`。这样你在 WSL 里编辑的文件，在 Windows 的文件管理器里也能看到。

### 3.5 编译项目

```bash
# 创建工作空间
mkdir -p ~/explore_ws/src
cd ~/explore_ws/src

# 软链接到项目（不用复制文件）
ln -sf /mnt/c/Users/你的用户名/drone-explore/* .

# 回到工作空间根目录
cd ~/explore_ws

# 编译
colcon build --symlink-install

# 加载编译后的环境
source install/setup.bash
```

**看到这个就说明编译成功**：
```
Summary: 1 package finished
```

### 3.6 运行测试

```bash
cd /mnt/c/Users/你的用户名/drone-explore

# 运行全部 77 个单元测试
python3 -m pytest test/ -v
```

**看到这个就说明一切正常**：
```
============================== 77 passed in 4.xx s ==============================
```

---

## 4. 项目结构总览

### 文件夹结构

```
drone-explore/
│
├── drone_explore/              ← Python 源代码（核心！）
│   ├── core/                   ← 纯算法（不依赖 ROS2）
│   │   ├── occupancy_grid.py   ← 3D 占用栅格建图算法
│   │   ├── frontier.py         ← 前沿探测 + 评估算法
│   │   ├── rrt_star.py         ← RRT* 路径规划算法
│   │   ├── path_smoothing.py   ← 路径平滑算法
│   │   └── perception.py       ← 点云处理算法
│   │
│   ├── nodes/                  ← ROS2 节点（把算法接入 ROS2）
│   │   ├── mapper_node.py      ← 建图节点
│   │   ├── explorer_node.py    ← 探索决策节点
│   │   ├── planner_node.py     ← 路径规划节点
│   │   ├── flight_controller_node.py ← 飞行控制节点
│   │   ├── perception_node.py  ← 感知节点
│   │   └── visualizer_node.py  ← 可视化节点
│   │
│   ├── types.py                ← 共享类型定义
│   └── utils/helpers.py        ← 工具函数
│
├── launch/explore.launch.py    ← 启动文件（一键启动所有节点）
├── config/explore_params.yaml  ← 参数配置文件
├── web/                        ← Three.js 网页可视化
│   ├── index.html
│   ├── app.js
│   └── style.css
├── test/                       ← 77 个单元测试
└── docs/                       ← 文档
```

### 为什么分成 core/ 和 nodes/？

这是本项目最重要的设计决策。

```
core/（算法层）          nodes/（ROS2 层）
┌──────────────┐        ┌──────────────┐
│ OccupancyGrid │        │ Mapper3DNode │
│ RRTStar3D    │  ←被→   │ Planner3DNode│
│ FrontierDet. │  调用   │ ExplorerNode │
└──────────────┘        └──────────────┘
  没有 ROS2 依赖           有 ROS2 依赖
  可以独立测试             需要 ROS2 环境
  可以用在任何地方          只能在 ROS2 中用
```

好处：你可以在没有安装 ROS2 的环境下，直接测试算法是否正确。

### 数据流：节点之间怎么通信

所有节点通过 ROS2 **话题（Topic）** 传递 JSON 消息：

```
                    ┌─────────────────────────────────┐
                    │         /explore/map             │
                    │  (占用栅格地图数据，JSON 格式)     │
                    └────────┬────────────┬────────────┘
                             │            │
                    ┌────────▼───┐  ┌─────▼──────────┐
                    │ mapper_3d  │  │  explorer       │
                    │ (建图)     │  │ (探索决策)       │
                    └────────┬───┘  └─────┬──────────┘
                             │            │
                    /explore/frontiers    /explore/target
                    (前沿点列表)          (探索目标点)
                             │            │
                    ┌────────▼────────────▼───────────┐
                    │         planner_3d               │
                    │         (路径规划)                │
                    └────────┬────────────────────────┘
                             │
                    /explore/path
                    (规划好的路径)
                             │
                    ┌────────▼────────────────────────┐
                    │       flight_controller          │
                    │       (飞行控制)                  │
                    └────────┬────────────────────────┘
                             │
                    /explore/drone_state
                    (无人机状态：位置、阶段)
```

---

## 5. 核心算法逐模块讲解

### 5.1 占用栅格建图（occupancy_grid.py）

#### 它在做什么？

把 3D 空间切成一个个小方块（体素），每个方块记录"这里是不是有东西"。

#### 生活类比

想象一个巨大的乐高积木墙，每个小积木块可以涂三种颜色：
- **黑色** = 有东西（障碍物）
- **白色** = 空的（可以飞）
- **灰色** = 不知道（还没探索到）

#### 核心原理：概率更新

问题是：传感器有噪声，一次测量可能不准。所以我们不用"非黑即白"，而是用**概率**。

每个体素存一个数字 `l`（log-odds 值），表示"这里有多大概率有东西"：

```
初始状态：l = 0（不知道有没有东西）

传感器说"这里有东西"：l = l + l_occ   （l_occ > 0，往"有东西"方向更新）
传感器说"这里空的"  ：l = l + l_free  （l_free < 0，往"空的"方向更新）
```

多次测量后：
- 如果反复看到"有东西"，`l` 越来越大 → 我们确信这里有障碍物
- 如果反复看到"空的"，`l` 越来越小 → 我们确信这里可以飞
- 如果只看到一两次，`l` 变化不大 → 我们不太确定

**为什么用 log-odds 而不是直接存概率？**

因为 log-odds 可以直接相加。假设两个传感器都说"这里有东西"：

```
直接存概率：P = ?（需要用贝叶斯公式，涉及除法，麻烦）
log-odds  ：l = l1 + l2（直接加，简单！）
```

这是工程上的一个巧妙选择。

#### 射线投射（Raycasting）

当传感器测量到一个点时，发生两件事：

```
传感器位置                              测量到的点
    📷 ────────────────────────────────── 🧱
    │← 这条线上所有体素标记为"空的" →│← 这个标记为"有东西" →│
```

因为传感器能看到那个点，说明中间没有遮挡，所以中间全是空的。

#### 代码对应

```python
# drone_explore/core/occupancy_grid.py

class OccupancyGrid3D:
    def __init__(self, resolution=0.2, ...):
        self.grid = np.zeros((nx, ny, nz))  # 所有体素初始为 0（未知）
        self.l_occ = log(0.7 / 0.3)         # "命中"更新量 ≈ 0.85
        self.l_free = log(0.4 / 0.6)        # "未命中"更新量 ≈ -0.41

    def update_ray(self, ox, oy, oz, ex, ey, ez):
        # 1. 终点标记为"有东西"
        self.update_point(ex, ey, ez, occupied=True)
        # 2. 中间所有点标记为"空的"
        for 沿射线的每个点:
            self.update_point(x, y, z, occupied=False)

    def is_occupied(self, gx, gy, gz):
        return self.grid[gx, gy, gz] > threshold  # 超过阈值才算"有东西"
```

#### 关键参数

在 `config/explore_params.yaml` 中：

```yaml
map_resolution: 0.2      # 体素大小 0.2m（越小越精细，越慢）
prob_hit: 0.7            # 传感器说"有东西"时的可信度
prob_miss: 0.4           # 传感器说"空的"时的可信度
occupancy_threshold: 0.5 # 概率超过这个值认为"有东西"
```

---

### 5.2 前沿探索决策（frontier.py）

#### 它在做什么？

回答一个问题：**下一步去哪里探索？**

#### 什么是"前沿"（Frontier）？

前沿 = 自由空间和未知空间的交界处

```
图例：□ = 空的   ■ = 有东西   ? = 未知

    ? ? ? ? ? ?
    ? ? ? ? ? ?
    ? ? □ □ ? ?      ← □ 和 ? 相邻的位置就是"前沿"
    ? □ □ □ □ ?
    ? □ ■ □ □ ?
    ? ? □ □ ? ?
```

去前沿探索，因为那里是"已知"和"未知"的边界，去了能获得最多新信息。

#### 怎么选去哪个前沿？

可能有很多个前沿，选哪个？用一个**评分公式**：

```
得分 = 信息增益权重 × 信息增益 + 距离权重 × (1 - 距离) - 重复惩罚 × 访问次数
```

通俗理解：
- **信息增益**：这个前沿背后有多少未知空间？越多越好。
- **距离**：离我多远？越近越好（省电省时间）。
- **重复惩罚**：我去过那里了吗？去过的话扣分（避免来回跑）。

#### 代码对应

```python
# drone_explore/core/frontier.py

class FrontierDetector:
    def detect_from_map(self, map_data, drone_pos):
        # 1. 从地图中获取所有前沿点
        raw_frontiers = map_data['frontiers']
        # 2. 把相邻的前沿点聚成一团（集群）
        clusters = self._cluster_frontiers(raw_frontiers)
        # 3. 每个集群的中心就是一个候选目标
        return [Frontier(位置=集群中心, 大小=集群点数, 距离=到无人机距离)]

class FrontierEvaluator:
    def evaluate(self, frontiers):
        for f in frontiers:
            # 计算综合得分
            f.score = w_info * 信息增益 + w_dist * (1 - 距离) - w_revisit * 访问次数
        # 按得分排序，最高的就是最佳目标
        return sorted(frontiers, key=lambda f: f.score, reverse=True)
```

#### 前沿聚类

为什么要聚类？因为前沿点可能很多，但它们属于同一片区域。

```
聚类前：100 个散落的前沿点
聚类后：5 个前沿集群，每个集群取中心点作为目标

  · · ·                ·
  · · ·   · ·          · ·
  · ·                  · · ·
  集群1    集群2         集群3
  中心:    中心:         中心:
  (2,3,3)  (8,1,3)      (15,7,3)
```

---

### 5.3 3D 路径规划（rrt_star.py）

#### 它在做什么？

给定起点和终点，找一条**不撞墙**的路径。

#### RRT* 算法：像树枝一样生长

RRT（Rapidly-exploring Random Tree）的核心思想：**随机撒点，让树长过去**。

```
步骤 1: 从起点开始，这是一棵树的根

    起点 ●

步骤 2: 随机在空间中撒一个点

    起点 ●              × 随机点

步骤 3: 找树上离随机点最近的节点，往随机点方向长一步

    起点 ●───────●      × 随机点
              新节点

步骤 4: 检查新长出来的这段路有没有撞墙
    - 撞了 → 丢弃这个随机点，回到步骤 2
    - 没撞 → 把新节点加入树中

步骤 5: 重复几千次，直到树长到了终点附近

    起点 ●───●───●
              │
              ●───●───● 终点
              │
              ●───●
```

#### RRT* 的"星"在哪里？

普通 RRT 只管长过去，不管路径好不好。RRT* 多了一步**重连（rewiring）**：

```
普通 RRT：A → B → C（绕了一大圈）
RRT*   ：发现 A → C 更近，直接连过去

    A ●───● B              A ●───● B
          │                    │   ╲
          ● C                  ● C  ╲ (重连后更短)
```

#### Goal Bias（目标偏向）

完全随机太慢了。所以大部分时间随机撒点，偶尔直接往终点方向长：

```python
if random() < 0.1:     # 10% 的概率
    采样点 = 终点       # 直接往终点长
else:                   # 90% 的概率
    采样点 = 空间中随机一点  # 探索其他方向
```

#### 碰撞检测

怎么检查一段路有没有撞墙？**沿线取很多点，看每个点是不是在障碍物里**：

```
起点 ●──●──●──●──●──● 终点
      ↑  ↑  ↑  ↑  ↑
     每个点都检查：是不是在占用栅格里？
     任何一个点在障碍物里 → 这段路不通
```

#### 代码对应

```python
# drone_explore/core/rrt_star.py

class RRTStar3D:
    def plan(self, start, goal, is_occupied):
        tree = [start]                    # 树从起点开始
        for _ in range(max_iterations):   # 最多尝试 5000 次
            rand = 随机采样或目标偏向()     # 步骤 2
            nearest = 找最近节点(rand)      # 步骤 3
            new = 往 rand 方向走一步()       # 步骤 3
            if 碰撞检测(nearest, new):      # 步骤 4
                continue                   # 撞了就跳过
            加入树(new)                     # 没撞就加入
            重连优化(new)                   # RRT* 的关键
            if 到达终点(new, goal):
                记录最优路径
        return 重建路径() or None
```

#### 路径平滑（path_smoothing.py）

RRT* 找到的路径是折线，拐弯很生硬。需要平滑：

```
平滑前（折线）：        平滑后（曲线）：
●                     ●
│                    ╱
│                   ╱
●                  ●
│                 ╱
│                ╱
●               ●
```

用 **Bezier 曲线**（和 Photoshop 里的钢笔工具原理一样）把折线变成光滑曲线。

---

### 5.4 点云处理（perception.py）

#### 它在做什么？

深度相机返回一大堆 3D 点（点云），处理步骤：降采样 → 去地面 → 聚类障碍物。

#### 步骤 1：体素降采样

原始点云太密了（几万个点），先压缩。

```
原理：把空间切成小方块，每个方块里只保留一个点（所有点的平均位置）

压缩前：10000 个点      压缩后：2000 个点
· · · · · · · ·         ·       ·       ·
· · · · · · · ·    →        ·       ·
· · · · · · · ·         ·       ·       ·
```

#### 步骤 2：地面分割

最简单的方法：低于某个高度的点就是地面。

```
z (高度)
↑
│    ·  ← 障碍物（z > 0.2m）
│  ·
│─ ─ ─ ─ ─ ← 阈值线（z = 0.2m）
│· · · · ·  ← 地面（z < 0.2m）
└──────────→ x
```

#### 步骤 3：DBSCAN 聚类

把非地面的点分成一组一组，每组就是一个障碍物。

DBSCAN 的思想：**密度高的地方是一团，稀疏的地方是噪声**。

```
    · · ·               ·
    · · ·    ·          · ·
    · ·                 · · ·
    密集 → 聚类1       密集 → 聚类2

            ·     ·
            稀疏 → 噪声（不算障碍物）
```

核心参数：
- `eps`（邻域半径）：多近算"邻居"
- `min_points`（最小点数）：邻居够多才算"核心点"

---

### 5.5 飞行控制（flight_controller_node.py）

#### 它在做什么？

控制无人机按照规划好的路径飞行，管理飞行状态。

#### 状态机

无人机的行为用**状态机**管理，每个时刻处于一种状态：

```
IDLE（空闲）
  │
  │ 收到探索目标
  ▼
TAKEOFF（起飞）
  │
  │ 到达起飞高度
  ▼
EXPLORING（探索中，等待路径）
  │
  │ 收到路径
  ▼
FOLLOWING_PATH（沿路径飞行）
  │
  │ 路径飞完 ──→ 回到 EXPLORING
  │
  │ 所有前沿都探索完
  ▼
RETURNING（返航）
  │
  │ 到达起点
  ▼
LANDING（降落）
  │
  │ 着地
  ▼
LANDED（已降落）
```

#### 测试模式

没有真机也能跑！`test_mode = True` 时：
- 不连接 MAVROS
- 在代码里模拟无人机的移动
- 每次控制循环，无人机位置更新一小步

---

### 5.6 Web 3D 可视化（visualizer_node.py + web/）

#### 它在做什么？

在浏览器里实时显示探索过程。

#### 原理

```
ROS2 节点 → WebSocket → 浏览器

visualizer_node 订阅所有话题
    ↓
收集最新状态（地图、路径、无人机位置...）
    ↓
通过 WebSocket 推送给浏览器
    ↓
Three.js 在浏览器里渲染 3D 画面
```

#### 浏览器里看到什么

- **灰色方块**：占用栅格（障碍物）
- **橙色球体**：前沿点（要去探索的地方）
- **蓝色方块**：无人机
- **绿色线条**：规划路径
- 左上角显示：飞行阶段、位置、前沿数量

---

## 6. 全流程跑通：从编译到可视化

### 6.1 完整流程图

```
步骤 1: 编译项目
步骤 2: 运行测试（验证代码正确）
步骤 3: 启动探索系统
步骤 4: 打开浏览器看可视化
步骤 5: 发送模拟点云数据（触发探索）
```

### 6.2 步骤 1：编译

```bash
# 在 WSL 中
cd ~/explore_ws
colcon build --symlink-install
source install/setup.bash
```

### 6.3 步骤 2：运行测试

```bash
cd /mnt/c/Users/你的用户名/drone-explore
python3 -m pytest test/ -v
```

你应该看到 77 个测试全部通过。

### 6.4 步骤 3：启动探索系统

**终端 1**：启动所有节点

```bash
source ~/explore_ws/install/setup.bash
ros2 launch drone_explore explore.launch.py test_mode:=true
```

你会看到类似这样的输出：
```
[Mapper3D] Mapper3D started: 500x500x50 grid, resolution=0.2m
[Explorer] Explorer started (frontier-based exploration)
[Planner3D] Planner3D started (RRT* + B-spline smoothing)
[FlightController] FlightController started (TEST)
[Perception] Perception started
[Visualizer] Visualizer started on port 8080 (rate=5.0Hz)
```

6 个节点全部启动成功！

### 6.5 步骤 4：打开可视化

在 Windows 浏览器中打开：
```
http://localhost:8080
```

你会看到一个 3D 场景，有网格地面和一个蓝色方块（无人机）。

### 6.6 步骤 5：发送模拟数据触发探索

**终端 2**：发送模拟点云

```bash
source ~/explore_ws/install/setup.bash

# 发送一串模拟点云（模拟前方有障碍物）
ros2 topic pub --once /drone/pointcloud_json std_msgs/msg/String \
  '{"data": "{\"points\": [[3,0,1],[3,0.5,1],[3,1,1],[3,-0.5,1],[3,-1,1],[5,0,2],[5,0.5,2]], \"origin\": [0,0,2]}"}'
```

**终端 3**：发送模拟无人机状态

```bash
# 持续发送无人机位置（10Hz）
ros2 topic pub /explore/drone_state std_msgs/msg/String \
  '{"data": "{\"phase\": \"exploring\", \"position\": [0, 0, 2], \"target\": null, \"armed\": true, \"test_mode\": true}"}' \
  --rate 10
```

回到浏览器，你应该能看到：
- 地图上出现灰色体素（障碍物）
- 橙色前沿点出现
- 绿色路径被规划出来
- 蓝色无人机开始移动

### 6.7 用 Python 脚本自动模拟完整探索

创建一个模拟脚本，自动发送数据，让整个系统跑起来：

```python
# save as simulate_explore.py
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import math
import random

class SimulateNode(Node):
    """模拟节点：自动生成点云和无人机状态，驱动探索系统运行。"""

    def __init__(self):
        super().__init__('simulate_explore')

        self.pc_pub = self.create_publisher(String, '/drone/pointcloud_json', 10)
        self.state_pub = self.create_publisher(String, '/explore/drone_state', 10)

        self.t = 0.0
        self.create_timer(0.5, self.simulate)
        self.get_logger().info('Simulation started — watch the browser!')

    def simulate(self):
        # 模拟无人机缓慢向前飞
        x = self.t * 0.5
        y = math.sin(self.t * 0.3) * 2.0
        z = 2.0

        # 发送无人机状态
        state = String()
        state.data = json.dumps({
            'phase': 'exploring',
            'position': [x, y, z],
            'armed': True,
            'test_mode': True,
        })
        self.state_pub.publish(state)

        # 生成模拟点云（前方随机障碍物 + 地面）
        points = []
        for _ in range(50):
            px = x + random.uniform(2, 8)
            py = y + random.uniform(-3, 3)
            pz = random.uniform(0.5, 4.0)
            points.append([px, py, pz])
        for _ in range(30):
            px = x + random.uniform(0, 10)
            py = y + random.uniform(-5, 5)
            points.append([px, py, 0.0])

        pc = String()
        pc.data = json.dumps({'points': points, 'origin': [x, y, z]})
        self.pc_pub.publish(pc)

        self.t += 0.5
        self.get_logger().info(f'Step {self.t:.1f}: pos=({x:.1f}, {y:.1f}, {z:.1f})')

def main():
    rclpy.init()
    node = SimulateNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

运行方式：
```bash
# 终端 1: 启动探索系统
ros2 launch drone_explore explore.launch.py

# 终端 2: 启动模拟
python3 simulate_explore.py

# 浏览器: 打开 http://localhost:8080 观看
```

---

## 7. 动手实验：修改参数观察效果

### 实验 1：改变地图分辨率

编辑 `config/explore_params.yaml`：

```yaml
map_resolution: 0.5   # 改大（从 0.2 改到 0.5）
```

**预期效果**：地图变粗糙，但建图速度快很多。适合大范围探索。

重新编译后运行，对比效果。

### 实验 2：改变探索策略

```yaml
# 让无人机更倾向于探索远处的大片未知区域
info_gain_weight: 2.0    # 从 1.0 改到 2.0
distance_weight: 0.2     # 从 0.5 改到 0.2
```

**预期效果**：无人机更愿意飞远一点去探索大片未知区域，而不是总在附近转。

### 实验 3：改变路径规划参数

```yaml
# 让路径规划花更多时间找更优路径
max_iterations: 10000    # 从 5000 改到 10000
step_size: 0.5           # 从 1.0 改到 0.5（更精细的路径）
```

**预期效果**：路径更平滑、更优，但规划时间更长。

### 实验 4：修改算法代码

在 `core/frontier.py` 的 `FrontierEvaluator.evaluate` 方法中，添加一个新的评分维度——**前沿的 z 坐标**（优先探索高处）：

```python
# 在 evaluate 方法中，修改评分公式
for f in frontiers:
    info_norm = f.info_gain / max_info
    dist_norm = f.distance / max_dist
    z_bonus = f.position[2] / 10.0  # 新增：高处加分

    f.score = (self.w_info * info_norm
               + self.w_dist * (1.0 - dist_norm)
               + 0.3 * z_bonus        # 新增
               - self.w_revisit * visits)
```

运行测试验证修改没有破坏已有测试：
```bash
python3 -m pytest test/test_explorer.py -v
```

---

## 8. 进阶：如何阅读和修改代码

### 8.1 阅读代码的推荐顺序

```
1. types.py              ← 先看类型定义，了解数据结构
2. core/occupancy_grid.py ← 最核心的算法，建图
3. core/frontier.py       ← 探索决策
4. core/rrt_star.py       ← 路径规划
5. core/perception.py     ← 点云处理
6. nodes/mapper_node.py   ← 看一个节点怎么调用 core 的
7. 其他 nodes/            ← 类似模式
```

### 8.2 理解一个节点的模板

所有节点的结构都一样：

```python
class XxxNode(Node):                    # 继承 ROS2 节点
    def __init__(self):
        super().__init__('节点名')

        # 1. 声明参数（从 yaml 文件读取）
        self.declare_parameter('param_name', 默认值)

        # 2. 创建核心算法实例
        self.algorithm = CoreAlgorithm(参数...)

        # 3. 订阅话题（接收其他节点的消息）
        self.create_subscription(MsgType, '/topic', callback, qos)

        # 4. 发布话题（给其他节点发消息）
        self.publisher = self.create_publisher(MsgType, '/topic', qos)

        # 5. 定时器（周期性执行某个函数）
        self.create_timer(周期秒数, self.callback)

    def callback(self, msg):
        # 解析消息
        data = json.loads(msg.data)
        # 调用算法
        result = self.algorithm.process(data)
        # 发布结果
        self.publisher.publish(String(data=json.dumps(result)))
```

### 8.3 添加新功能的步骤

假设你要添加一个新的评分维度"安全性"（远离障碍物的前沿更好）：

**步骤 1**：在 `core/frontier.py` 中修改算法

```python
class Frontier:
    position: Point3D
    size: int = 0
    info_gain: float = 0.0
    distance: float = 0.0
    safety: float = 0.0      # 新增：安全性分数
    score: float = 0.0

class FrontierDetector:
    def detect_from_map(self, map_data, drone_pos):
        # ... 现有代码 ...
        for cluster in clusters:
            # 计算安全性：到最近障碍物的距离
            safety = self._compute_safety(centroid, map_data)
            frontiers.append(Frontier(
                position=centroid,
                safety=safety,
                # ... 其他字段 ...
            ))

class FrontierEvaluator:
    def evaluate(self, frontiers):
        for f in frontiers:
            f.score = (w_info * info_norm
                       + w_dist * (1 - dist_norm)
                       + 0.2 * f.safety      # 新增
                       - w_revisit * visits)
```

**步骤 2**：写测试

```python
# test/test_explorer.py
def test_safety_score(self):
    det = FrontierDetector(min_size=1)
    map_data = {
        'frontiers': [(1, 0, 3)],
        'occupied': [(2, 0, 3)],  # 附近有障碍物
    }
    result = det.detect_from_map(map_data, (0, 0, 0))
    assert result[0].safety < 1.0  # 离障碍物近，安全性低
```

**步骤 3**：运行测试

```bash
python3 -m pytest test/test_explorer.py -v
```

**步骤 4**：编译运行

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch drone_explore explore.launch.py
```

---

## 9. 常见问题排查

### Q: `colcon build` 失败，找不到包

```bash
# 确保在正确的工作空间
cd ~/explore_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select drone_explore
```

### Q: 运行测试报 `ModuleNotFoundError: No module named 'rclpy'`

```bash
# 必须先 source ROS2 环境
source /opt/ros/humble/setup.bash
python3 -m pytest test/ -v
```

### Q: 浏览器打不开 localhost:8080

```bash
# 检查 visualizer 节点是否在运行
ros2 node list | grep visualizer

# 检查端口是否被占用
sudo lsof -i :8080
```

### Q: `websocket_server` 没有安装

```bash
pip3 install websocket-server
```

### Q: 测试中某个失败了

```bash
# 只运行失败的那个测试，看详细错误
python3 -m pytest test/test_mapper_3d.py::TestOccupancyGrid3D::test_init -v --tb=long
```

### Q: 我修改了代码但没有效果

```bash
# 如果用 --symlink-install，修改 core/ 下的文件不需要重新编译
# 但如果修改了 nodes/ 或 setup.py，需要重新编译
colcon build --symlink-install --packages-select drone_explore
source install/setup.bash
```

### Q: WSL 中访问 Windows 文件很慢

```bash
# 把项目复制到 WSL 文件系统中（而不是 /mnt/c/）
cp -r /mnt/c/Users/你的用户名/drone-explore ~/drone-explore
cd ~/drone-explore
```

WSL 访问自己的文件系统比访问 Windows 文件系统快 5-10 倍。

### Q: `ros2 topic pub` 中文 JSON 报错

确保 JSON 中没有多余的逗号或引号。最安全的方式是把 JSON 存成文件再发布：

```bash
echo '{"data": "{\"points\": [[1,0,0]], \"origin\": [0,0,0]}"}' > /tmp/msg.json
ros2 topic pub --once /drone/pointcloud_json std_msgs/msg/String -f /tmp/msg.json
```

---

## 附录 A：关键概念速查表

| 概念 | 一句话解释 | 代码位置 |
|------|----------|---------|
| Log-odds | 用对数比表示概率，方便累加更新 | `core/occupancy_grid.py` |
| Raycasting | 从传感器沿射线标记空闲/占用 | `OccupancyGrid3D.update_ray()` |
| Frontier | 自由空间与未知空间的交界 | `core/frontier.py` |
| Info Gain | 前沿集群大小，代表可探索空间量 | `Frontier.info_gain` |
| RRT* | 随机采样 + 贪心生长 + 重连优化 | `core/rrt_star.py` |
| Goal Bias | 一定概率直接采样目标点 | `RRTStar3D.plan()` |
| Rewiring | 检查是否有更优的父节点并重连 | `RRTStar3D.plan()` |
| Bezier Curve | 控制点定义的光滑曲线 | `core/path_smoothing.py` |
| Douglas-Peucker | 递归去除偏离小的点简化路径 | `core/path_smoothing.py` |
| Voxel Downsampling | 每个体素保留一个点（质心） | `core/perception.py` |
| DBSCAN | 基于密度的聚类算法 | `core/perception.py` |
| State Machine | 用状态和转移控制行为流程 | `nodes/flight_controller_node.py` |
| ROS2 Topic | 节点间的消息通道 | 所有 `nodes/` 文件 |
| WebSocket | 浏览器和服务器的双向通信 | `nodes/visualizer_node.py` |

## 附录 B：ROS2 常用命令速查

```bash
# 查看所有正在运行的节点
ros2 node list

# 查看某个节点的详细信息（参数、话题）
ros2 node info /mapper_3d

# 查看所有话题
ros2 topic list

# 查看某个话题的消息类型
ros2 topic type /explore/map

# 实时打印某个话题的消息
ros2 topic echo /explore/drone_state

# 手动发布消息
ros2 topic pub --once /drone/pointcloud_json std_msgs/msg/String '{"data": "..."}'

# 运行单个节点
ros2 run drone_explore mapper_3d

# 运行 launch 文件
ros2 launch drone_explore explore.launch.py

# 查看参数
ros2 param list /mapper_3d
ros2 param get /mapper_3d map_resolution
```

## 附录 C：推荐阅读顺序

| 阶段 | 阅读内容 | 目的 |
|------|---------|------|
| 入门 | 本文档 | 理解全貌 |
| 入门 | `core/occupancy_grid.py` | 理解最核心的建图算法 |
| 入门 | `test/test_mapper_3d.py` | 理解测试怎么写的 |
| 进阶 | `core/frontier.py` | 理解决策逻辑 |
| 进阶 | `core/rrt_star.py` | 理解规划算法 |
| 进阶 | `nodes/mapper_node.py` | 理解 ROS2 节点怎么写 |
| 深入 | 参考论文 [10] OctoMap | 理解建图理论基础 |
| 深入 | 参考论文 [1] FUEL | 理解探索策略理论 |
| 深入 | 参考论文 [3] Fast-Planner | 理解轨迹优化理论 |

---

> **下一步学习建议**
>
> 1. 先跑通整个项目，看看效果
> 2. 阅读 `core/occupancy_grid.py`，理解建图原理
> 3. 尝试修改参数（实验 1-3），观察行为变化
> 4. 尝试修改算法（实验 4），添加自己的想法
> 5. 阅读参考论文，理解学术背景
> 6. 在 GitHub 上给项目点个 Star，关注后续更新
