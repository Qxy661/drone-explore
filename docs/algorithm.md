# 算法详解

本文档详细说明 drone-explore 中使用的核心算法及其理论基础。

## 1. 3D 占用栅格建图 (core/occupancy_grid.py)

### 理论基础

基于 Hornung et al. (2013) 的 OctoMap 概率模型 [10]。

每个体素存储 log-odds 值 `l`，表示占据概率：

```
P(occupied) = 1 - 1/(1 + exp(l))
```

传感器更新规则：
- 命中（射线终点）：`l = l + l_occ`，其中 `l_occ = log(P_hit / (1 - P_hit))`
- 未命中（射线路径）：`l = l + l_free`，其中 `l_free = log(P_miss / (1 - P_miss))`

值被限制在 `[l_min, l_max]` 范围内防止溢出。

### 射线投射 (Raycasting)

对于每个传感器测量点：
1. 从传感器原点到测量点画一条射线
2. 射线经过的所有体素标记为 free
3. 射线终点体素标记为 occupied

### 前沿检测 (Frontier Detection)

前沿定义为**与未知空间相邻的自由体素**（Yamauchi, 1997）。

检测算法：
1. 遍历所有自由体素
2. 检查 6 连通邻居是否有未知体素
3. 如果有，该体素为前沿点

参考：FUEL [1] 的 Frontier Information Structure (FIS) 采用增量维护，
我们简化为每帧全量检测。

## 2. Frontier 探索决策 (core/frontier.py)

### 探索策略

采用 Frontier-based Exploration，核心问题：**下一步去哪？**

评估函数：

```
score = w_info * info_gain_norm + w_dist * (1 - dist_norm) - w_revisit * visit_count
```

- `info_gain`：前沿集群大小（代表可探索的未知空间量）
- `distance`：到前沿的距离（越近越好）
- `visit_penalty`：已访问区域的惩罚（避免重复探索）

### 信息增益

参考 Delmerico et al. (2018) [12] 的信息增益度量比较。

我们使用简化的信息增益：**前沿集群中的体素数量**。

更高级的方法（如 Shannon 熵）需要计算每个候选视角覆盖的
未知体素的信息熵变化，计算量较大。

### 前沿聚类

使用简单的基于距离的聚类：将距离小于阈值的前沿点归为同一集群。
集群的质心作为探索目标点。

## 3. 3D 路径规划 (core/rrt_star.py + core/path_smoothing.py)

### RRT* 算法

基于 Karaman & Frazzoli (2011) 的 RRT* 算法，扩展到 3D 空间。

核心步骤：
1. **采样**：goal_bias 概率采样目标点，否则随机采样
2. **最近邻**：找树中离采样点最近的节点
3. **扩展**：沿最近邻到采样点方向扩展 step_size
4. **碰撞检测**：射线投射检查扩展路径是否安全
5. **重连**：在搜索半径内找更优的父节点，重连以优化路径

搜索半径公式（与 EGO-Planner [2] 相同）：

```
r = min(search_radius, gamma * (log(n+1) / (n+1))^(1/d))
```

其中 `d=3`（维度），`n` 是树中节点数。

### B-spline 路径平滑

参考 Fast-Planner [3] 的 B-spline 轨迹优化。

我们使用 Catmull-Rom 到 Bezier 的转换作为简化实现：
- 将路径点作为 Catmull-Rom 控制点
- 转换为三次 Bezier 曲线控制点
- 生成平滑曲线

### Douglas-Peucker 路径简化

在 B-spline 平滑前先用 Douglas-Peucker 算法简化路径，
减少控制点数量，提高平滑效果。

## 4. 深度相机感知 (core/perception.py)

### 点云处理流水线

1. **体素降采样**：每个体素保留一个点（质心），减少数据量
2. **地面分割**：高度阈值法，低于阈值的点为地面
3. **DBSCAN 聚类**：将非地面点聚类为独立障碍物

### DBSCAN

Density-Based Spatial Clustering of Applications with Noise。

参数：
- `eps`：邻域半径
- `min_points`：核心点最小邻居数

算法：
1. 对每个未访问点，找 eps 邻域内的所有点
2. 如果邻居数 >= min_points，创建新聚类
3. 递归扩展聚类（密度可达的点归入同一聚类）
4. 不属于任何聚类的点为噪声

## 5. 飞行控制 (nodes/flight_controller_node.py)

### 状态机

```
IDLE → TAKEOFF → EXPLORING → FOLLOWING_PATH → RETURNING → LANDING → LANDED
                                    ↑                |
                                    └────────────────┘
                                      (path complete)
```

- **IDLE**: 等待探索目标
- **TAKEOFF**: 起飞到巡航高度
- **EXPLORING**: 等待 planner 生成路径
- **FOLLOWING_PATH**: 沿路径飞行，逐航点跟踪
- **RETURNING**: 返航到起点
- **LANDING**: 降落

### 安全约束

- 最大速度限制
- 最大倾斜角限制
- 位置到达阈值
- 碰撞检测（依赖 planner）

## 参考文献

- [1] Zhou et al., FUEL, RA-L 2021
- [2] Zhou et al., EGO-Planner, RA-L 2020
- [3] Zhou et al., Fast-Planner, RA-L 2019
- [6] Wang et al., GCOPTER, T-RO 2022
- [9] Oleynikova et al., Voxblox, IROS 2017
- [10] Hornung et al., OctoMap, Autonomous Robots 2013
- [11] Bircher et al., NBV Planner, 2016
- [12] Delmerico et al., Information Gain Metrics, 2018
