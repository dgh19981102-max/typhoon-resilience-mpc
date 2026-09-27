# 台风灾害下配电网韧性恢复 v2.0

[English](README.md) | 中文

项目展示页：https://dgh19981102-max.github.io/typhoon-resilience-mpc/
### 多类型抢修资源协同 + 滚动时域优化 (MPC)

本项目是对 2025 年版"台风下配电网故障抢修与移动储能调度"项目的全面升级。原项目以 IEEE 33/118 节点系统为对象，采用常规抢修队 + 移动储能车 (MESS) + 改进遗传算法 / 启发式规则进行恢复调度。v2.0 在保留整体研究问题的基础上，对**故障建模、测试系统、抢修方式、MESS 模型和求解方法**全部进行了替换与更新。

---

## 1. 新旧版本对照

| 模块 | 原项目 (v1) | 本项目 (v2) |
|---|---|---|
| 台风模型 | 固定强度曲线 + 直线移动，风速按距离线性估算 | **Holland 参数化梯度风场**：Rmax、B 采用 Vickery 经验公式；含科氏力、移动不对称修正、登陆后气压差指数衰减、风剖面高度修正 |
| 故障生成 | 人工指定故障线路与时刻 | **易损性曲线 + 时序蒙特卡洛**：杆塔/导线对数正态易损性，按档距与线路长度累积；**k-medoids 场景削减**选取代表场景 |
| 测试系统 | IEEE 33 / 118 节点 | **IEEE 69 节点**(主算例)，保留 33 节点接口；坐标由拓扑自动生成 |
| 抢修方式 | 常规抢修队 + 机动队，就近派遣 | **无人机巡检 + 带电作业机器人 + 抢修车班组**多类型协同；考虑作业风速规程、故障定位、资源-故障兼容性、疲劳轮休 |
| MESS 模型 | 按优先级规则逐辆派遣 | **时空网络 (Time-Space Network)** 模型，行驶时间随路况变化，与网络运行联合优化 |
| 网络运行 | 逐条试探闭合联络线 | 全部开关参与的**网络重构 + 微网孤岛形成**，单商品虚拟流保证辐射状 |
| 潮流 | 简化功率平衡 | **LinDistFlow** 线性化潮流，含电压约束 |
| 求解方法 | 改进遗传算法 (GA) / 启发式 | **滚动时域 MPC + 混合整数线性规划 (MILP)**；抢修任务分配同样采用滚动优化 |
| 评价指标 | 供电率、一级负荷恢复时间 | 加权缺供电量、一级负荷缺供电量、**韧性梯形 Φ-Λ-Ε-Π 指标**、韧性曲线面积 |

---

## 2. 方法概述

### 2.1 台风风场与故障场景

梯度风速采用 Holland (1980) 模型：

    Vg(r) = sqrt( B·Δp/ρ · (Rmax/r)^B · exp(-(Rmax/r)^B) + (r·f/2)^2 ) − r·f/2

- `ln Rmax = 3.015 − 6.291e-5·Δp² + 0.0337·φ` (Vickery 2000)
- `B = 1.881 − 0.00557·Rmax − 0.01097·φ` (Vickery & Wadhera 2008)
- 登陆后 `Δp(t) = Δp0·exp(−a(t − t_land))`
- 地表折减 + 移动方向右侧增强 + 幂律风剖面换算到线路高度

线路失效概率由杆塔与导线两部分组成：

    P_tower = 1 − (1 − Φ(ln(v/m_t)/β_t))^n_tower
    P_cond  = 1 − (1 − Φ(ln(v/m_c)/β_c))^L

对每条线路抽取固定随机阈值，与"累计最大阵风"对应的失效概率比较，得到时序一致的失效时刻与失效类型 (导线 / 杆塔 / 复合)。对大量样本按"加权影响负荷"距离做 k-medoids 聚类，选取主要簇中故障重数最接近期望值的簇中心作为代表场景。

### 2.2 多类型抢修资源

| 资源 | 能力 | 作业风速限值 | 作业时间 |
|---|---|---|---|
| 巡检无人机 UAV | 定位故障、识别故障类型 | 12 m/s (起飞限制) | 0.1 h + 线长/15 km/h，含换电 |
| 带电作业机器人 ROBOT | 仅修复**已确认的导线故障**，无需停电 | 10.7 m/s (5 级风，带电作业规程) | 0.8 h |
| 抢修车班组 CREW | 导线 / 杆塔 / 复合故障 | 13.8 m/s (6 级风，高处作业) | 2.0 / 5.0 / 6.5 h；未定位需人工巡线 |

- 地面车辆在风速 > 20 m/s 时停驶待命；强风期路况折减行驶速度
- 班组连续工作 12 h 需轮休 4 h，超过 8 h 效率下降 15%
- 无人机先行定位可省去班组巡线时间，并让机器人承担导线故障

### 2.3 滚动时域 (MPC) 网络恢复模型

每个时间步求解一个 H 步 (默认 4 × 0.5 h) 的 MILP，只执行第一步：

- **决策变量**：各支路开关状态、节点带电状态、电源激活、负荷恢复比例、潮流、电压、DG/ESS 出力、MESS 停靠位置与时空路径、MESS 充放电
- **辐射状 + 孤岛约束**：单商品虚拟流，`Σa = Σe − Σs`，保证每个带电连通分量恰好有一个构网电源 (变电站 / ESS / MESS)
- **LinDistFlow** 电压降约束 (big-M 松弛)
- **MESS 时空网络**：候选停靠点间转移弧，行驶步数由路网距离和实时路况计算
- **预测信息**：台风路径预测给出 DG 可用出力；抢修预计完成时间给出未来线路可用性
- **目标**：最小化加权缺供电量 + 开关动作代价 + MESS 行驶代价 − 末端储能剩余电量价值

抢修任务分配也采用滚动优化：以"故障下游未恢复加权负荷 × 前瞻窗口内可恢复时长"为收益，考虑行驶时间、按台风预测的等风时间和作业时间，求解指派 MILP。

---

## 3. 对比策略

| 策略 | 抢修资源 | 抢修派遣 | MESS | 网络运行 |
|---|---|---|---|---|
| S1 传统 | 3 支抢修班组 (与原项目一致) | 最近优先 | 优先级规则 | 单步优化 |
| S2 多资源 + 启发式 | 3 班组 + 2 无人机 + 2 机器人 | 最近优先 | 优先级规则 | 单步优化 |
| S3 多资源 + MPC (本文) | 同 S2 | 滚动优化指派 | 时空网络联合优化 | 4 步 MPC |

---

## 4. 运行方法

```matlab
% MATLAB R2020b+ (需 Optimization Toolbox 的 intlinprog)
cd TyphoonResilience_MPC
main
```

也可在 **GNU Octave 8+** 中运行 (自动改用内置 glpk 求解器，速度较慢)。

常用修改都在 `config/defaultConfig.m`：
- `cfg.caseName = 'ieee33'` 切换到 33 节点系统
- `cfg.scenarios(k).dp0` 调整台风强度
- `cfg.mpc.horizon` 调整预测时域
- `mpc/solveMILP.m` 可替换为 Gurobi / CPLEX (如通过 YALMIP)

输出保存在 `results/`：`metrics.csv`、`results_v2.mat` 和 5 张结果图。

---

## 5. 目录结构

```
TyphoonResilience_MPC/
├── main.m                      主程序
├── config/defaultConfig.m      全部参数
├── data/                       IEEE 69 / 33 节点数据、自动布局
├── typhoon/                    Holland 风场、易损性与场景生成
├── resources/                  多类型资源、任务时间、派遣与状态推进
├── mpc/                        MPC 网络恢复模型、MILP 求解接口
├── sim/                        时序仿真主循环、DG 出力预测、保底运行
├── eval/                       韧性指标与绘图
├── utils/                      网络预处理
└── results/                    运行结果
```

---

## 6. 仿真结果 (IEEE 69 节点)

两个代表场景：场景 1 为中等强度台风 (9 重故障，含 2 处杆塔故障)；场景 2 为强台风 (17 重故障，含 5 处杆塔故障)。仿真时长 36 h，步长 0.5 h。

| 场景 | 策略 | 缺供电量 (kWh) | 加权缺供电量 | 一级负荷缺供电量 (kWh) | 最低供电率 | 全部恢复时间 | 韧性指数 |
|---|---|---|---|---|---|---|---|
| 1 | S1 传统 | 2376 | 5765 | 0 | 96.0% | 27.5 h | 0.983 |
| 1 | S2 多资源+启发式 | 2068 | 4952 | 0 | 96.0% | 25.5 h | 0.985 |
| 1 | **S3 多资源+MPC** | **1675** | **4212** | 0 | **96.8%** | **19.0 h** | **0.988** |
| 2 | S1 传统 | 14574 | 52611 | 2779 | 77.7% | >36 h (7 处未修复) | 0.894 |
| 2 | S2 多资源+启发式 | 10213 | 34922 | 1712 | 77.7% | 26.0 h | 0.925 |
| 2 | **S3 多资源+MPC** | **8217** | **23144** | **747** | **82.9%** | **26.0 h** | **0.940** |

主要结论：

- 强台风场景下，与传统策略相比，本文方法的**加权缺供电量降低 56%**，**一级负荷缺供电量降低 73%**，一级负荷平均停电时间由 2.8 h 降至 0.9 h
- 其中引入无人机与带电作业机器人 (S1→S2) 贡献约 34% 的加权缺供电量下降；滚动优化协同 (S2→S3) 在此基础上再降低 34%
- 中等强度场景下，全部恢复时间由 27.5 h 缩短至 19.0 h
- 甘特图显示强风期 (约 0–14 h) 地面资源主要处于停驶/等风状态，风速回落后无人机先行定位，机器人快速处理导线故障，班组集中处理杆塔故障，体现了分工协同

> 说明：以上结果由 GNU Octave + glpk 求解得到，部分时间步因求解时限退化为单步优化；使用 MATLAB intlinprog 或 Gurobi 结果可能略有差异。

![韧性总览](docs/figures/fig_overview.png)
![资源调度与台风窗口](docs/figures/fig_operations.png)
![储能 SOC](docs/figures/fig_storage.png)

---

## 7. 局限与可扩展方向

- 台风路径按确定性预测处理；可引入路径集合预报做随机 / 鲁棒 MPC
- MPC 未预测未来新增故障；可结合线路实时失效概率做预防性调度
- 开源求解器 glpk 在大规模时域下会触发时限，程序会自动降级为单步优化；使用 intlinprog 或 Gurobi 可避免
- 抢修资源协同作业 (如机器人与班组同时处理复合故障) 可进一步建模为多资源联合调度
- 可扩展为深度强化学习与 MPC 结合的混合决策框架

## 参考文献

1. Holland G J. An analytic model of the wind and pressure profiles in hurricanes. Monthly Weather Review, 1980.
2. Vickery P J, et al. Simulation of hurricane risk in the U.S. using empirical track model. J. Struct. Eng., 2000.
3. Vickery P J, Wadhera D. Statistical models of Holland pressure profile parameter and radius to maximum winds of hurricanes. J. Appl. Meteor. Climatol., 2008.
4. Baran M E, Wu F F. Network reconfiguration in distribution systems for loss reduction and load balancing. IEEE Trans. Power Delivery, 1989.
5. Panteli M, et al. Metrics and quantification of operational and infrastructure resilience in power systems. IEEE Trans. Power Systems, 2017.
6. Lei S, Chen C, et al. Routing and scheduling of mobile power sources for distribution system resilience enhancement. IEEE Trans. Smart Grid, 2019.
