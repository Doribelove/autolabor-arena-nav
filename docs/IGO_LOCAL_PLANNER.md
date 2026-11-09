# IGO 阿克曼局部规划（2026-11-07）

新增 ROS1 `nav_core::BaseLocalPlanner` 插件 `igo_local_planner/IGOLocalPlannerROS`。
原全局规划仍提供参考路径，IGO 每个控制周期优化车体局部运动。默认完整导航配置已选 IGO，
此前完成的运动结果都是仿真，没有向真实 ROS master 发送实验目标、初始位姿或速度。
11 月 7 日断电后，用户要求接入 MID360 查看 IGO，但暂不启动底盘控制，已增加下述
`--no-chassis` 启动方式；正常导航的默认控制链不受影响。

## 实现

参考 [Information-Geometric Optimization, JMLR 2017](https://www.jmlr.org/papers/v18/14-467.html)。
这是自行实现的对角高斯 IGO 局部控制器，不是某个现成 IGO 导航仓库的移植，也没有将 TEB
或纯随机采样改名为 IGO。

优化变量是有限时域内的速度与曲率控制结点；曲率对应转角 `delta = atan(wheelbase * curvature)`。
默认 4 s 时域、10 个控制结点，每方向每轮 48 个样本、4 轮更新。前进、倒车参考种子与左右
局部绕障种子帮助初始化；每个周期平移上一周期的解。全局路径不会被本插件修改。

每轮从 `N(m, diag(variance))` 采样，按轨迹代价排序。最优 25% 分位获得归一化权重 `w_i`，
同代价的样本平分其排名权重。自然梯度的离散更新为：

```text
m_new        = m + eta_m * sum_i w_i * (u_i - m)
variance_new = variance + eta_v * sum_i w_i * ((u_i - m)^2 - variance)
```

这里 `eta_m=0.65`、`eta_v=0.25`。更新使用约束裁剪前的高斯样本，避免将裁剪后的分布
误当高斯。方差上下界和每周期重新搜索是实现中的工程处理，不声称保持完整仿射不变性或
具有全局最优保证。不可行样本只能影响搜索方向，绝不能被选为输出控制。

轨迹代价包括有序参考线距离、车身朝向、沿参考线的进度、障碍附近代价、末端位置/朝向和
控制平滑项。ROS 包装层保留已有全局规划器的每目标 yaw-free 协议；覆盖/Hybrid 精确目标
继续要求原终点朝向。普通导航可选前进/倒车，覆盖直扫固定前进，Hybrid 连接按原任务指定
档位。换向先经过零速，不能原地旋转。

硬约束使用现有速度、加速度和转弯半径。曲线制动同时考虑线加速度与角加速度，避免最后
单独裁剪角速度破坏角加速度约束。轨迹用局部代价地图快照检查整个凸多边形内部及边缘；
相邻位姿之间按所有外廓点位移不超过 0.45 个栅格细分，并额外检查预测时域后的制动段。
这是有限分辨率离散碰撞检查，不是连续空间形式化安全证明。未知格沿用障碍处理。

现用几何：轴距 0.65 m，最小转弯半径 1.35 m；物理外廓相对 `base_link` 前 1.22 m、
后 0.52 m、左右各 0.40 m；使用代价地图已有的 0.10 m 余量后为 1.94 × 1.00 m。
常规上限继承现有启动配置：前进 0.8 m/s、倒车 0.3 m/s、角速度 0.6 rad/s。
Qt/覆盖任务对速度和加速度的修改仍会动态传入局部规划器。

IGO 在 **J6M CPU** 上运行，不使用 BPU；现有视觉流水线不变。局部代价地图仍来自原传感器
处理链路，没有新增运动许可、速度中继或急停层。

## 与原工程的连接

| 文件 | 作用 |
|---|---|
| `src/navigation_arena/igo_local_planner/` | 优化核心、ROS 插件、参数及仿真实验 |
| `src/application/autolabor_coverage/scripts/coverage_manager.py` | 选择实际局部规划命名空间；将原任务限速/档位/终点容差传给 IGO 并在任务结束后恢复 |
| `src/scripts/robot_bringup/launch/navigation_j6m.launch` | 可选 IGO/TEB；全局规划、代价地图和已有控制链不变 |
| `src/platform/autolabor_dual_host/launch/j6m_fastlio_navigation.launch` | 透传局部规划选择 |
| `scripts/conbine_live_session.py`、`scripts/conbine_live/run_inner.sh` | 将 IGO 库和生成接口装入本次板端 overlay，检查 ABI，不修改固定 release/current |
| `config/conbine_live.json` | 默认完整导航选 IGO |
| `scripts/validate_igo.sh`、`scripts/validate_igo_j6m.py` | 独立构建、主机与 J6M 隔离验证 |
| `tools/plot_igo_simulation.py` | 从实际仿真 CSV 生成路线图及离线交互回放 |

原 `/cmd_vel_teb` 和 Hybrid/TEB mux 名称保留兼容，它们在选择 IGO 时承载的是 IGO 指令。
新动态参数服务在 `/move_base/IGOLocalPlannerROS/set_parameters`；不创建假的 TEB 参数服务。
TEB 特有的优化权重/迭代设置不会伪装成 IGO 参数；IGO 的权重、采样数、步长在自己的参数服务中设置。
Qt 现有通用速度/加速度和清扫参数继续可用；历史 TEB 专用调参项不影响 IGO。

真实路径话题：

```text
/move_base/IGOLocalPlannerROS/global_plan
/move_base/IGOLocalPlannerROS/local_plan
/move_base/IGOLocalPlannerROS/status
```

为现有嵌入式 RViz 同时发布旧 `TebLocalPlannerROS/global_plan`、`local_plan` **显示别名**。
控制器身份以 `/move_base/base_local_planner` 和 IGO status 为准；下次 IGO 完整启动时 Qt 标题
显示“IGO局部规划”。

## 已经实测

主机 Jetson AGX Orin/aarch64 构建的同一 ROS 库，已在 J6M 现有 Ubuntu ROS chroot 中加载并
运行。板端仿真实际目录为 `/map/conbine_navigation/igo-sim-20261107_164129`。
测试使用独立网络和 PID 命名空间，只有回环网络和最小虚拟设备，没有底盘或雷达设备。

六个核心运动学闭环场景均达到测试容差：

| 场景 | 模拟时长 s | J6M 求解 P95 ms | J6M 最大 ms |
|---|---:|---:|---:|
| 前进直线 | 6.3 | 10.66 | 11.90 |
| 倒车直线 | 5.9 | 7.01 | 7.81 |
| 前进 2 m 半径弯道 | 3.0 | 13.03 | 13.04 |
| 倒车 2 m 半径弯道 | 9.4 | 12.07 | 12.38 |
| 自动选择倒车 | 6.4 | 14.12 | 21.17 |
| 全局直线不变、局部绕障后回线 | 11.6 | 60.62 | 62.18 |

这里的时长来自积分模型，求解耗时来自 J6M 实际 CPU 时钟。前进/倒车/弯道测试最大参考线
偏差约 0.046～0.086 m；绕障最大偏移 0.825 m 是避障需要，不能当跟踪精度。另检查车体内部
孤立障碍、未知格策略、被堵路线、不可避免的制动碰撞、零速不旋转、换向过零与曲线制动约束。

完整 ROS `move_base + Navfn + IGO + 模拟底盘` 在 J6M 上完成连续三个目标，均为 action
`SUCCEEDED`：前进 3 m、倒车至 X=1 m、自动方向到 X=-1 m。目标位置误差分别约
0.030、0.179、0.158 m，测试位置容差为 0.20 m。这是理想仿真结束误差，**不是实车精度**。
203 个 ROS 控制回调，包含取图、局部参考处理和求解，P50 **9.12 ms**、P95 **21.55 ms**、
最大 **24.60 ms**；此 ROS 场景为空地，绕障性能看上表，不混为一个数字。

原覆盖状态机 172 项测试通过，新增 IGO 任务限速/换向/恢复接口测试通过。
实际展开生产 launch 的 622 项参数，对比只出现局部规划选择和 IGO 参数差异；原全局规划器、
全局代价地图、地图、原控制链参数未变化。证据在 `validation/igo_20261107/`，包括
`launch_check.json`、`contracts.log`、`j6m_ros/ros_simulation.json` 和轨迹 CSV。

## 复现仿真与查看路线

在本项目现有 Jetson 环境中执行，独立构建目录不会替换正在运行的原 devel：

```bash
cd /home/slam/robot_j6m_ws_conbine
bash scripts/validate_igo.sh build
bash scripts/validate_igo.sh test
bash scripts/validate_igo.sh contracts
bash scripts/validate_igo.sh launch
bash scripts/validate_igo.sh sim
python3 scripts/validate_igo_j6m.py
python3 tools/plot_igo_simulation.py validation/igo_20261107
xdg-open validation/igo_20261107/igo_simulation.html
```

`test` 不需要 ROS master；`sim` 在私有回环网络中启动模拟导航，不接入真实导航 master。
板端脚本只上传到新建 `igo-sim-*` 目录并运行隔离测试，保留每次证据。HTML 可离线选择场景、
播放/暂停、拖动时间，蓝色为原全局参考线、绿色前进、橙色倒车、车头蓝线为前刷。

## 后续启用真实导航与回退

仅查看真实传感器和规划、不启动底盘接口：

```bash
bash scripts/conbine_live.sh start --no-chassis --config config/conbine_live.json
```

不挂载 USB-CAN，不启动 M2 驱动或速度下发网关，也不启动依赖该网关的 FOD 仲裁器。
Qt 标题与会话元数据标明底盘接口关闭。没有轮速 `/odom`，仅适用于静止规划查看；
不替代带轮速反馈的闭环实车验证。地图定位依然需要雷达数据和正确的初始位姿。
模式切换须先停止当前会话，不会通过重复 start 静默开启底盘。

后续需要正常实车控制时，既有完整导航入口会加载默认配置中的 IGO（**当前用户要求暂不执行**）：

```bash
bash scripts/conbine_live.sh stop
bash scripts/conbine_live.sh start --config config/conbine_live.json
```

相机原有服务可继续运行；上面不会自动开始清扫或自动选择实车目标。按既有流程匹配真实
初始位姿，随后由 Qt 设置目标/开始任务。在配置中将 `local_planner` 改成 `teb` 后正常重启
即可回到旧 TEB；其他没有该字段的已有配置继续默认 TEB。

运行后可在已加载工程 ROS 环境的终端核实：

```bash
rosparam get /move_base/base_local_planner
rostopic echo -n 1 /move_base/IGOLocalPlannerROS/status
```

待验证项是本车真实转向响应、执行延迟/轮胎滑移、定位噪声、真实障碍避让和长时间任务表现。
当前使用时刻的局部障碍快照，没有对移动人员做未来轨迹预测，也不声称这些仿真保证所有场景
都能通过。真实场地实验应记录定位/里程计/速度、两条规划路径和 IGO status 再比较跟踪效果。
