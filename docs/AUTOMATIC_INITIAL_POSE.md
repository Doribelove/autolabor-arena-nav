# 旧地图自动匹配位姿按钮

Qt **综合页 → 地图上方 →“自动匹配位姿”**。程序启动时保持待命；只有点击按钮才搜索一次，
不会自动初始化，不会在失败后反复重试。原“② 设置初始位姿”保留，搜索期间手动设置会让
本次自动结果作废。按钮只请求定位，不发送导航目标、清扫开始或底盘速度。

搜索没有可靠候选，或相似走廊使多个候选难以区分时，界面显示匹配失败，不发送新的
定位初值。失败不会删除旧地图或已有定位估计。已建立的连续 FAST-LIO/ICP 定位仍沿用原
运行机制；该按钮控制的是全局位姿搜索。几何上完全相同的不同场景无法仅靠激光保证区分，
匹配指标不是独立真值精度。

## 处理过程

1. 读取当前加载的三维旧地图、实时 `/cloud_registered` 和同一采集时刻的 `/Odometry`。
   把点云转换到当前 body 坐标，保留完整三维变换，避免把 `camera_init` 的启动姿态误作车头朝向。
2. 提取墙、柱等竖向结构，在整张先验地图搜索平面位置和 ±180° 朝向。
   当前使用 0.3 m 栅格、5° 角度步进及 FFT 相关计算，保留 24 个不同候选。
3. 对候选进行多高度三维 ICP，以及点到平面精化；按全部输入点计算重叠率、残差和匹配分数，
   对空间分离的次优候选计算分数差。当前接受条件为重叠率 ≥0.65、残差 ≤0.28 m、分数 ≥0.5、
   候选差 ≥0.05；高度初值搜索 -3、-1.5、0、1.5、3 m。它是有限候选搜索，不保证全局最优。
4. 用搜索之后新采集的一帧再次核对变换。若期间收到手动初值或更换先验，不提交旧搜索结果。
5. 将完整 `map_T_camera_init` 交给原定位器，保持其原有 ICP 检查和连续匹配确认。
   自动搜索节点自身不发布 TF，地图到里程计的 TF 仍由原 C++ 定位器负责。

相关思想可参阅 [Cartographer 全图相关匹配接口](https://github.com/cartographer-project/cartographer/blob/master/cartographer/mapping/internal/2d/scan_matching/fast_correlative_scan_matcher_2d.h)；
本实现使用独立编写的相关搜索与 ICP，并未嵌入 Cartographer。
FFT 运算调用 [SciPy fftconvolve](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.fftconvolve.html)。

## 接口与文件

- `/fast_lio/auto_initialize`：`std_srvs/Trigger`，Qt 单次点击请求，忙时拒绝重复请求。
- `/fast_lio/auto_initialization_status`：JSON 状态、是否忙、请求次数及匹配指标；Qt 直接显示结果。
- `/fast_lio/automatic_initial_transform`：`geometry_msgs/TransformStamped`，仅可靠候选通过后发布。
  header 为 `map`、child 为 `camera_init`，时间戳来自新采集的雷达帧。
- `src/localization_fastlio/fast_lio_localization/scripts/global_pose_search.py`：与 ROS 无关的搜索核心。
- 同目录 `automatic_initial_pose.py`：按钮请求、同步点云、结果检查和一次性提交。
- `src/application/autolabor_operator_gui/src/auto_initial_pose.cpp`：按钮及状态显示。

搜索在 Jetson CPU 执行，原三维连续定位和 IGO 仍在 J6M；没有改变全局规划、雷达标定或地图。
会话结果保存在 `runtime/conbine_live/session-*/auto_initial_pose/`。待命时只有 `status.json`，
每次点击后才生成 `attempt_*.json`。

## 构建和启动

```bash
cd /home/slam/robot_j6m_ws_conbine
bash scripts/build_auto_initial_pose.sh
bash scripts/conbine_live.sh stop
bash scripts/conbine_live.sh start --no-chassis
```

构建只生成 `runtime/auto_pose_build`、`runtime/auto_pose_devel`。有地图会话自动装入新 Qt 与
支持完整初值的定位器，并启动**待命**的匹配服务；不需要额外点解锁或确认。缺少这些编译产物
时原导航入口继续使用旧程序。无地图模式不加载此旧地图匹配模块。当前用户要求底盘保持关闭。

## 验证范围

```bash
OPENBLAS_NUM_THREADS=1 python3 src/localization_fastlio/fast_lio_localization/test/test_global_pose_search.py
bash scripts/validate_auto_initial_pose.sh
```

第二条在私有网络、最小虚拟设备的 ROS master 中运行，使用本次只读抓取的真实点云作为
固定测试夹具（`validation/auto_initial_pose_20261107/`，不随 Git 分发）。完整流程实际调用
新按钮的服务和原 C++ 定位器，不连接真实 ROS master，也没有底盘节点。

覆盖未知 XY/yaw/高度恢复、两个相同房间拒绝强行选址、无结构点云拒绝；以及待命不发初值、
Qt 点击只请求一次、重复请求去重、真实采集点云匹配后 C++ 定位成功、失败不重试、过期数据
拒绝及手动初值优先。地图内样本成功不代表已经验证任意地图外场景或所有重复走廊。
