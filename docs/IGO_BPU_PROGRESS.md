# IGO BPU 与录包接入进展（2026-11-07）

生产 IGO 仍在 J6M CPU 运行。它是使用全局参考线和局部代价地图的在线优化器，
不是从原始传感器直接输出控制的端到端神经网络。下面的 BPU 实验没有接入生产规划。

21:29 更新：21 步时间批量化融合模型已在 J6M 执行，一个 BPU 子图、模型内 CPU 节点耗时 0，
完整优化求解中位 CPU 24.92 ms / 融合 BPU 100.76 ms。123 对最终控制及所选预测轨迹一致，
24 组扩展数值审计仍有 1 组近零速换向超原阈值；统一零值规范的诊断 oracle 通过不等同
生产原始 oracle 通过。未接入实际控制；详见 [融合实验报告](IGO_BPU_FUSED.md)。

19:10 更新：批量阿克曼预测与参考线代价的分步 BPU 模型也已上板，与原 C++ 在 33 个录包
快照和 8 个合成场景对比，包含完整车体与制动检查。修正浮点近零换向状态后，数值和运动学
检查通过，最终控制量一致；完整求解中位 CPU 25.42 ms、BPU 分步版 302.75 ms，未提速。
模型本身 profiling 确认落在 BPU，但分步提交成本较大。完整报告、源码及复现步骤见
[IGO 批处理实验](IGO_BPU_BATCH.md)。这补充了下文早期输入提取检查，仍不是闭环实车验收。

## 已实测：编译和板端算子

复用本机已有 QEMU x86 环境和 HBDK 4.11.11，在 Jetson/aarch64 上生成了 nash-m HBM。
这证明小型固定计算图可以在当前环境编译，不代表完整 HEAL 训练、量化工具链已经就绪。
链接器适配仅在私有挂载命名空间和编译进程生效，没有修改原 SDK、系统 binfmt 或板端 current。

`igo_cost_probe` 输入为 F32 `[1,48,21,5]`，输出为 F32 `[1,48]`，计算
`sum(features² * [5,1,5,0.04,0.02])`。它只验证代价项归约，不包含 IGO 自然梯度更新、
阿克曼预测、路径匹配、碰撞检查和终端代价，不可直接当作完整 IGO 替代实现。

使用 OE 3.9.1 的 UCP/DNN 3.15.8、HBRT 4.11.11 和现有常驻张量执行器，在 J6M 实跑：

| 指标 | 结果 |
|---|---:|
| 7 组零值、常数、正负随机数测试最大相对误差 | 6.62e-7 |
| profiling BPU 核心处理平均耗时 | 0.236 ms |
| `hrt_model_exec` 平均任务延迟 | 0.323 ms |
| Python 常驻接口含检查、输入/输出复制、提交的中位耗时 | 0.530 ms |
| 同一接口总耗时 P95 | 0.762 ms |
| 同板 NumPy 参考计算中位耗时 | 0.056 ms |

profiling 显示一个 BPU 子图，模型 CPU 推理节点耗时为 0；这不表示调度、复制和调用端不占 CPU。
NumPy 参考不是生产 C++ IGO 基线；上述对比只能说明这个很小的归约算子不值得单独卸载。
**没有测得完整 IGO 加速收益，因此没有将该算子接入导航。** 后续应测更大批次的预测或
碰撞预计算，并比较完整 IGO 的端到端耗时，而不是只报告设备计算时间。

证据：`validation/igo_bpu_20261107/cost_board_retry/` 下的 `result.json`、
`model_info.log`、`profile/profiler.log`、`manifest.json`。首次测试因断电后自动恢复的旧
相机 receiver 持有 BPU 锁而未执行；旧 sender/link/receiver 已停止，当前四路 BEV 服务保留。

```bash
python3 tools/igo_bpu/emulated_compile.py --output validation/igo_bpu_new/compiled
python3 tools/igo_bpu/validate_board.py \
  --sdk runtime/oe391_20261101/horizon_j6_open_explorer_v3.9.1-py310_20260821 \
  --model validation/igo_bpu_new/compiled/model.hbm \
  --output validation/igo_bpu_new/board
```

## 已实测：只抽取规划需要的录包输入

从“地下车库自选覆盖1”的第 4、5 段抽取 TF、轮速 `/odom`、局部代价地图及更新、已记录
的 Navfn 全局参考线。没有抽取相机、BEV、点云、IMU、底盘命令或清扫服务，也没有发布到
任何 ROS master。原包的 inode、大小、修改时间在读取前后相同。

生成 `validation/igo_bpu_20261107/replay_inputs/igo_inputs.bag`，10,335,250 字节；
包含 4,799 条 TF、1,199 条里程计、182 条代价地图更新、33 张完整局部代价地图和 2 条参考线。
33 张完整地图均能在采集时刻查到 `map -> base_link`，且有时间差不超过 0.3 s 的此前轮速，
已保存为独立 NPZ 快照。位姿使用录包 TF，`/odom` 只提供 twist，没有把轮式里程计坐标当 map。

这是**输入提取与时间/坐标接入验证**，尚不是 IGO 闭环回放或 CPU/BPU 规划等价性验证。
包里没有对应 action goal 的连续记录，因此只能把 Navfn 路径作为固定实验参考，不能声称
它始终是车辆当时的活动目标。OccupancyGrid 还是原 costmap 的有损编码，后续解码时必须
统一 CPU/BPU 输入，不能称与历史内部 costmap 逐字节相同。

```bash
source /home/slam/robot_ws/.deps/setup.bash
python3 tools/igo_bpu/extract_replay.py \
  --bags rosbags/地下车库自选覆盖1/localization_4.bag \
         rosbags/地下车库自选覆盖1/localization_5.bag \
  --parameters rosbags/地下车库自选覆盖1/parameters_start.json \
  --output validation/igo_inputs_new
```

脚本只读原包并写新目录，不创建 ROS 节点；为避免误覆盖，已有输出包时要求换输出目录。
