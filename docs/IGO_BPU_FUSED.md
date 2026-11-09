# IGO 21 步融合 BPU 实验（2026-11-07）

用户要求将 21 步预测和参考线代价合成一次 BPU 任务后比较效果。本实验沿用 48 条候选、
10 个控制结点、4 秒时域、原 IGO 采样与自然梯度更新；不改变全局规划、实际车体参数或
生产控制代码。当前导航继续运行 CPU IGO，底盘接口关闭。21:28 时间批量化融合版已编译成功，
21:29 J6M 独立测试完成，证据在 `validation/igo_bpu_fused_20261107/`。

21:38 用户明确选择“保留实验版本，还是使用 J6 的 CPU”。已实读 J6M move_base 使用
`igo_local_planner/IGOLocalPlannerROS`，其进程加载原 `libigo_local_planner.so`，没有加载
DNN/HBRT/UCP 推理库；默认配置继续选择 igo。原全局规划和车体约束保持，不需要重启导航。
实验源码、两个已生成 HBM、日志和验证结果均保留，清单为
`cpu_selection_and_retention.json`；剩余 opt=2 编译已正常发 TERM 停止（退出码 143），
自动对照进程已停止，未将它记成编译器自身故障。停止前展开版也已完成板端测量：
完整求解中位 CPU 24.62 ms / BPU 129.10 ms，独立保存在
`validation/igo_bpu_fused_unrolled_20261107/`，没有覆盖下方时间批量版报告。
两份 BPU 实验均未集成到实际导航，后续只有用户重新要求实验时才继续。

## 21:29 板端实测结果

**21 步预测和参考线代价已合成一次模型调用并在 BPU 上执行。相比旧分步版有改善，
但完整求解仍慢于原 C++ CPU，因此没有接入生产控制。**

| 完整优化器求解 | 中位数 | P95 |
|---|---:|---:|
| 本轮交替运行的原 C++ CPU | 24.92 ms | 34.52 ms |
| 21 步时间批量化 BPU + 原 CPU 几何检查 | 100.76 ms | 110.61 ms |
| 上轮分步 BPU（不同时间的同板实验） | 302.75 ms | 312.98 ms |

相对上轮分步实验，中位耗时减少约 66.7%，但仍是本轮 CPU 的约 4.04 倍。
两轮不仅提交次数不同，也包含候选连续存储和时间批量化的优化，不能把全部收益归因于
提交次数。输入仍为同一组 33 个录包快照加 8 个合成场景；41 组各 3 个种子，共 123 对，
12 组起点碰撞立即返回，上表只统计其余 87 对真正优化的求解。
最终可行性判断、控制量和经原双精度复核后的所选预测轨迹均一致；这是固定输入实验，
不是闭环实车行驶或定位精度验收。24 组额外数值审计的严格原始 oracle 仍有第 18 组失败，
最大位置差 0.035723 m；统一零值规范后的诊断 oracle 通过，详情见下节。

`hrt_model_exec` 实际加载得到一个 `igo_batch_rollout_cost` 模型，输出 `[1,48,21,6]`。
20 帧 profiling 显示 **一个 BPU 子图、模型内 CPU 节点耗时 0**；BPU 核心处理平均
8.988 ms，工具报告平均模型任务延迟 9.286 ms。Python 常驻接口每批含准备/复制中位
10.208 ms；每次优化 8 批，共 8 次主机提交。720 次实际提交包括 24 次审计和 87×8 次求解。
模型内无 CPU 节点不表示整个 IGO 或提交/拷贝不用 CPU；全车外廓、未知格、扫掠/制动检查、
采样和自然梯度更新仍在原 CPU 代码执行。检查全部运动学约束通过、回调错误为空。

HBM：`compiled_time/model.hbm`，9,070,496 字节，SHA-256：
`0bf397114382a4eebe142451dfbeec9f03816259f0aa7f049509e70489ac6b17`。
编译参数 nash-m/F32/opt=0/jobs=6/max_time_per_fc=1000，外部进程耗时 3914.08 秒。
`process.json` 返回码 0，`model_info.log` 和 `profile/profiler.log` 保留板端证据；
`completion_verified.json` 核对本地模型、板端结果和自动流程的 SHA-256 一致。
其他编译候选的结果必须另存，不能覆盖本轮报告或混用其模型哈希。

![完整求解耗时](../validation/igo_bpu_fused_20261107/latency_comparison.png)
![固定输入预测轨迹，非实车行驶](../validation/igo_bpu_fused_20261107/prediction_comparison.png)

## 合并的内容

原分步版每批调用设备 21 次。新图在一次模型调用内完成控制插值、21 次有时序依赖的
阿克曼积分、有序参考线匹配、路径/朝向/进度/平滑/终点代价，返回所有预测状态供原 C++
进行完整外廓及制动段碰撞检查。一次实际优化仍为 8 批，但主机提交次数由 168 次降为 8 次。
设备内部仍需要依序积分；“一次调用”不表示 21 个时间步可以无视依赖同时执行。

输入仍为控制 `[1,48,10,2]`、初态 `[1,1,1,5]`、参考线段 `[1,1,96,10]`、
参数 `[1,1,1,22]`，输出 `[1,48,21,6]`。内部将候选维放到连续通道维，外部接口不变。
本轮保留 F32 展开版 opt=0/opt=2 两个编译候选，另加入时间批量化版本 `batch_time`：
先按顺序积分 v/omega/yaw，再批量计算 21 步三角函数及参考线投影，最后按顺序更新
参考段游标；输出接口不变。24 组 NumPy 图执行结果与展开版逐位一致。转换后主要算子
（binary/ternary/vector binary/reduce）从 3,625 个降至 2,047 个；这是图结构统计，
不是性能或板端落点的验收。

前刷/车身物理前 1.22 m、后 0.52 m、半宽 0.40 m，沿用 0.10 m 余量，轴距 0.65 m、
最小半径 1.35 m；速度、加速度、倒车过零、完整外廓、未知格和制动段约束均保留。

## 数值边界与验证口径

`check_graph.py` 用 NumPy 执行真正的 HBIR 图构建代码，分别核对两种内存布局，并与原
C++ 双精度预测比较。它检查计算式与形状，不能替代编译器降级或实际 BPU 测试。
新增曲线参考和大地图原点后，共 24 组、1,152 条预测。

第 18 组的一个随机样本暴露了原严格符号判断的边界：曲线制动后，双精度速度留下
约 3.747e-17、角速度留下 2.776e-17；单精度则分别约 1.006e-8、7.451e-9。
图内沿用上轮已验证的 `abs(v/omega)<1e-7` 零值规范，会比原严格双精度符号判断早一步
进入反向。相对未改 CPU 的轨迹差达到约 0.0357 m，超过原 0.02 m 数值阈值，故原始
对照仍记录失败。不能为了通过而放宽阈值或删除该样本。

为确定差异来源，另外提供 **仅用于诊断** 的双精度 oracle：只在预测步之间使用相同
零值规范。与它比较的 24 组检查通过，两个 HBIR 布局结果逐位相同。原始 oracle、实际
CPU 求解基线、最终所选控制的双精度碰撞复核均未改变；生产 `core.cpp` 未修改。
板端扩展检查同时报告原始误差、统一零值规范后的误差和运动学约束，不能把诊断对照
通过写成与原生产算法严格等价，也不能据此自动启用 BPU 控制。

## 复现命令

依赖与路径沿用 [分步实验说明](IGO_BPU_BATCH.md)，本机为 aarch64 Jetson，使用私有
x86 HBDK 4.11.11 编译。QEMU 编译完整展开图进展很慢，已保留日志并停止重复任务；
本轮改用工作区内私有 Box64 v0.4.4（commit 2f130fab1d6e1a4ee8a71dc60cfdfcc839ad192a），
子链接器继续使用 QEMU。没有安装系统解释器、binfmt 或修改 SDK。小代价图已由该环境
编译并在 J6M 通过 7 组数值检查，但不据此宣称完整融合图已经通过。
J6M 使用匹配的 OE 3.9.1 UCP 3.15.8，不替换已运行的库。

```bash
cd /home/slam/robot_j6m_ws_conbine
out=validation/igo_bpu_fused_new
python3 tools/igo_bpu/batch/build_bridge.py --output "$out/build"
python3 tools/igo_bpu/batch/check_graph.py \
  --library "$out/build/igo_original.so" --output "$out/graph_math_check.json"
# 上一命令如实返回原严格 oracle 的失败，另读 canonical_passed 诊断项。
python3 tools/igo_bpu/batch/deploy.py --output "$out" --phase cpu
python3 tools/igo_bpu/emulated_compile.py --engine box64 --graph batch_time --opt 0 --jobs 6 \
  --max-time-per-fc 1000 --timeout 7200 --output "$out/compiled_time"
python3 tools/igo_bpu/batch/deploy.py --output "$out" --phase bpu \
  --compiled compiled_time --extended-audit
python3 tools/igo_bpu/batch/profile_board.py "$out"
python3 tools/igo_bpu/batch/summarize.py "$out"
```

HBM 编译完成后才执行板端命令。不加 `--stepped` 才是本次 21 步单次调用。
测试过程无 ROS 发布、无目标/初值/速度/清扫服务调用，不操作底盘；原录包只读。

地平线将模型任务时长限制 `max_time_per_fc` 与编译优化级别分开定义；前者不是编译
超时。命令中的 7,200 秒是外部编译进程等待上限。参考
[HBDK API](https://doc.oe.horizon.auto/3.8.1/guide/api_reference/hbdk_api_reference.html)。
F32 运算主要使用 BPU 内的 VPU，不能以卷积引擎的峰值算力估计本图速度，参考
[OE 3.9.1 性能说明](https://doc.oe.horizon.auto/3.9.1/en/guide/tuning_guide/performance_tune/performance_tune.html)。

## 当前运行记录

本轮工作目录 `validation/igo_bpu_fused_20261107/`。`pipeline_state.json` 记录实际阶段；
`finish_when_ready.py` 仅等待本轮的三个候选编译结果，选择首个成功 HBM 后执行
`deploy.py --phase bpu --extended-audit`、`profile_board.py` 和 `summarize.py`。
该流程不连接 ROS、不启动或重启实际导航。`summary.json` 只有实际板端实验成功后才生成。
本轮状态已为 completed，所选模型为 compiled_time；这表示实验流程结束，不能把
`accuracy_passed=false` 写成数值验收通过，也不能替代剩余优化候选的结果。

## 如何判断编译完成，以及公开相似案例

本轮记录的编译阶段进度到 100% 后，仍生成代码信息和 HBO：100% 日志最后写入于
21:03:36，HBO 在 21:28:31 写出，HBM 在 21:28:42 写出，进程 21:28:49 正常返回。
因此不能按进度条或 CPU 占用确认完成；实际判据是目标 HBM 存在、编译/链接成功退出，
再由 J6M 的 model_info 加载核对输入输出，并以真实推理验证可执行性。
地平线 [HBDK API](https://doc.oe.horizon.auto/3.9.1/guide/api_reference/hbdk_api_reference.html)
明确区分 compile 到 HBO 与 link 到 HBM；
[板端评测说明](https://doc.oe.horizon.auto/3.9.1/guide/model_deployment/board_evaluation.html)
提供 model_info、infer、perf 的用法。

地平线社区有 [100% 后没生成 HBM、进程被杀的案例](https://developer.horizon.auto/forum/13254)：
发帖者使用 J6M/v3.2.0，后续自报扩大 swap 后解决；还有
[12 小时没有输出 HBM 的案例](https://developer.horizon.auto/forum/13596)，使用 J6M/OE3.8.1，
回帖中有人表示复现。它们说明类似现象存在，不能证明本次同样是内存或某个算子的故障。
本次 batch_time 已正常结束并通过实际加载，未依据这些帖子更改 swap、关闭 VPU 或修改 SDK。
