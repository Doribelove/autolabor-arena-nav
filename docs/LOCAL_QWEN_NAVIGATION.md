# 本地 Qwen 的导航指令分类

完整导航使用本机 Qwen3-VL-8B-Instruct 处理自然语言。当前只输入文字，模型不读取相机图像；
垃圾检测和二维定位仍由四路视觉、YOLO 和 BEV 模块完成。语音经过已有 Whisper 转成文字后，
使用同一条指令解析通道。

数据流：Qt 输入 → Qwen 分类和参数提取 → 固定 JSON 计划 → 工具及参数校验 →
现有 ROS 导航/覆盖/BEV 清扫接口 → 真实任务状态。模型不发布速度，也不生成 Python 或 shell 命令。
模型只做一次计划解析，结果说明直接使用 ROS 返回值，不再调用模型自由改写任务结果。

## 固定指令表

| 类别 | 可用工具 | 输入示例 |
|---|---|---|
| 状态查询 | `get_robot_status`、`get_navigation_status`、`list_saved_coverage_regions`、`get_coverage_status`、`get_visual_servo_status` | 现在导航状态怎么样；有哪些已保存的区域 |
| 相对导航 | `navigate_relative` | 向前走两米；后退五十厘米 |
| 地图导航 | `navigate_map_pose` | 前往地图坐标 3、-2 |
| 区域覆盖 | `start_coverage_cleaning` | 依次清扫 A 区和 B 区（须实际保存这些区域） |
| 垃圾定点清扫 | `start_spot_cleaning` | 清理周围识别到的垃圾 |
| 任务控制 | `cancel_navigation`、`pause_coverage`、`resume_coverage`、`skip_coverage_region`、`cancel_coverage`、`stop_spot_cleaning` | 暂停覆盖清扫；取消本次导航 |

例如“向前走两米，然后清扫周围垃圾”的模型输出为：

```json
{
  "steps": [
    {"tool": "navigate_relative", "arguments": {"forward_m": 2, "left_m": 0}, "description": "前方2米"},
    {"tool": "start_spot_cleaning", "arguments": {}, "description": "清扫垃圾"}
  ],
  "answer": "",
  "needs_clarification": false
}
```

`forward_m` 前正后负，`left_m` 左正右负；距离单位米。用户未指定朝向时省略
`yaw_deg` / `delta_yaw_deg`，不填默认 0。只有明确提供的坐标、距离，以及本次指令接收时
从定位记录的返回点可以作为目标。区域名或 UUID 来自当前地图的实际保存目录。

“往前一点”会返回 `steps: []` 和待补充距离；自动倾倒等没有接口的动作返回不支持。
整条连续指令有缺项时保留待补充语义，不先执行前半段。已有规则默认最多 8 个步骤。

## Qt 使用和启动

原完整导航入口会同时启动本地模型和 AI 节点，加载模型不阻塞雷达、导航或 Qt。
本次保持用户指定的底盘接口关闭模式：

```bash
cd /home/slam/robot_j6m_ws_conbine
bash scripts/conbine_live.sh start --no-chassis
```

在 Qt 的 **AI语音控制** 页，启用已有的“AI 语义解析”，输入文字，点击“解析导航指令”。
AI 控制授权关闭时显示分类后的步骤预览；启用已有 AI 控制授权后才会按顺序调用机器人接口。
`--no-chassis` 会话没有底盘接口，不能用它完成实车行驶。普通有底盘启动仍使用原来的
`bash scripts/conbine_live.sh start`，本次调试没有切换到该模式。

语音仍用现有“语音输入”及录音按钮；默认不打开麦克风。状态查询不需要运动授权。
AI 的取消操作沿用原有任务归属规则，只撤销当前 AI 会话拥有的任务；手动任务使用对应 Qt 页面控制。

本地模型日志在 `runtime/conbine_live/session-*/qwen.log`，ROS AI 日志为同目录的
`sweeper_ai.log`。模型随完整导航进程退出，不影响相机的原有管理方式。

```bash
curl -s http://127.0.0.1:18886/health
bash scripts/conbine_live.sh status
```

## 部署与构建

`config/qwen_local.json` 指向本机已有权重和 Python/CUDA 环境，
`src/sweeper_mcp/config/qwen_local.yaml` 配置模型接口、超时和既有 ASR 路径。
换机器时修改这两个文件；模型权重和 Python 环境不复制进 Git。

本机实际复用 Python 3.12、PyTorch 2.3.1、Transformers 4.57.6，CUDA FP16 推理，
使用原始 Qwen3-VL-8B 权重的文字通道。Qwen 在本机 GPU 上运行，不是 J6M BPU 模型。
服务只监听 `127.0.0.1:18886`，本地请求不携带原云端 API 密钥，不自动下载模型或切回云端。

构建独立 AI overlay（避免导入旧工作区的语义实现）：

```bash
cd /home/slam/robot_j6m_ws_conbine
export ROBOT_OPTIMIZED_SANDBOX=1
source scripts/setup_env.sh
export CMAKE_PREFIX_PATH="$PWD/devel:/home/slam/robot_j6m_ws_navigation_20260907/devel:$CMAKE_PREFIX_PATH"
catkin_make --build runtime/qwen_build --cmake-args \
  -DCATKIN_WHITELIST_PACKAGES=sweeper_mcp -DCATKIN_ENABLE_TESTING=ON \
  -DCATKIN_DEVEL_PREFIX="$PWD/runtime/qwen_devel" -DCMAKE_BUILD_TYPE=Release --make-args -j2
cmake --build runtime/auto_pose_build --target autolabor_operator_gui_node -j2
```

Qt 本次使用已有 `runtime/auto_pose_devel` 构建目录；新机器应先完成该项目 Qt 的常规构建，
并按当前完整导航配置选择对应 Qt 二进制。

## BEV 任务回执

`SWEEPER_VISUAL_BACKEND=bev` 将固定的 `start_spot_cleaning` 工具接到 `/bev_cleaner/start`，
停止工具接到 `/bev_cleaner/cancel`，状态来自 `/bev_cleaner/status`。
开始后保留后端真实 `round_id`，等待同一轮任务结束。`PARTIAL`、`FAILED` 和取消不当成成功；
只有 `COMPLETE` 才继续下一步骤。这里的 COMPLETE 是前刷参考轨迹经过目标的结果，
后端的 `pickup_verified` 和 `completion_meaning` 原样保留。

普通导航沿用现有 action 请求/回执接口，覆盖清扫沿用 `/coverage/start_batch`，未增加新的速度通道。

## 可复现验证

真实模型解析测试只使用内存模拟工具，没有 ROS 运动调用：

```bash
mkdir -p validation/qwen_navigation_check
python3 scripts/verify_qwen_semantics.py \
  --output validation/qwen_navigation_check/real_model_cases.json
```

在本地服务运行时验证顺序任务、厘米换算、地图点、区域顺序、状态查询、暂停、信息不足和不支持动作。
报告保存每次模型原始输出、通过校验的计划、耗时和 token 数。接口测试和实际 Qt/ROS 解析预览证据
保存在 `validation/qwen_navigation_20261107/`。该验证不代替实车运动实验。

2026-11-07 本机实测：8 条真实 Qwen 指令全部得到预期分类及参数，包含两步连续任务、
厘米换算、地图点、双区域顺序、查询、暂停，以及两类待补充/不支持输入；
耗时 9.12～16.37 秒，平均 12.07 秒。真实模型配合模拟后端的“先导航、后视觉清扫”
顺序执行成功。现有流程回归 126 项通过；新增接口测试 5 项通过，后续含原授权流程的
57 项针对性检查通过（包含重复覆盖的测试项，不累加为总数）。

完整导航中的两次实际 Qt/ROS 请求也通过：查询导航状态成功；连续移动和清扫指令
返回 PREVIEW，两次总耗时约 14.45、14.56 秒。该会话语义解析开启、AI 控制关闭，
底盘接口关闭，未发布新的 move_base 目标。当前未检测到可用物理麦克风，已验证的是文字输入。
