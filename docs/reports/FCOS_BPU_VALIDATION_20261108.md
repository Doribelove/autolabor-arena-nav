# 六类 FCOS 的 J6M BPU 基线验证

2026-11-08，实际跑通ARM开发主机上的ONNX PTQ、nash-m编译和J6M常驻推理。
本轮使用v1第17轮六类权重，目的是验证部署链路；训练精度仍在继续优化。
生产配置没有切换，导航、Qt、相机保持关闭。

## 实际模型与运行环境

- HBM：`runtime/fcos_goal_20261108/compile_bc_box64/build/fcos_selftest6.hbm`
- 大小：14175760字节；SHA-256：
  `1823d6d0d82079c982769c7493c23734d35e085a36191e6c86c644dfa5790502`
- 浮点来源：`runtime/fcos_selftest_20261107/export_final/checkpoint.pt`，
  SHA `5b9a990e6bb3f02c2f94df672ee2eda917237e43b60a7b89eb65237607bf5b0a`。
- 模型名称`fcos_selftest6`，nash-m；2个U8 NV12输入，15个F32输出，分类通道6。
  实际编译图只有1个Bpu节点，编码器、FPN、检测头在此图内；输入准备、解码在CPU。
- 板端DNN `3.15.8_(4.11.11 HBRT)`；编译器4.11.11、HMCT2.8.4、tc-ui3.5.16。
  私有Box64环境运行PTQ，未声称使用原生x86 Docker或Horizon插件QAT。
- 类别顺序：烟头、纸屑、落叶、碎石、瓶子、行人；清扫白名单不包含行人。

## 166张固定验证图上的实测

浮点ONNX与BPU使用相同NV12像素，按各来源已知类别评估。最终测试集未打开。

| 类别 | 浮点 AP50 | BPU AP50 | BPU变化（百分点） |
|---|---:|---:|---:|
| 烟头 | 14.68% | 13.84% | -0.85 |
| 纸屑 | 37.89% | 33.89% | -4.00 |
| 落叶 | 99.15% | 100.00% | +0.85 |
| 碎石 | 100.00% | 94.89% | -5.11 |
| 瓶子 | 62.13% | 59.15% | -2.98 |
| 行人 | 99.81% | 99.69% | -0.12 |

| 板端阶段 | 中位数 | P95 |
|---|---:|---:|
| BPU任务提交/等待 | 12.83ms | 13.13ms |
| 输入拷贝 | 0.21ms | 0.23ms |
| 输出拷贝 | 0.72ms | 0.76ms |
| CPU解码 | 5.93ms | 9.62ms |
| 保存输入的推理及解码 | 20.22ms | 23.92ms |

模型任务延迟达成本轮15ms目标。纸屑、碎石、瓶子的量化损失超过2个百分点，精度目标
尚未达到。这里的时间不含相机采集、TF、地图发布；没有据此宣称端到端300ms达标。
另用保存的四路JPEG通过实际导航视觉协议，单组主机往返153.49ms；行人清扫排除通过。
这不是持续相机帧率或实车定位精度验收。

原始证据：`six_bpu_validation/comparison.json`、`bpu_results.json`、`job.json`；
`navigation_six_interface/interface.json`；编译图`compile_bc_box64/model_info.json`。
以上相对目录均在`runtime/fcos_goal_20261108/`。

## 转换与复现

QEMU先生成并验证优化图。Box64使用SDK支持的`skip_optimizer`重用已完成的优化，
保留全部校准、量化及编译步骤。24个2倍Resize改用等价scales形式，三个输入45输出
最大差0，实际batch2执行也通过，避免校准改batch时的尺寸错误。
首次20分钟试跑执行上限偏短，编译未落盘时退出124；完整量化BC保留。
随后直接从BC继续编译，499.76秒正常退出0，HBM及性能报告生成。
图变换来源链在`ptq_box64_resume/float_lineage.json`，续编译来源在
`compile_bc_box64/resume.json`。所有原失败日志保留。

```bash
cd /home/slam/robot_j6m_ws_conbine
# 已有量化BC可直接重编译，输出目录必须尚不存在：
python3 tools/fcos_selftest/recompile_bc.py \
  --source-job runtime/fcos_goal_20261108/compile_bc_box64 \
  --bc runtime/fcos_goal_20261108/ptq_box64_resume/build/fcos_selftest6_quantized_model.bc \
  --output runtime/fcos_recompile_new --opt-level O0
# 独立调用候选接口，使用新输出目录；不启动相机/ROS：
python3 tools/fcos_selftest/verify_navigation_fcos_interface.py \
  --profile runtime/fcos_goal_20261108/six_candidate/candidate_profile.json \
  --output runtime/six_interface_new
# 浮点/BPU验证同样使用新目录；依赖已有私有原生推理环境：
env PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/evaluate_bpu_saved.py \
  --profile runtime/fcos_goal_20261108/six_candidate/candidate_profile.json \
  --data runtime/fcos_goal_20261108/data_v5b_real_stratified --split val \
  --float-onnx runtime/fcos_goal_20261108/resize_scales2/fcos_selftest6.onnx \
  --output runtime/six_validation_new
```

## 检测头16位对照：本轮不采用

`ptq_head16`保持同一浮点图、32张校准图和O0配置，仅把检测头135个Conv/ReLU节点
设为16位激活（Conv权重默认仍8位）。实际编译1237.50秒退出0，HBM SHA为
`5ce95fc4a5230e99962d5d782a00cb2e29e36a2071e44f15e37b88a27b8d8bc9`，图仍为1个Bpu节点。
166张相同NV12输入对照已完成，见`six_head16_stream_validation/comparison.json`。

| 指标 | 原INT8 | 检测头16位 |
|---|---:|---:|
| BPU任务P95 | 13.13ms | 20.78ms |
| 烟头AP50损失 | 0.85个百分点 | 1.48个百分点 |
| 纸屑AP50损失 | 4.00个百分点 | 4.91个百分点 |
| 碎石AP50损失 | 5.11个百分点 | 5.12个百分点 |
| 瓶子AP50损失 | 2.98个百分点 | 3.08个百分点 |

这组配置既未改善重点精度，也未满足15ms目标，因此保留证据、不选作部署版本。
下一组`ptq_search8`保持INT8、同一权重/校准图/编译配置，搜索max百分位与KL校准参数。
采用的配置方式见[OE3.9.1官方quant_config说明](https://doc.oe.horizon.auto/3.9.1/guide/tools_guide/quantize_tools/hb_compile/quant_config.html)。
`compile_int8_o2`另从原INT8量化BC测试O2优化，隔离校准精度与编译性能的影响。
两者仍需各自实际编译与板端验证，不能按配置预测达标。

## 四路连续处理与评测存储修复

原INT8候选通过32组保存的室外四视图，共128路图像，预热3组后逐组测量：
主机整组调用中位158.40ms、P95 165.95ms，连续处理6.28组/秒；内部网络往返
P95 146.46ms，BPU任务P95 13.31ms。整组调用计入主机JPEG编码、网络传输和板端处理，
不含相机采集、TF、地图发布。记录组本身也未实现曝光同步。
证据为`six_saved_throughput/benchmark.json`，此结果仅支持保存图像协议的吞吐量结论。

首次16位评测上传时，板端/map分区已满，200MB输入只上传了78.4MB；失败报告保留在
`six_head16_validation/failure.json`。核对完整/部分输入均与本机源字节一致后，只删除
本次工具产生的两个临时NV12输入，释放约278MB，见`board_scratch_cleanup_0424.json`。
原图、模型、主机NV12及评测结果全部保留。新评测通过SSH标准输入逐帧传送NV12，
在板端逐帧校验SHA；不再把整套输入落在板上。BPU计时不包含等待网络输入。

`--reuse-reference`可复用已完成的相同浮点结果：先核对模型、权重、数据清单、标注、
原图及逐帧NV12的身份，再复算原浮点指标，随后对新HBM实际执行全部166张图。
不会跨权重/数据版本复用浮点结果。示例：

```bash
env PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/evaluate_bpu_saved.py \
  --profile runtime/fcos_goal_20261108/six_head16_candidate/candidate_profile.json \
  --data runtime/fcos_goal_20261108/data_v5b_real_stratified --split val \
  --float-onnx runtime/fcos_goal_20261108/resize_scales2/fcos_selftest6.onnx \
  --reuse-reference runtime/fcos_goal_20261108/six_bpu_validation \
  --output runtime/six_head16_validation_new
env PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/benchmark_fcos_saved.py \
  --profile runtime/fcos_goal_20261108/six_candidate/candidate_profile.json \
  --output runtime/six_saved_throughput_new
```

现有服务器把所有场景点保留在`scene_ground_objects`，仅清扫白名单送入`ground_objects`；
`bev_cleaner_node.py`只消费后者。因此person可以显示，但不作为该六类接口的清扫目标。
这里核查的是软件数据流，尚未进行六类实车清扫实验。

## INT8校准搜索结果与CPU解码优化

`ptq_search8`已实际完成，1871.00秒退出0，HBM SHA
`d4480408ed858fe2d46b281b27eb01c69a999ef7d636f0163170082707e5f795`，仍为1个Bpu节点。
工具根据校准图模型输出余弦相似度，选择了max-percentile=.99995/per-channel，
而非KL或原最大值方案。最差骨干投影层余弦相似度从.699829提升到.834377。
但166张相同验证图的目标精度结果如下，重点两类仍不选用此配置：

| 类别 | 原INT8损失 | 搜索INT8损失 |
|---|---:|---:|
| 烟头 | 0.85个百分点 | 2.79个百分点 |
| 纸屑 | 4.00个百分点 | 6.87个百分点 |
| 落叶 | -0.85个百分点 | 3.36个百分点 |
| 碎石 | 5.11个百分点 | 0.00个百分点 |
| 瓶子 | 2.98个百分点 | 1.79个百分点 |
| 行人 | 0.12个百分点 | 0.12个百分点 |

搜索INT8的实际任务P95为13.21ms。精度/输入/板端元数据证据在
`six_search8_validation/comparison.json`；三组浮点/原INT8/头16位结果另用
pycocotools COCOeval复核，基线AP50一致，见`coco_*_validation.json`。
没有找到重点两类同时P≥.85/R≥.75的验证阈值，最终测试仍未打开。

`ptq_sensitive16`只选择原报告中余弦<.8的4个骨干pointwise project Conv
（block5/8/10/12），请求输入/权重/输出16位，其余继续原max/per-channel/O0。
已编译完成，1189.02秒退出0，HBM SHA
`e12180d9a8578f7e79c05ae59acbc4df6201350d6beb298a2a2e1dda18891305`，实际仍1个Bpu节点，
2路U8 NV12输入、15路F32输出，无CPU节点。相同166张验证图的实际AP50损失为：
烟1.75、纸4.08、叶-0.007、石7.87、瓶3.25、人-0.001个百分点；任务P95为16.16ms。
重点纸屑没有改善且超过15ms目标，本轮不采用。节点选择、原CSV哈希与实测分别在
`precision_recipe.json`及`six_sensitive16_validation/comparison.json`。

该作业日志出现`Model generation exception.`，核查SDK的`compute_cosine_similarity`
发现其可选逐层BC余弦诊断要求固定名`fcos_selftest6_optimized_float_model.onnx`；本流程
外部图已独立验证、跳过优化器，未生成该固定名文件，因此诊断提前返回。BC与实际HBM
已生成，编译退出0，实际J6M全166图对照另行完成。没有修改SDK或隐藏原日志，也没有将
该逐层诊断记为通过；条件与源文件校验记录在`ptq_sensitive16/diagnostic_note.json`。

CPU解码把每层全部位置排序改为局部分区后稳定排序，边界等分时仍保留原像素索引顺序。
120种随机/大量等分/全等/倒序以及K边界比较与完整稳定排序一致；6组实际HEAL解码
参考比较最大差.0000305176。随后在J6M对原INT8的166张实际输出交替运行旧/新解码，
每张结果严格相等，AP50亦完全一致。原/新CPU纯解码中位5.73→4.48ms、P95
9.23→7.80ms，见`decoder_optimization/board_comparison/comparison.json`。
交替对照不记录合成流水线延迟；普通单路径评测继续记录真实推理至解码时间。
未改变类别、置信度、NMS、坐标恢复或导航控制逻辑。

## 归一化位置与校准数据实验

`ptq_hardware_preprocess`保持v1权重，把图最前端的`(rawYUV-128)/128`改由编译器
mean/scale执行；新浮点ONNX输入为normalized YUV444，HBM输入仍为原始NV12。
新图`a0fd7e18040f62a0afac268133ee4868ba608247aef62f5fdaf4a47c67b470f7`
在3份实际校准输入、45个输出上满足`new(normalize(raw))==old(raw)`，最大绝对差0。
两图输入值域不同，不能用相同输入数值宣称无条件等价，也不能再对HBM的NV12重复归一化。

编译实际1063.76秒退出0；HBM SHA
`98eb90487e68389a5b5a52a0b4b75e9eabcd7157d2a8e7aa24f90673a8c9218c`，14123280字节。
实际nash-m、1 Bpu节点，2路U8 ImageY/ImageUv输入及15路F32输出，无CPU网络节点。
使用新图独立重跑166张浮点参考及板端推理，未跨不同图SHA复用旧参考。

| 类别 | 原INT8 AP50损失（百分点） | 编译器归一化损失（百分点） |
|---|---:|---:|
| 烟头 | 0.85 | 2.13 |
| 纸屑 | 4.00 | 2.27 |
| 落叶 | -0.85 | -0.85 |
| 碎石 | 5.11 | 0.10 |
| 瓶子 | 2.98 | 4.11 |
| 行人 | 0.12 | 0.62 |

任务中位12.04/P95 12.36ms，输入后推理及解码P95 21.81ms。纸屑、碎石改善，烟头、
瓶子退化；仍不符合全部类别≤2个百分点目标，不替换生产配置。证据为
`six_hardware_preprocess_validation/comparison.json`及`ptq_hardware_preprocess/export/verification.json`。
首次生成的input_source键保留了旧输入名，匹配SDK对NV12缺省设pyramid，实际编译输入
语义已核对；当前作业配置未修改，后续生成器已显式跟随新名，详见`input_source_note.json`。

`ptq_balanced128`保持该归一化图、权重、max/per-channel/O0，仅更换校准输入：
96张训练正例（含20张已审查SWiM3纸屑）、16张已审查SALSA反例、原16张室外四路图。
六类各至少12张含正目标的图；没有读评估图生成校准输入，也没有捏造实车标签。
配方与逐输入SHA位于`calibration_recipe.json`。该实验已完成，实测结果见下方128图校准小节。

## 四路CPU预处理并行对照

保存四视图协议的CPU JPEG解码、缩放和NV12转换，原先逐相机执行，单图约11～14ms。
新增部署参数`preprocess_workers`，默认1；私有候选设4时，由CPU线程同时准备四路，
主线程按原请求顺序使用同一个BPU会话推理、拷贝和解码。线程不访问BPU会话或输出缓冲。
所有原JPEG尺寸/哈希检查、类别/NMS/置信度/坐标恢复保持；`prepared_wait_ms`记录预处理
结束至BPU开始的等待，`image_pipeline_ms`包含此等待，不能把各相机耗时相加当整组延迟。

在同一归一化HBM、同32组保存图片上比较1/4线程，每个类别、框、置信度完全相同：

| 指标 | 1线程 | 4线程 |
|---|---:|---:|
| 四路组吞吐 | 6.50组/秒 | 7.93组/秒 |
| 主机整组调用中位 | 153.85ms | 125.72ms |
| 主机整组调用P95 | 166.60ms | 142.32ms |

吞吐提高22.1%，任务P95仍约12.35ms。实际检测框随两次benchmark保存，逐组输入SHA及
输出严格比较记录为`pipeline_preprocess4/comparison.json`，对应
`pipeline_preprocess1_reference`和`pipeline_preprocess4_benchmark`。
`pipeline_preprocess4/candidate_profile.json`是显式4线程私有配置，现有生产配置保持1线程。
后续候选可在`stage_fcos_candidate.py`使用`--preprocess-workers 4`，无该参数时仍为1。
测试没有启动相机、导航、TF或ROS；这仍是保存输入的吞吐，不是采集到地图点的延迟验收。

```bash
/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/benchmark_fcos_saved.py \
  --profile runtime/fcos_goal_20261108/pipeline_preprocess4/candidate_profile.json \
  --output runtime/fcos_preprocess4_reproduced
```

## 128图校准实测与偏置校正对照

`ptq_balanced128`已2304.42秒退出0；HBM SHA
`52285d8af8917a3271dbc2b1198dc596f71a6bc9f15d1c78172e5c17aa37959e`，14123536字节，
实际nash-m/1Bpu/2U8 NV12/15F32。候选在板端私有`fcos-six-A6mn2MZF`；
复用严格同身份的166图浮点/NV12参考，实测任务P95 12.32ms。
AP50损失烟1.17、纸3.22、叶-0.85、石5.47、瓶2.95、人0.37个百分点；
仍未满足全部≤2个百分点目标，没有切换生产。增加校准图没有稳定改善全部类别。
证据`six_balanced128_validation/comparison.json`及`ptq_balanced128/model_info.json`。

`ptq_bias8_norm32`最初用于比较工具链偏置校正：保留归一化基线32份校准张量及原顺序、
原浮点权重、max/per-channel/O0，仅通过匹配版HMCT的legacy `bias_sample=8`、
`bias_metric=mse`开启`model_config.weight.bias_correction`。实际日志已确认该有效配置。
首8份输入为室外落叶记录四视角各2份，不是新测试数据。HMCT会调整量化模型Conv偏置，
不是QAT；它基于校准相似度决定是否保留修正，不能代替检测精度验证。
新目录`precision_recipe.json`保存原图/张量SHA、SDK实际配置解析和校正源码SHA。
07:10已按下节说明主动替换为`ptq_bias8_prefix`，原作业退出143、日志与部分文件保留。
待新作业真正编译退出0、检查节点/绑定后，继续同166图板端对照；目前没有校正精度或延迟结果。

原`compile_int8_o2`在7200.00秒达到限制、实际returncode124，进程已退出且无HBM，
不作为SDK正确性失败或成功的性能结果。`timeout_note.json`记录原报告哈希。
`compile_normalized_o1`仍在正常编译，使用原归一化量化BC、不重新校准，超时设置28800秒。
新重编译入口支持`--timeout`，不重复启动仍活跃的编译进程。

```bash
python3 tools/fcos_selftest/prepare_bias_correction.py \
  --source-job runtime/fcos_goal_20261108/ptq_hardware_preprocess \
  --samples 8 --output runtime/bias8_reproduced
python3 tools/fcos_selftest/oe391_run.py --engine box64 --preload-mode minimal \
  --timeout 172800 --cwd runtime/bias8_reproduced --report runtime/bias8_reproduced/process.json -- \
  /home/slam/robot_j6m_ws_conbine/tools/fcos_selftest/compile_optimized.py \
  --config /home/slam/robot_j6m_ws_conbine/runtime/bias8_reproduced/compile.yaml \
  --verification /home/slam/robot_j6m_ws_conbine/runtime/fcos_goal_20261108/ptq_hardware_preprocess/export/verification.json
```

### 编译完成后的固定验证续接

`validate_compiled_candidate.py`可等待已核实的现有编译进程完成，再依次执行上述HBM
元数据检查、私有目录上传和166图固定val对照。实际启动了masked32、normalized O1、
bias8三个续接作业；只有编译报告退出0
才进行后续步骤。工具不会重启编译器，不切换生产模型，也不访问最终test。
本任务的板端评测按主机离线锁串行，避免多个实验争用BPU；导航没有依赖该锁。

示例使用一个尚未完成的编译器runner PID，输出目录须不存在：

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/validate_compiled_candidate.py \
  --compile-job runtime/fcos_goal_20261108/ptq_masked32_cv410 --compiler-pid 1654160 \
  --export runtime/fcos_goal_20261108/ptq_hardware_preprocess/export \
  --reference runtime/fcos_goal_20261108/six_hardware_preprocess_validation \
  --data runtime/fcos_goal_20261108/data_v5b_real_stratified \
  --candidate runtime/masked32_candidate_reproduced --validation runtime/masked32_val_reproduced \
  --output runtime/masked32_postcompile_reproduced
```

PID仅属于当时实际作业，重新编译应使用其真实PID；若`process.json`已存在则直接读取
真实完成状态，不再依赖旧PID。复用参考时仍逐项核对模型/权重/数据身份和每帧NV12哈希。
续接只是完成私有验证流程，不代表整个识别与实车定位目标已经验收。

首次masked32续接使用原始702图训练数据目录，参考来自v5b版本，两者val JSON虽相同，
manifest身份不同，严格校验在板端推理前拒绝。没有修改或绕过校验，改用参考的准确
`data_v5b_real_stratified`目录后完成相同输入评测。失败日志及空输出目录保留，
`masked32_postcompile/recovery.json`记录修正与成功结果。续接脚本现要求显式`--data`，
启动时即核对参考版本；O1和bias8等待脚本也已更换为正确参数，原等待脚本已退出，
编译器本身保持运行。当前等待状态在`normalized_o1_postcompile_v2/controller.json`
和`bias8_postcompile_v2/controller.json`。

## 偏置校正的主机执行优化（07:16更新）

原HMCT校正把274个Conv输出全部暴露，每更新一个Conv偏置时重新创建会话，并对8份输入
运行整图。前4个节点每个约243～248秒，估算完整过程约18小时，超过原12小时作业限制。
这属于x86工具链模拟执行开销，不是J6M模型推理延迟，也没有据此宣称HBM精度改进。

首先测试[ORT只执行所取输出依赖路径的选项](https://onnxruntime.ai/docs/api/python/api_summary.html#onnxruntime.RunOptions.only_execute_path_to_fetches)：
实际安装的ORT 1.19.0支持该选项；4个代表Conv输出逐值相同，但耗时约不变（速度比
1.004、1.005、0.992、1.067），没有采用。证据`bias_executor_study/comparison.json`。

新的`bias_prefix_executor.py`只对本次PTQ进程的bias_correction模块替换执行器：按输出
反向依赖裁去无关节点，保留原节点顺序、参数、属性和祖先Conv的外露输出边界；浮点全输出
参考及其他PTQ阶段仍使用原执行器。SDK磁盘源码、HMCT偏置更新公式、节点遍历、接受准则、
最终模型相似度选择均不改。

实际校准ONNX上比较第0/90/182/273个Conv：4个输出逐值相同，最大绝对差0。第0个节点
单样本推理34.50→0.22秒；第90个32.01→22.65秒；第182个31.63→29.08秒；第273个
33.10→31.93秒。这是代表层的主机计时，不能外推成完整校正的实测总提速。
另用前3个Conv、2份真实校准输入实际执行原HMCT顺序校正：3项偏置发生非零改变，两种执行器
产生的全部模型参数严格相同。没有把这些检查称为274节点、8输入全过程穷举等价验证。
证据`bias_executor_study/prefix/comparison.json`和`correction/comparison.json`。

通过检查后，原worker仅按已核实PID/配置发送TERM；原作业实际1830.20秒退出143，
`ptq_bias8_norm32/replacement_reason.json`保存替换理由与证据哈希。新的
`ptq_bias8_prefix`保留同图、权重、32份输入/顺序、bias8、max/per-channel/O0，
作业限制172800秒；已进入实际校准，原始日志及源码快照保存。未并行保留两套偏置作业。
`compile_bias_prefix.py`在本次进程内绑定执行器，实际验证范围写入`executor_override.json`。

07:44后续：该进程在20/274节点后出现`corrupted size vs. prev_size`，实际
1846.53秒退出134，无HBM。worker和原等待续接均已退出，日志及`failure_note.json`
保留；数值对照通过不代表长时间执行稳定。尚未确定问题源于SDK、ORT还是模拟器的
具体哪一层，不能归因为板端BPU故障，也不是观察超时。

新`bias_isolated_executor.py`每个量化Conv使用一个全新Box64 Python/ORT进程；
保留相同依赖前缀、数据、原SDK会话设置及输出，参考浮点仍用原执行器。每层临时图和
结果在本作业独有的临时目录读写，返回数组后清理，保留逐层退出码/耗时/日志；
不改SDK偏置公式、相似度选择或生产运行。进程隔离增加启动和I/O开销，是稳定性实验。

实际前3个Conv、2张输入顺序校正再次对照，3项偏置非零改变、全部参数严格相同，
原执行13.04秒、隔离67.11秒，见`bias_executor_study/isolated_correction/comparison.json`。
该有限测试没有证明完整274层的稳定性或BPU精度。
`ptq_bias8_isolated`已按同32输入、bias8、max/per-channel/O0、172800秒限制启动；
源码快照及`executor_override.json`保存真实验证范围。新续接为
`bias8_isolated_postcompile/controller.json`，使用与参考完全相同的v5b数据目录。
旧`bias8_postcompile_v2`因前置134退出而failed，不再运行；O1续接保持等待。

## 后视遮罩与校准预处理一致性（07:16更新）

实际导航在FCOS前调用现有后视车体像素遮罩，而原32图校准采用未遮罩图。
已查看原先选定的4张室外后视图，方向正立、现有多边形覆盖下方可见的蘑菇头外壳；
未重画遮罩，也未把视觉审查作为垃圾类别或米制位置真值。

还发现系统Python使用OpenCV 5.0.0，原训练/校准环境及J6M worker实际均为4.10.0。
同一张原始图在5.0.0重建输入时有111329个张量元素相差1个YUV整数级（归一化后1/128）；
首次准备在原张量身份检查处退出，没有编译。失败目录`ptq_masked32/failure.json`保留。
改用原venv后，32张未遮罩输入全部逐值重建一致，再只给4张后视图应用原遮罩；
其余28张输入字节保持相同，每张后视图改变27248个BGR像素。

新`ptq_masked32_cv410`保持同图、权重、32份输入顺序、max/per-channel/O0，
仅更改这4份校准张量。`calibration_recipe.json`逐图保存前后SHA及
重建检查；`bias_executor_study/calibration_rear_mask_review.jpg`保存对照图。
已实际1253.58秒退出0，HBM为14123280字节，SHA
`bfdf8f59865b036e5ed463b57259ad34f38e10d8b325e8f15578ffb80f3fb028`，
实读nash-m/1Bpu/2U8 NV12/15F32，无CPU网络节点。私有板端目录
`/map/conbine_navigation/fcos-six-TR7DvGRc`，DNN3.15.8_(4.11.11 HBRT)。
同166张、严格同图/权重/数据/NV12参考实测任务中位12.032/P95 12.329ms，
输入后推理及解码P95 22.070ms；AP50损失烟2.098、纸2.265、叶-0.848、石0.103、
瓶3.888、人0.620个百分点。与未遮罩32图校准接近，仍未满足全类≤2个百分点，
不替换生产模型。实际549个量化信息节点中只有2项阈值记录变化，见
`threshold_comparison.json`；不能仅以预处理一致性推断精度提升。
完整结果`six_masked32_validation/comparison.json`，预处理环境版本已随新报告保存。
新worker元数据和离线评测报告增加实际预处理库版本字段，像素处理逻辑不变。

```bash
/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/prepare_masked_calibration.py \
  --source-job runtime/fcos_goal_20261108/ptq_hardware_preprocess \
  --masks config/bev_detection_masks.json --output runtime/masked32_reproduced
python3 tools/fcos_selftest/oe391_run.py --engine box64 --preload-mode minimal \
  --timeout 28800 --cwd runtime/masked32_reproduced --report runtime/masked32_reproduced/process.json -- \
  /home/slam/robot_j6m_ws_conbine/tools/fcos_selftest/compile_optimized.py \
  --config /home/slam/robot_j6m_ws_conbine/runtime/masked32_reproduced/compile.yaml \
  --verification /home/slam/robot_j6m_ws_conbine/runtime/fcos_goal_20261108/ptq_hardware_preprocess/export/verification.json
```


## 归一化模型O1已完成上板（08:53更新）

同一份已校准BC仅改变编译优化级别为O1，实际8195.55秒退出0。
新HBM为13779048字节，SHA-256
`c417ac0a5b4d38307610b6bdb65a15c81f6d796303e7528eedb86cd95b8b52c7`。
实读nash-m、一个Bpu网络、两个U8 NV12输入、15个F32输出，无CPU网络节点。
私有目录`/map/conbine_navigation/fcos-six-KEo8QPEI`，运行库3.15.8_(4.11.11 HBRT)。

| 同一166张固定验证输入 | 归一化O0 | 归一化O1 |
|---|---:|---:|
| BPU模型任务P95 | 12.357ms | 4.820ms |
| 解码后的类别/框/分数/顺序 | 参考 | 166张全部严格相同 |

这不表示中间原始特征张量已逐位核对。烟/纸/瓶AP50量化损失仍为
2.130/2.267/4.114个百分点，因此只保留为私有候选，尚未替换导航模型。
证据`six_normalized_o1_validation/comparison.json`、`o0_decoded_comparison.json`及
`normalized_o1_postcompile_v2/controller.json`。

重新使用同版本OpenCV4.10.0、NumPy1.26.4、4个CPU预处理线程、相同执行库和保存图，
对O0/O1各测32组四视图、预热3组。128张源JPEG SHA及逐组检测结果全部相同。

| 保存四视图完整请求 | O0控制组 | O1 |
|---|---:|---:|
| 持续组数/秒 | 8.221 | 10.983 |
| 主机调用中位 | 121.688ms | 90.610ms |
| 主机调用P95 | 129.788ms | 97.591ms |

吞吐提高33.60%。计时包含主机JPEG编码、SSH及板端预处理/推理/解码；输入为已保存快照，
四路不具备曝光同步证明，也不含实时采集、ROS、TF或地图点发布。
先前7.93Hz记录保留；本次配对控制的两组实际库版本已核对，采用本次结果比较O1收益。
`o1_pipeline_benchmark/comparison.json`保存逐组输入身份、结果比较及两份原始报告SHA。

```bash
# 复用量化BC，只重新编译；输出必须使用新目录。
python3 tools/fcos_selftest/recompile_bc.py \
  --source-job runtime/fcos_goal_20261108/ptq_hardware_preprocess \
  --bc runtime/fcos_goal_20261108/ptq_hardware_preprocess/build/fcos_selftest6_quantized_model.bc \
  --opt-level O1 --timeout 28800 --output runtime/fcos_normalized_o1_new
# 已有私有板端模型的保存四视图协议验证，不启动相机或导航。
/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/benchmark_fcos_saved.py \
  --profile runtime/fcos_goal_20261108/six_normalized_o1_candidate/candidate_profile.json \
  --output runtime/fcos_o1_benchmark_new
python3 tools/fcos_selftest/compare_saved_benchmarks.py \
  --baseline runtime/fcos_goal_20261108/o1_pipeline_o0_control/benchmark.json \
  --candidate runtime/fcos_goal_20261108/o1_pipeline_benchmark/benchmark.json \
  --output runtime/fcos_o1_comparison_new.json
```

偏置隔离作业仍在进行；已超过旧prefix作业发生134退出的第20个节点，
这只说明当前进程继续推进，完整274节点、HBM和板端精度仍需等待真实结果。
