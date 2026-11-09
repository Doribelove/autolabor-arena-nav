# 本批实物的六类FCOS定向训练

## 当前采用版本：2026-11-09

用户确认“效果足够了,足够好了”，已停止后续训练、896分辨率尝试和指标优化。
正式采用第2轮1280六类模型，单个nash-m HBM已部署到J6M持久目录，
`config/selftest_fcos.json`已更新；原配置备份为
`runtime/fcos_goal_20261108/vehicle_user_accepted_deployment_v2/selftest_fcos.before.json`。

用户随后要求只在前视摄像头识别。`config/bev_detector.json`现在为：

```json
{"backend": "fcos_selftest_bpu", "detection_cameras": ["front"]}
```

前视ZED左目RGB送入BPU，五类垃圾的地面点沿用现有BEV/清扫接口。
行人属于第6类，不进入清扫候选。左、右、后三路ISX仍采集、拼接BEV并显示于Qt，
不上传给识别worker，不产生这些相机的识别框或清扫目标。
观测时间取实际参与识别的前视来源；不再被另外三路的缓存时间拖早。
完整导航自动调用`bev_perception.sh`并读取该配置，下次正常启动生效，本次保持所有实车程序关闭。

当前HBM SHA-256：`fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a`，
20,775,656字节，一个BPU子网；输入NV12 1280，15路F32输出。
板端位置：`/userdata/conbine_navigation/models/fcos_vehicle/<SHA-256>/model.hbm`。
主机模型和配置集合：`runtime/fcos_goal_20261108/selected_vehicle_best/manifest.json`。

| 本批104张验证图 | 原始NV12 BPU AP50 | 实际JPEG94协议 AP50 |
| --- | ---: | ---: |
| 烟头 | 100.00% | 100.00% |
| 纸屑 | 99.31% | 99.31% |
| 落叶 | 79.40% | 79.20% |
| 碎石 | 97.84% | 97.72% |
| 水瓶 | 80.68% | 84.09% |

原始NV12五类均值91.45%。行人在本批无GT，单独原公开JPEG验证AP50为99.71%。
各类运行阈值按实际JPEG协议验证选择，保存在profile中。上述为留出拍摄组的已知实物AP50。
11:08用户反馈雨伞被预测为碎石（约47%~52%），现场将碎石阈值从31.588%提高至60%，
正常重载识别服务并保留其他阈值；该人工调整记入`runtime_threshold_adjustments`，原验证操作点仍保留为历史。
原公开域、量化损失、速度和原目标差距仍保存在原报告；用户接受当前版本不表示旧数值目标全部达到。
最终test未使用，独立实车米制精度及采集至地图发布延迟尚未测量。

实际32组保存室外画面验证只向BPU发送前视：排除前三组预热后，推理调用约15.85次/秒，
调用P95约67.69ms，BPU任务P95约26.99ms。包含JPEG编码、SSH及后处理，
不包含实时采集、BEV编码、ROS/TF/地图发布；线上服务仍保留原刷新周期。
前视地面投影、行人非垃圾及四路Qt预览报文结构均通过，未打开相机或进行实车运动。
证据：`validation/fcos_focus_20261108/front_only_20261109/verification.json`。

此前完整四路部署检查发现密集检测返回超过旧32KiB JSON报文上限，
已将`tensor_wire.MAX_HEADER`调到128KiB，保留原每图100框上限。
修复后原166张及本批104张实际JPEG验证、32组四路协议均通过。
这些四路结果属于部署验证历史；当前生产输入只有前视。

查看当前选择：

```bash
cat config/bev_detector.json
cat config/selftest_fcos.json
cat validation/fcos_focus_20261108/front_only_20261109/verification.json
# 用户准备测试时才运行；不会自动开始清扫。
bash scripts/conbine_live.sh start
```

下文保留训练和部署过程，等待/未部署/继续优化描述为当时状态，以本节为准。

2026-11-08，用户提供目录`/home/slam/Desktop/地平线挑战杯/待测实际数据文件`，
明确其中实物就是后续测试物体，并要求针对性训练。按该新要求启动本批训练；
19:48暂停的旧v14/v21及v15/v18/v20队列仍停止，不恢复旧队列。

## 数据与划分

原始单类包均提供COCO和YOLO标注，保留其按拍摄组划分的train/val/test。
各包YOLO类别0分别映射为本项目六类编号，不能直接拼接原TXT。

| 类别 | 新训练图片/框 | 新验证图片/框 |
|---|---:|---:|
| 烟头 | 188 / 370 | 50 / 100 |
| 纸屑 | 108 / 124 | 10 / 12 |
| 落叶 | 25 / 883 | 24 / 247 |
| 碎石 | 13 / 24 | 6 / 9 |
| 水瓶 | 72 / 108 | 14 / 29 |
| 合计 | 406 / 1509 | 104 / 397 |

另有152张源test图片，保持留出；落叶包只有两个场景，没有单独test。
数据准备只对test做文件身份/划分核对，不预览、评分或用于优化。
原662张有效原图、来源标注和排除目录不改；排除项不导入训练。

新数据为`runtime/fcos_goal_20261108/data_v22_vehicle_targets`。
合并原1639图2456框，共2045张训练图、3965个框。
原四份公开/外部留出标注逐字节保留，新104图单独保存为`instances_vehicle_val.json`。
原公开166图验证与本批104图分别评分，不混成一个成绩。

准备过程核对图片SHA、JPEG尺寸/方向、bbox边界、COCO与YOLO数值一致性、
来源组不跨train/val，以及与原train/val和新test的精确图像重复。
类别只在各包实际标注的类别上监督；例如水瓶图中的未标行人不被当作负样本。
源README说明标注由AI视觉判读和框图复核完成，本次保留这些用户提供的标注。
本批评估针对已知实物的留出拍摄组；不同类别可能拍于相同大地点，
因此不称为全新实物或所有物理地点均隔离的评估。

## 训练前实测

同一104张本批验证图，标准`pycocotools` COCO bbox AP50：

| 类别 | 原直接FCOS，1280 | 原六类复核＋框精修组合 |
|---|---:|---:|
| 烟头 | 100.00% | 98.84% |
| 纸屑 | 99.31% | 100.00% |
| 落叶 | 15.53% | 2.97% |
| 碎石 | 44.55% | 11.88% |
| 水瓶 | 78.53% | 67.75% |
| 行人 | 本批没有标注，不评分 | 本批没有标注，不评分 |

原直接FCOS五类均值为67.585%。这组物体的主要问题是落叶、碎石、水瓶。
原公开数据选出的组合在本批部分材料上下降，所以本轮从原直接FCOS权重继续训练。
这些AP50不是实车识别率或自测规程的最终总评分。

证据：`train_v22_vehicle_targets1280/baseline_vehicle_coco.json`、
`vehicle_sixbox_baseline/coco.json`。上面是训练前对照，不是新模型提升结果。

## 实际训练与选择

`train_vehicle_targets.py`复用现有官方FCOS架构、1280预处理和损失函数，未改四个原核心源码。
65%采样质量来自本批实物训练图，35%来自原数据；类别平衡并保留原行人样本。
固定BN统计、FP32、AdamW，学习率5e-5，骨干为0.2倍、FPN为0.5倍；
沿用40%原分辨率裁剪、水平翻转和温和亮度/饱和度增强。
首轮配置12个epoch，每轮1200张采样、batch2。

真实CUDA四步检查使用五类新实物共7张图片及1张原行人图，12.372秒完成。
全部六类映射和梯度检查通过；未标背景类别梯度严格为0。
证据`vehicle_target_training_smoke/run.json`，该检查权重不用于正式训练初始化。

正式服务`autolabor-fcos-vehicle-target-train.service`，启动时实际PID2557849，
输出`runtime/fcos_goal_20261108/train_v22_vehicle_targets1280`。
每轮保存不可变`epoch_XX.pt`、恢复用`last.pt`及两个验证集的COCO结果。

针对新实测中烟头/纸屑已经很强的事实，在第一个epoch完成前冻结
`vehicle_target_selection_policy.json`：按五类本批验证AP50均值选择，同时保留
本批烟头/纸屑距初值下降不超过3个百分点、原四类距原基线下降不超过3个百分点。
另记保留原公开烟头/纸屑能力的balanced候选。
`select_vehicle_checkpoint.py`输出外部选择记录；它与训练器内部的重点类优先候选分开，
本次私有BPU比较使用该冻结规则的target候选，balanced候选另记，公开重点类变化单独报告。
原最佳权重不覆盖。

23:58更新：12轮正常完成，用时8480.364秒，按冻结选择规则最终仍为第2轮。
该轮本批烟头100%、纸屑98.727%、落叶81.717%、碎石97.840%、水瓶83.479%，
五类均值92.353%；相同权重的原公开烟头22.725%、纸屑35.082%，两个域的结果分别保留。
权重SHA为`06c44d665c8af4a59d15116fe41530ad63f98b8d1833be36e16056485cdd68d8`。
选中权重和已验证ONNX的完整文件硬链接在`selected_vehicle_best/`，`manifest.json`记录源报告和输入合同。
该候选针对用户本批实物，未覆盖或删除旧通用最优方案。

第1轮实际完成后，本批验证烟头100%、纸屑94.776%、落叶82.455%、碎石95.248%、水瓶85.974%，
五类均值91.691%，较初值增加24.106个百分点。
原公开烟头AP50为19.716%，较初始化33.684%下降；本批纸屑也下降4.538个百分点，
因此第一轮没有满足冻结的保留要求，权重保存但未选为最终模型，继续后续训练。
原四类公开能力仍满足原容差。这些结果在`epoch_01_vehicle_coco.json`及`epoch_01_public_coco.json`。

## 训练后J6M流程

`autolabor-fcos-vehicle-target-bpu-v2.service`跟踪本次真实训练PID及正常完成报告。
如果训练中止，它不启动导出；正常完成后仅为有实际提升且满足冻结保留条件的target候选继续：

1. 重新取得所选权重的1280浮点参考。
2. 用64张训练图校准：前五类每类4张本批原图＋4张原数据，原行人8张、已核对非任务背景16张。
3. 导出并对三张训练输入核对CUDA/ONNX和Resize改写；复制跨节点共享参数存储，
   15个输出做逐项等价核对。使用已证实改善量化的存储处理路径。
4. 使用官方`default`校准和nash-m O0编译，核实真实HBM和计算单元。
5. 原166图与本批104图分别做同NV12输入浮点/BPU板验、标准COCO和延迟对照。

原balanced等待器在没有子任务、没有导出/推理时正常停止并保留源码和状态；
v2使用同一冻结规则里已有的target分支，没有改样本、阈值下限或重启训练。

新目标O0任务仍在同一真实runner2713011/Box64 child2713013运行。
官方default校准做多轮modelwise搜索；某一轮的8个batch不表示整个量化/编译完成。
目前没有新目标HBM或精度/延迟结论，不因校准耗时而重启作业。

用户同意继续推荐部署流程后，已追加两个有明确前置实测结果的步骤：

- `autolabor-fcos-vehicle-speed-followup.service`等待当前实际板验。标准COCO量化损失通过后，
  若模型P95超过15ms，仅复用同一保存PTQ做O1，不再校准或训练；再做两个域的板验和32组保存四视图基准。
- `autolabor-fcos-vehicle-activation.service`等待实际精度/速度结果。满足目标后复制模型到
  `/userdata/conbine_navigation/models/fcos_vehicle/<SHA>/model.hbm`并验证哈希；
  分别通过实际JPEG94/SSH/BPU协议评估原166图和本批104图，从验证结果选择每类P≥85%/R≥75%的阈值，
  再测完整四路协议速度。达到实测目标才原子更新识别配置，保存原配置备份，不覆盖期间用户的配置修改。

此次仅更新`config/selftest_fcos.json`模型和识别阈值，不自动启动或重启Qt、相机、导航、录包、清扫，不发送运动命令。
当前这些后续阶段仍待运行，active profile尚未切换。
若精度、速度或协议操作点未满足，就记录具体缺口并保留原配置，继续优化；没有新增导航运行门控。
独立实车定位、采集至地图延迟和最终测试仍需另外验证。

原`/map`已无普通用户可用空间；只读检查发现`/userdata`为可写持久ext4且有约1.736GB可用。
因此不用删除用户文件或修改挂载即可持久保存正式模型；私有中间板验仍放`/tmp`。

## 识别阈值与实际协议检查

`SelftestFcosViewsDetector`增加可选`class_confidence_thresholds`字段。
没有该字段或为null时保持原路径；有字段时请求置信度下限按需要降低，返回按各类别阈值过滤，
不会在类别过滤前被原全局阈值提前截断。行人仍然不是清扫类别。
最终部署阈值来自新HBM的实际JPEG协议验证，不直接复制浮点阈值。

该接口已经用先前实际9e HBM做32组保存四路协议检查：934个输出均满足各自测试阈值，
其中766个低于旧全局0.4的框正确保留，person不在cleaning_classes。
这组手填阈值只验证接口，不是新模型的阈值或新模型精度结论。
证据`class_threshold_protocol_probe/verification.json`。

`evaluate_detector_protocol.py`也已用旧9e HBM实际跑完本批104图。
该旧模型经JPEG协议的AP50为烟头99.990%、纸屑100%、落叶15.900%、碎石44.554%、水瓶75.987%。
它是原模型协议对照，不是第2轮新权重的板端成绩。
工具只在推理时把超大手机图片等比缩至长边1920、JPEG94编码以符合既有2MiB协议限制，
再把输出框映射回原标注坐标；源图/标注不改。四个相机通道只用于传送独立验证照片，
不将这些照片称为同步实车四视图或米制定位真值。

## 复现和查看

```bash
cd /home/slam/robot_j6m_ws_conbine
export PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest"

# 输出目录需要不存在，避免覆盖已有证据。
/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/prepare_vehicle_target_data.py \
  --source '/home/slam/Desktop/地平线挑战杯/待测实际数据文件' \
  --base runtime/fcos_goal_20261108/data_v19_eyad_extra \
  --output runtime/fcos_goal_20261108/data_v22_vehicle_targets

/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/train_vehicle_targets.py \
  --data runtime/fcos_goal_20261108/data_v22_vehicle_targets \
  --init-checkpoint runtime/fcos_goal_20261108/train_v4_legacy_crops/best.pt \
  --output runtime/fcos_goal_20261108/train_v22_vehicle_targets1280 \
  --epochs 12 --epoch-samples 1200 --size 1280 --batch-size 2 --lr .00005 --local-fraction .65

# 当前任务已经运行时，只查看，不重复执行上面的训练命令。
systemctl --user status autolabor-fcos-vehicle-target-train.service --no-pager
tail -n 5 validation/fcos_focus_20261108/vehicle_target_train.log

/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/select_vehicle_checkpoint.py \
  --run runtime/fcos_goal_20261108/train_v22_vehicle_targets1280 \
  --policy runtime/fcos_goal_20261108/vehicle_target_selection_policy.json \
  --output runtime/fcos_goal_20261108/train_v22_vehicle_targets1280/selection_snapshot.json
```
