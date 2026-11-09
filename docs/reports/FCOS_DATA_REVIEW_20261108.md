# FCOS新增实景数据审查与下一轮训练

2026-11-08。为提高路面烟头的场景多样性并减少纸盒、纸杯误报，取得
[SALSA作者仓库](https://github.com/alinacherkas/salsa)的原始COCO标注，固定提交
`b1ca74431fe7c7db8b71378f2deac14773648f58`；标注SHA-256为
`4093a902a70edf206d89479c55e18b75f02cf3c313b855ee92c7764e97b6e778`。
仅获取新增OpenLitterMap图像，排除文件名为batch开头的TACO来源。
图像逐文件尺寸、JPEG容器、EXIF方向和SHA均已核对。标注ODbL、各图许可随清单保存。

## 实际筛选结果

| 来源部分 | 下载与检查 | 纳入训练 |
|---|---|---|
| Cigarette | 95图、325个原始框；固定63训练/15验证/17测试 | 56图、209个原始框 |
| Paper | 仅100张候选训练图、134个原始框 | 9图10纸屑框；63图用于纸类反例 |

烟头训练图的全部233框生成10页审查图。7张存在电子烟、包装/完整长管或严重模糊等
目标身份疑问，整张排除，不改作负样本。其他56图保留209个作者框，不改变几何坐标。
纸类134框生成6页审查图：松散纸张、纸巾、收据和独立纸包装可映射paper；纸杯、纸盒、
纸袋、烟盒及固定标牌不映射为纸屑。存疑28图不用于该纸类训练。
有正纸屑的9图10框，另63图提供纸类反例；其中5图同时保留已核对的烟头正框，
因此合并后真正无任何正目标的新增图为58张。

这是Codex对作者训练标注的视觉类别审查，记录了逐图/逐框决定，没有使用检测分数筛选。
不作为独立人工实车真值。新SALSA验证/测试图只做数据身份与哈希分组检查，未生成
预览或用于模型评价，其宽泛类别仍需另行审查才能成为本任务的独立验收标签。

pHash≤4且dHash≤4的相似图按连通分组划分；与原train/val/test及外部留出图片比较，
未发现新图满足该近似重复条件。纸类候选额外排除已有SALSA留出及其近似图。
这不证明不同照片中的物理对象或拍摄场景独立，来源没有提供可用的时空分组。

## 数据版本与验证

`runtime/fcos_goal_20261108/data_v7_salsa`总计1161训练图、1963框，较v5增加123张唯一
图像、219框（209烟头+10纸屑）。其余四类训练标注不变。分类背景只监督已审查的
烟头和/或纸屑类别，未把未知行人、瓶子、落叶或碎石当成背景。
原val=166/test=122及两份外部val/test JSON逐字节一致。

实际FCOS target、部分标签损失及CUDA反传已用新增烟头+反例、纸屑+反例两批执行，
损失/梯度有限且非零，见`salsa_training_smoke.json`。这是训练接线检查，尚未产生v7精度结论。
v1训练图复查结果：烟头AP50约45.20%、纸屑80.63%；与原验证集14.68%/37.90%存在明显
差距。另抽查12个EXIF规范化的训练框，目标位置对应，没有据此宣称所有标签已独立复核。

`autolabor-fcos-salsa-train.service`等待v6 P2实验正常结束，按固定验证分数且其他四类
AP50下降≤.03选初始化，保存实际SHA。v7保持选定结构、裁剪、采样、损失及优化器方案，
仅换为新增数据，12轮、1200样本/轮、LR .0001；输出`train_v7_salsa`。
原模型、录包、地图和所有原始压缩包保留；未启动导航、Qt、相机或清扫。

复现数据追加及查看队列（输出目录需不存在）：

```bash
cd /home/slam/robot_j6m_ws_conbine
python3 tools/fcos_selftest/prepare_salsa_training.py \
  --source runtime/fcos_goal_20261108/salsa_source \
  --base-data runtime/fcos_goal_20261108/data_v5b_real_stratified \
  --cigarette-review runtime/fcos_goal_20261108/salsa_review \
  --paper-review runtime/fcos_goal_20261108/salsa_paper_review \
  --output runtime/salsa_data_reproduced
systemctl --user status autolabor-fcos-road-train.service \
  autolabor-fcos-p2-train.service autolabor-fcos-salsa-train.service
python3 tools/fcos_selftest/summarize_experiments.py \
  --work runtime/fcos_goal_20261108 --output runtime/fcos_progress_latest
```

原始来源/图像清单位于`salsa_source`；冻结划分和视觉审查记录分别在`salsa_review`、
`salsa_paper_review`。这些目录均相对`runtime/fcos_goal_20261108/`。

## SWiM3纸屑补充实验（v8，独立于已排队的v7）

来源为[作者仓库](https://github.com/Burhan-Ahmed/SWiM3-Dataset)，固定提交
`1573cfe54241e6ee68590c68d9a26ba5d085f47d`。当前`Dataset/Labels`实际只有三种宽泛
材料类别，与根目录十类名称不一致；本次仅使用`Old_version/labels`中原作者的第5类
paper。不能把现行三类标签按十类名称直接解释。

冻结520张纸类图片的文件族划分后，只下载训练部分每文件族的一份导出，共253张。
Git blob SHA1及文件SHA256均验证。原四个评估划分及SALSA预留图参与去重，参考1624图；
新图取全部八种旋转/镜像，pHash与dHash均≤4时排除，另查精确SHA和捕获文件标识。
剔除13张已有数据近似图、4张新训练重复图，包含与原验证集TACO照片的重复。
`swim3_review_exact/audit.json`是此轮权威审计；较早`swim3_review`不作为数据构建依据。

审查剩余236张的全部15页训练对照图，排除22张网络素材、水印、拼图或纸张纹理图。
其余包含大量相同实物/场景的连续拍摄；按拍摄日期族最多8图、桌面纸屑/混合场景各最多
12图限制重复场景比重，确定86张、276个作者纸屑框。此筛选不根据模型分数，也未打开
新来源的预留验证/测试图。日期族及感知哈希不能证明物理场景独立，因此不把该来源的
预留视图作为独立验收集。纸屑类别与框的检查为Codex视觉审查，并非独立人工实车真值。

`data_v8_swim3`在v7上追加后为1247训练图、2239框；只监督新图paper类，其余五类未知。
四份原评估JSON逐字节保持。实际CUDA正向/反向两批检查包含新增纸屑、旧数据和纸类反例，
损失/梯度均有限、非零，记录`swim3_training_smoke.json`。

`autolabor-fcos-paper-train.service`已排队，等待v7正常完成。它从v1及v4～v7已保存权重中
按原固定验证集复合分数、其他四类下降≤.03选初始化，保留结构和训练配方，12轮、
每轮1200样本、LR .0001，仅增加已审查数据。实际选择写入`v8_command.json`，输出
`train_v8_swim3`；排队状态不等于已取得v8精度。v7数据与队列没有被此追加改动。

```bash
python3 tools/fcos_selftest/prepare_swim3_training.py \
  --source runtime/fcos_goal_20261108/swim3_source \
  --base-data runtime/fcos_goal_20261108/data_v7_salsa \
  --review runtime/fcos_goal_20261108/swim3_review_exact/training_review.json \
  --output runtime/swim3_data_reproduced
systemctl --user status autolabor-fcos-p2-train.service \
  autolabor-fcos-salsa-train.service autolabor-fcos-paper-train.service
```

## 已有烟头来源复查

再次检索到的CigWasteNet与原`runtime/fcos_focus_20261108/cigwastenet`为同一仓库、同一
提交。12张训练预览逐字节SHA均与原文件相同，交付标签实际为每图一个class0 OBB，
没有class1框；不作为新独立数据重复追加。v2已经使用过其中800张辅助图且未改善
选模结果，后续真实数据实验未继续使用该来源。复查记录为
`cigwastenet_source/review_decision.json`。

## 固定验证集错误分解与中心区域监督实验

保存的v1浮点预测复查：93个验证烟头中60个整图缩放后的短边<8px，其IoU50候选覆盖率
在conf .05时31.7%、conf .4时15%；8～16px的32个烟头对应为87.5%和59.4%。
纸屑只有16个原验证目标，conf .05覆盖87.5%，conf .4覆盖62.5%，同时有37个纸类误报。
这里是逐GT候选覆盖率，未做一对一配对，不能直接写成精确召回率。各目标及来源SHA在
`v1_validation_errors/errors.json`，测试集未读取。

原四块重叠裁剪已在`validation/fcos_focus_20261108/v1_tiles.json`验证：烟头AP50
14.68%→31.45%，纸屑37.90%→36.31%，尚未达到目标。对相同保存输出试跨类别NMS，
虽提高部分烟头分数，明显损伤纸屑、落叶、瓶子与行人，已排除；不在运行链路启用。
这说明多个类别的分数尚不能直接作互斥选择。

新增可选`--known-center-negative-fraction .5`训练实验。在作者已标物体中央半宽、
半高区域内，为动态匹配器未选中的采样点补充其他类别负例；未标背景继续保持未知。
这是一项训练假设，并未新增或改写标注，也不宣称矩形内每个像素的材质都有真值。
默认值0与旧损失、分类器梯度在实际CUDA输入上逐值相同；启用后只改变已标中心区域
310个未知类权重，空反例图、其他背景、回归和中心度损失保持相同，梯度方向及完整
反向传播通过，见`center_negative_training_smoke.json`。

`autolabor-fcos-center-train.service`等待v8正常完成后，在同一v8数据、结构选择与其他
训练配方下单独比较该监督方式，输出`train_v9_center_negatives`/`v9_command.json`。
v6、v7、v8仍使用原默认监督；新增实验没有并发另开优化器，也没有改变生产解码或导航。

v4最佳权重另做相同整图/四裁剪对照：烟头AP50 18.61%→37.84%，纸屑37.30%→36.01%，
其他四类只保留整图预测；记录`validation/fcos_focus_20261108/v4_val_tiles.json`。
v4再做跨类IoU=.5抑制，整图纸屑降至16.86%、行人57.27%，同样不能采用，
详见`cross_class_nms_v4_ablation.json`。这些只解释训练方向，没有修改运行解码。

## 训练集内的原作者标注裁剪（v10）

保存的v1验证误报与原作者60类标注匹配后，纸类误报包括塑料膜、铝箔、塑料包装、
购物袋和瓶子；烟头误报中有透明塑料瓶与玻璃瓶。未匹配框还包含定位不准的真烟头，
不能一概当背景反例。对应`v1_validation_errors/original_category_confusions.json`，
仅使用原验证ID作诊断；训练候选只从固定原训练ID取得。

`prepare_taco_hard_crops.py`按16种已标类别确定性选框，每原训练图最多2个裁剪，
在原像素中取带背景的方形区域，不使用检测分数挑图。裁剪内所有已知烟头、纸屑和
塑料瓶框均裁剪变换并保留；只监督原TACO的这三类，其他类维持未知。凡与作者
`Unlabeled litter`框相交的裁剪排除，避免把身份未知的垃圾作为确定反例。

163个候选全部11页已视觉审查，排除20张材质/纸盒碎片边界含糊、严重模糊或含
非饮料瓶正例的图；全部D4 pHash/dHash及SHA检查再排除1张新裁剪近似重复。对
1247训练图和四份预留图片作身份比较，未发现新裁剪命中旧图片的重复条件；这不
证明同一实物/场景独立。保留142个裁剪，来自117张原训练图，其中91个无已知
任务正目标；另65个继承框为15烟头、13纸屑、37瓶子。这是重复训练视图强化，
没有增加117个新拍摄场景或65个独立新实物。

新数据`data_v10_taco_hard_crops`共1389训练图、2304框，manifest SHA
`28b3caa50d87676345e3dbc2cb7719d327bb4d30f67930cac8a2714459649b2e`。
四份原评估JSON逐字节不变。`proposal_train.json`保存审核前标注，`training_review.json`
保存逐图决定，`duplicate_audit.json`记录重复匹配；生成与审核代码分别原样归档为
`preparation_source.py`和`finalization_source.py`。视觉审查仍为Codex类别/质量检查，
不能当成本车独立人工真值。当前固定原瓶类映射含Other plastic bottle，范围比
严格矿泉水瓶更宽；本轮未追加强化清洁剂等非饮料瓶正例，原基线映射和评估标签保留。

真实CUDA两批检查包含新反例及继承烟头、纸屑、瓶子正例，损失/梯度有限非零，
`hard_crops_training_smoke.json`。`autolabor-fcos-hard-crop-train.service`等待v9正常结束，
然后从原固定验证集按其他四类精度下限选择初始化，保留胜出权重的结构、裁剪和
中心监督方案，只更换训练数据；12轮/每轮1200样本/LR .0001，实际选择及命令记
`v10_command.json`。当前排队并不表示训练精度已改善。

```bash
# 当前已审核数据的训练入口；使用全新输出目录。
env PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/train_native.py \
  --data runtime/fcos_goal_20261108/data_v10_taco_hard_crops \
  --init-checkpoint runtime/fcos_goal_20261108/train_v4_legacy_crops/best.pt \
  --architecture official --focus --legacy-crops --known-center-negative-fraction .5 \
  --epochs 12 --epoch-samples 1200 --lr .0001 --output runtime/hard_crops_training_reproduced
# 上述明确以v4初始化作为可执行示例；队列真实v10选模结果以v10_command.json为准。
```

## v6结束与v7正式开始

v6 P2正常完成12轮5440.64秒，最佳复合分数.48154394，低于v4的.48979074。
末轮烟头AP50 .22347、纸屑.20853、瓶子.68272，未达到重点两类目标，后续未选P2。
v7已实际从v4 epoch8/SHA `3ef68bec...`的权重开始，保持原结构及40%裁剪、中心监督0；
初始化文件SHA为`d4e38a7936396eeb1c09ac9bccbefe9358e348f281b8756b54f816b3154bb50b`。
`v7_command.json`记录全部候选和真正命令，不以P2单类提高替代综合选模。

### 裁剪数据的独立复现检查

已在`data_v10_reproduction_check`独立重新生成并审核定稿：8份训练/评估/审计元数据
SHA及全部163份候选裁剪JPEG SHA逐项相同，见`hard_crop_reproduction.json`。
这项检查覆盖输入/裁剪/继承框/固定划分与审核决定，不是新模型精度测试。
使用归档生成器可保留与审核记录完全一致的代码身份；当前生成环境记录为
`preparation_environment.json`（Pillow 10.4.0、NumPy 1.24.4、JPEG库6.2）。

```bash
# 以下输出目录必须不存在；命令不启动训练或导航。
python3 runtime/fcos_goal_20261108/data_v10_taco_hard_crops/preparation_source.py \
  --base-data runtime/fcos_goal_20261108/data_v8_swim3 \
  --source runtime/fcos_selftest_20261107/data/selftest6/sources \
  --output runtime/hard_crops_reproduced
env PYTHONPATH="$PWD/tools/fcos_selftest" python3 \
  runtime/fcos_goal_20261108/data_v10_taco_hard_crops/finalization_source.py \
  --output runtime/hard_crops_reproduced --audit-duplicates
env PYTHONPATH="$PWD/tools/fcos_selftest" python3 \
  runtime/fcos_goal_20261108/data_v10_taco_hard_crops/finalization_source.py \
  --output runtime/hard_crops_reproduced \
  --review runtime/fcos_goal_20261108/data_v10_taco_hard_crops/training_review.json
```

## 输出框数量上限的验证

v1整图结果中20图达到100个框上限，包含69个烟头；因此用v4权重，在同一次浮点
前向输出上仅比较解码maximum=100/300，其余class gate .05、最终conf .05、
NMS .6、每层top1000全部保持；原100个框始终为新结果的完全相同前缀。
新参考关闭TF32，数值与旧GPU参考有微小差异，不跨不同前向结果归因输出上限。

pycocotools标准COCOeval（每类maxDet100）复核：烟头AP50 .1861766→.1861723，
纸屑.3730119→.3730119，瓶子.6452925→.6450740，其他类相同；重点两类均无
满足P≥.85/R≥.75的阈值。增加输出量不是当前主要解法，不修改运行默认100上限。
证据`v4_decode_capacity/comparison.json`、`coco_100.json`、`coco_300.json`。
该目录的解码时间是主机CPU测量，不是J6M性能。未改变目标指标、测试标签或划分。

## 分类分数与中心度组合的验证

进一步排查小物体中心度是否压低了正确候选的排序。使用v4同一批166张固定验证图、
每图同一次FP32前向，重点两类的分数改为`class^(1-a) * centerness^a`，比较
a=0/.25/.5/.75/1；其他四类仍为原sqrt组合，位置top1000排序随实际分数一致调整。
类别gate .05、返回conf .05、NMS .6、框上限100、IoU及所有标注保持不变。
实验复用冻结的原解码函数体，只在独立输出目录生成评分变体，不修改生产解码器。
a=.5在全部166图与原函数逐项相同。pycocotools COCOeval复核：

| 中心度指数a | 烟头AP50 | 纸屑AP50 |
|---|---:|---:|
| 0 | .183516 | .366057 |
| .25 | .187354 | .367098 |
| .5（原） | .186177 | .373012 |
| .75 | .158594 | .381815 |
| 1 | .030380 | .310059 |

全部方案都没有满足P≥.85且R≥.75的阈值。指数.25的烟头提升只有约0.12个百分点，
.75的纸屑提升约0.88个百分点但烟头下降约2.76个百分点，不把微小验证变化称为泛化改进。
当前不改生产评分方式，继续以数据及训练实验为主。结果、逐图框、原/变体源码和COCO
报告在`v4_score_fusion_v2`，`decision.json`记录决定；初次脚本缺少sigmoid绑定的失败
目录与日志保留，修复后已实际执行并完成全部验证，没有将失败运行算作结果。

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/evaluate_score_fusion.py \
  --checkpoint runtime/fcos_goal_20261108/train_v4_legacy_crops/best.pt \
  --data runtime/fcos_selftest_20261107/data/selftest6 --output runtime/score_fusion_reproduced
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/audit_operating_points.py \
  --annotations runtime/fcos_selftest_20261107/data/selftest6/instances_val.json \
  --predictions runtime/score_fusion_reproduced/predictions_0.5.json \
  --output runtime/score_fusion_reproduced/coco_0.5.json
```

## 小烟头的匹配网格诊断

实际HEAL `DynamicFcosTarget`要求匹配点严格位于GT框内部。新增
`audit_fcos_assignment_geometry.py`，按当前训练相同的float32源框、缩放和边界运算统计
完整视图；解析网格已与HEAL真实`get_points`逐值对照。使用v8已定稿训练/验证标签，
没有读最终测试、改变标注或生成预测。

| 网格 | 训练烟头无框内点/738框 | 验证烟头无框内点/93框 |
|---|---:|---:|
| 原896、stride8～128 | 50 | 15 |
| P2、896、stride4～64 | 3 | 3 |
| 原结构1280网格（几何假设） | 12 | 7 |
| 原结构1536网格（几何假设） | 5 | 10 |

两组纸屑（训练632、验证16框）在以上网格都存在框内点；其他四类也没有零候选框。
大输入的验证计数不单调，网格相位也会改变框内点情况，不能据此从少量验证对象中
挑一个尺寸便宣称尺度优化完成。该统计只描述未增强完整视图的几何必要条件，不是
动态匹配后的实际正样本数、增强训练统计、模型召回率或精度上限。
P2几何条件改善仍未使已完成的v6训练胜过v4，后续应结合训练/数据及实际性能决定。
证据`assignment_geometry_fp32/audit.json`，旧几何运算目录保留，修正float32缩放顺序后
两次各类计数完全一致。1280/1536尚未导出、编译或上板，不报告它们的识别精度/延迟。

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/audit_fcos_assignment_geometry.py \
  --data runtime/fcos_goal_20261108/data_v8_swim3 --output runtime/assignment_geometry_reproduced
```

网格与原图的三例对照保存于`assignment_geometry_fp32/candidate_grid_examples.png`，
使用已进入分析的固定val原图/作者框，图中十字是真实网格位置，不是模型检测点。

## 大图原生尺度分块实验

基于上述诊断，用v4固定权重比较整图和896像素分块。仅当完整图缩放比例低于.75时
按原始图像尺寸分块，overlap=.2，保留整图结果；重点两类做IoU=.5的跨块NMS，
内部分块边缘3像素内截断框不合并。调度只使用输入尺寸，不查看标签或来源类别；
其他四类保留整图的原框和分数。使用标准COCO每类maxDet100复核，不改验收指标。

| 固定val AP50 | 整图 | 原生尺度分块 |
|---|---:|---:|
| 烟头 | .186177 | .392724 |
| 纸屑 | .373012 | .201219 |

烟头提高20.65个百分点，但未达到目标；纸屑下降17.18个百分点，暂不部署联合分块。
其他四类结果逐项相同。166张图共2063次模型调用，主机并行训练负载下440.77秒，
该耗时不是J6M测量；不能据此宣称分块仍满足四路5Hz或实车延迟要求。
证据`v4_native_tiles/comparison.json`、`coco_full.json`、`coco_tiled.json`及
`decision.json`，保留每图尺寸、分块矩形、输入SHA与全部实际预测。
这说明单纯保留大图像素尚不能解决纸屑误报，后续继续以纸屑标注及竞争类别监督实验为主。

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/evaluate_native_tiles.py \
  --checkpoint runtime/fcos_goal_20261108/train_v4_legacy_crops/best.pt \
  --data runtime/fcos_selftest_20261107/data/selftest6 --output runtime/native_tiles_reproduced
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/audit_operating_points.py \
  --annotations runtime/fcos_selftest_20261107/data/selftest6/instances_val.json \
  --predictions runtime/native_tiles_reproduced/predictions.json --mode tiled \
  --output runtime/native_tiles_reproduced/coco_tiled.json
```

## v7完成，v8正式开始（07:43更新）

v7正常完成12轮4179.63秒，未超原最佳分数.48979074，best保留初始化；末轮烟.14099、
纸.12707、瓶.67428。v8由队列正式启动，`v8_command.json`实际选择v4 epoch8，
源SHA `3ef68becd4a0c8cb9cb8bf6695b4763ccd8f480eee9128b046d489ed32839d76`，
初始化SHA `d4e38a7936396eeb1c09ac9bccbefe9358e348f281b8756b54f816b3154bb50b`。
使用1247图2239框、原结构、legacy40%裁剪、中心监督0、12轮/1200样本/LR.0001。
v9中心监督、v10训练内强化裁剪继续在后方等待，没有第二个优化器同时训练。


## v8完成与长周期重新训练（08:53更新）

v8实际完成12轮4212.13秒，最佳分数仍.48979074，未超过初始化；末轮固定val
烟.14897/纸.07510/瓶.65553。不能用补充来源的小域高分替代固定验证结果。
v9已实际从同一个v4 epoch8启动，中心监督参数.5；v10继续排队。
新增v11从官方COCO80权重重新训练30轮、每轮1600加权样本、LR.0002；
六类初始化、真实CUDA四批正反向已通过，`fresh_training_smoke.json`。
这是与连续短轮续训不同的实验，不预先承诺改善。等待脚本只在前序正常完成后开训，
选用的裁剪/中心监督配方及实际源码快照写入`v11_command.json`和`fresh_initialization/`。

另对v3的真实末轮权重执行同一原生分块协议，COCO核对如下：

| 固定val AP50 | v3整图 | v3原生分块 |
|---|---:|---:|
| 烟头 | .139353 | .473153 |
| 纸屑 | .218733 | .149054 |

v3在训练时采用更强的目标尺度裁剪；与其推理尺度配合后烟头更好，纸仍差。
烟头分块在达到75.27%召回的点上精确率只有24.82%，重点两类均无P85/R75阈值。
其他四类保持该模型整图结果。`v3_native_tiles/coco_full.json`与`coco_tiled.json`保存
标准COCO及阈值扫描；不是生产模型或J6M分块性能验收。

## 类别抑制、权重平均和BN统计的实际对照

固定规则“其他四类置信度≥.8且IoU≥.6时删除重叠烟/纸框”虽保持其他四类输出原样，
却使纸屑整图候选覆盖12/16→9/16、分块16/16→13/16；被错误优先的是高分碎石框。
这是IoU.5、置信度.05候选覆盖统计，非一对一召回。规则不采用，
`v4_asymmetric_duplicates/coverage_loss.json`逐例保留，说明仅靠高分竞争类硬过滤会删真纸。

`v4_v5_weight_stats`比较原v4、实际可用的v5第7/8/9轮参数平均，以及512张训练图
更新BN缓冲后按.25/.5/1混合统计的候选。共享卷积参数别名按对象一致处理，
BN实验只更新缓冲、所有学习参数严格不变，Dropout等保持eval；训练本身原来就冻结BN。
原方案综合分数.489834，平均权重.447014，三种BN混合.475280/.465257/.343969，均不采用。
每个候选已用COCO再次核对。最初指定不存在的v4轮次文件的失败记录单独保留，
不能把实际v5邻轮平均写成v4邻轮平均，也不将缓冲混合称为重新训练。

`crop_visibility_audit_v2`观察1200次实际加权训练取样，6个输入/框/监督及随机数消耗
与原增强逐项相同。只统计发生裁剪后保留的GT：烟348次中11次可见面积小于50%，
纸225次中28次小于50%；裁剪可产生残片，但该统计未证明它们导致了误报。
本次未据此删除标签或改增强。

## 本机旧材料标签的任务筛选

只读`/home/slam/yolo11/all6/images/train`与对应标签，原类为金属/塑料/纸/玻璃/厨余。
材料“纸”并不等于本任务“纸屑”：其中可见整支烟、烟蒂、纸袋和盒子。
原训练666张含材料纸；只考虑mend/gsaind/gsaout/hd10k四个真实来源，并遵循已有
`all5/run_official/split_manifest.csv`源组的train角色。未知来源/TACO派生/旧视频分类输出不选。
没有复用旧五材料分类模型或旧YOLO权重，避免其不明确的训练谱系影响当前独立测试。

先按原文件SHA及八方向pHash/dHash对全部现有数据与保留的SALSA留出做身份筛查，
再每族最多2图、每来源40图，总计116图124框供视觉审查。固定留出只作身份哈希，
无预览、评分或转训练。3个越界框、5个新来源近似重复以及其他来源的279图不纳入。
8页目标对照全部筛查，拟接受图另查看原始完整画面；最终13纸图、8明确烟图接受，95图排除。
烟头的原材料类别2显式转换为任务类别0，框不改；其余材料不明、重复框、容器和模糊物体
不转换成正例或背景负例。这里是Codex视觉任务标签审核，不是独立人工真值。

`local_material_review_v10/audit.json`及`task_review.json`保存逐图理由、原标签SHA、
原框索引和目标类。相对首次v8参考的审查页，本次v10参考中116个身份、框和8页JPEG
严格一致，再完成定稿。`data_v12_local_review`共1410训练图2325框，
manifest SHA `f2a428c53bd0e0c9f50ea8a664ce02c27aed2da037ad5addc4829590625b3f59`；
四份固定评估文件字节不变。新图只监督各自接受的任务类，其他类未知；原目录、标注均保留。
新烟/纸各两张经过实际增强、FCOS匹配/损失和CUDA反传，613个梯度张量有限。
`local_training_smoke.json`；v12在v11之后排队8轮/1200样本/LR.00005。

```bash
python3 tools/fcos_selftest/prepare_local_material_training.py \
  --base-data runtime/fcos_goal_20261108/data_v10_taco_hard_crops \
  --audit runtime/fcos_goal_20261108/local_material_review_v10/audit.json \
  --review runtime/fcos_goal_20261108/local_material_review_v10/task_review.json \
  --output runtime/fcos_local_task_data_new
```

## 训练物体候选框复核原型

从定稿训练集整理2392个已知物体：烟746、纸645、其他1001；不把无标注区域当作背景。
其他类包含原四类任务GT及132个已审核作者非重点物体框；10个与已知烟/纸框相交的候选
排除，65个派生裁剪中的重复任务框不再次采样。
`refiner_objects/manifest.json`保存原图SHA、作者/审核框及源组。

新原型复用官方COCO FCOS的EfficientNet-B3骨干，末层stride32/384特征做全局池化，
1×1卷积输出烟/纸/其他三类；224方形上下文裁剪保持原生比例，越界部分黑色填充。
8224763参数；真实三类CUDA正反向通过，233梯度张量有限。
ONNX仅Add/Conv/Flatten/GlobalAveragePool/Relu，三张实际ROI相对CUDA最大差≤1.05e-7。
`refiner_prototype/probe.json`。这是可导出的浮点原型，尚不能视作HBM或效果结论。

当前固定官方骨干，从训练图三种上下文提取特征，在CPU拟合小线性头并折回卷积，
随后直接分类固定val的实际FCOS候选框。计分规则预先固定为原置信度乘对应类概率，
其他四类检测保持原样。不以GT裁剪分类准确率替代检测AP；有收益后才继续量化、
上板测整个级联成本和精度，不把新增学习网络放到导航CPU推理。
