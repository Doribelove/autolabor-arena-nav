# 六类FCOS新增HBM的实测与排查

2026-11-08 19:40更新：完整主模型存储调整的实际板验已完成，ROI默认校准也已完成。

## 完整主检测：已量化和实际上板

以下均为同一166图验证集。原浮点ONNX及NV12输入不变，标准COCO与内部AP50逐类一致。

| 类别 | 原浮点参考 | 原共享版本BPU O1 | 复制参数存储后BPU O0 |
|---|---:|---:|---:|
| 烟头 | 33.684% | 31.447% | 32.326% |
| 纸屑 | 34.850% | 23.237% | 35.499% |
| 落叶 | 100% | 100% | 100% |
| 碎石 | 100% | 100% | 100% |
| 瓶子 | 69.515% | 34.324% | 67.139% |
| 行人 | 99.824% | 80.704% | 99.810% |

完整模型比较同时存在O0/O1差别；独立五尺度完整分类塔的共享/复制对照均为O0，
该对照才用于确认共享存储相关差异。精确的初始化参数或转换pass尚未细分。
另对保存PTQ仅复制20次直接共享偏置，实际零输入和3个训练特征输出与原共享版本完全相同，
说明量化后只复制偏置的办法无效，不能把问题归结为已确认的HBDK偏置共享错误。

新完整HBM SHA为`9e1775b3855578b5890cef68e295c4e108b4912d91ab26c01e2d64338cc59939`。
实际BPU任务P95为26.989ms，解码P95为10.649ms，保存输入推理加解码P95为39.982ms；
这些不是相机采集至地图点延迟。瓶子量化损失2.376个百分点，仍超过2个百分点目标；
烟头和纸屑绝对AP50也未达70%。本版保留私有，未切换生产模型。

真实证据：`runtime/fcos_goal_20261108/six_v4_1280_unshared_validation/`内的
`comparison.json`、`float_coco.json`、`bpu_coco.json`、`decision.json`。
相同保存PTQ SHA `ef46cff6788662214db8ae170af52d812aa8744458e286830cd9d6b137642882`
已启动只改O1的编译，目录`compile_v4_1280_unshared_o1`，真实进程2397304仍在运行。
自动板验使用`unshared_o1_tmp_postcompile`等待同一编译；没有重新训练或校准。

## 六类ROI：默认校准和训练输出补偿

同一浮点CNN、六类线性加残差头、同一64个训练校准裁剪，仅将校准类型改为官方`default`。
本机官方`hmct/common/quant/load_quant_config.py`将其展开为max/KL、
percentile .99995/1、per_channel/asymmetric组合，以校准样本数值相似度选择；未用验证类别标签拟合。
真实HBM SHA `3a657d62d90b8e9342c7cf6e4d9ec5ca6b36d77c291aac0c50211e33c76df8e8`，
9,721,608字节，实际一个BPU子网，11111个ROI推理完成。

| 类别 | 原浮点 | 默认校准实际BPU | 已折入BPU的原64train均值修正 |
|---|---:|---:|---:|
| 烟头 | 38.370% | 39.809% | 39.914% |
| 纸屑 | 38.509% | 37.268% | 36.818% |
| 落叶 | 100% | 100% | 100% |
| 碎石 | 100% | 100% | 100% |
| 瓶子 | 68.272% | 65.091% | 67.171% |
| 行人 | 99.836% | 99.836% | 99.836% |

默认校准使纸屑损失从原8.076降至1.241个百分点，碎石恢复到浮点水平；
瓶子仍损3.180个百分点，因此尚未满足全部类别量化目标。
实际单ROI任务P95为1.021993ms，全部ROI逐图任务累计P95为126.6734315ms。
这里候选框来自固定浮点主检测和辅助分支，不能当作完整BPU检测、四视图吞吐或实车成绩。

再在原64个训练裁剪上实际配对测量浮点和新HBM输出，只估计一次每类均值差及一次仿射参数。
在读验证预测前冻结两种参数；复用11111个实际BPU输出，原166图不修正控制逐项一致。
两种诊断均使六类AP50损失小于2个百分点，均值修正的最大损失为纸屑1.692个百分点。
诊断是CPU变换已有BPU输出。为实测BPU执行同一修正，新增`prepare_six_bias_fold.py`：
只把均值差写入`classifier.delta.bias`六个FP32值，原节点、其他权重、校准参数及其余图字节完全相同。
输出路径为未再次校准的Conv→Add→Reshape，所以保存图中的改变是固定输出平移。
原浮点教师和训练/验证标签不变。新的实际O0编译与11111ROI J6M验证均已完成：
HBM SHA `e7edb04c0eed7f56763beab422e30440237a832730f8cd942ff0385efb1de67f`，
9,721,608字节，实际一个BPU子网；无需CPU执行这项偏置补偿。
全部六类AP50与冻结均值修正诊断完全相同，最大损失为纸屑1.691679个百分点，
瓶子损失1.100197个百分点。11111个相同输入的实际logit平移与理论最大差3.052e-5，
概率最大差1.419e-5，符合实际编译舍入；输入job逐ROI SHA完全相同。
单ROI任务P95为1.013381ms，全部ROI逐图任务累计P95为127.531385ms。
该六类复核阶段达到2个百分点量化损失目标，完整检测链路和70%绝对AP50目标尚未达到。

编译/验证服务已正常结束，目录`compile_six_default_bias_corrected`、`six_default_bias_fold_postcompile`；
后者包含实际原始输出、COCO、`comparison.json`及限定阶段范围的`decision.json`。
可复现准备和编译命令（输出目录须是新的目录，避免覆盖证据）：

```bash
export PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest"
/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/prepare_six_bias_fold.py \
  --output runtime/fcos_goal_20261108/compile_six_default_bias_corrected

/home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/oe391_run.py \
  --engine box64 --preload-mode full --timeout 28800 \
  --cwd "$PWD/runtime/fcos_goal_20261108/compile_six_default_bias_corrected" \
  --report "$PWD/runtime/fcos_goal_20261108/compile_six_default_bias_corrected/process.json" -- \
  "$PWD/tools/fcos_selftest/compile_saved_ptq.py" \
  --config "$PWD/runtime/fcos_goal_20261108/compile_six_default_bias_corrected/compile.yaml" \
  --ptq "$PWD/runtime/fcos_goal_20261108/compile_six_default_bias_corrected/fcos_six_residual_bias_corrected_ptq.onnx" \
  --verification "$PWD/runtime/fcos_goal_20261108/compile_six_default_bias_corrected/verification.json"
```

## 已完成的负结果与存储处理

- 尾部三个骨干块加池化/分类头申请16位的新HBM，实际纸屑AP50为31.441%、碎石91.089%，
  单ROI P95为1.883199ms，未达到目标，不采用。完整证据在`six_tail16_v2_recovered`。
- 从原训练集GT匹配的候选中新增1897个分类裁剪，含烟头897、纸屑547；
  总9751个训练裁剪为9265个六类正样本及486个已知非任务样本，不是新增9751个独立物体。
  新裁剪实际采集浮点/BPU特征；原7854个train和11111个val特征按SHA/位置复用。
  同初始化配对1200步训练300.196秒完成，未同时满足重点类和其他类保留，best_step仍为0，没有导出新HBM。
- `/map`实际空间耗尽导致某次尾部验证最后写JSON失败。失败日志和部分结果已下载保留，
  只删除host完整副本SHA核对通过的本次job/results/partial，共17,820,564字节；原地图和用户数据保留。
  同一已上传尾部HBM复用，紧凑输入JSON、gzip结果成功完成实际11111ROI重验。
  后续私有模型和验证暂存到`/tmp`，主机永久保留HBM与原始证据；未改变导航目录或运行要求。

v14/v21各完成4轮，原六类框精修浮点保留方案仍为39.244%/38.647%。
四个留出标注SHA不变，最终test尚未评分，用户新实景照片尚未收到。
当前导航、Qt、相机和录包关闭，未发送运动指令；生产模型、地图和标定不变。
最新快照`validation/fcos_focus_20261108/progress_1943.json`。

下方为之前的过程记录。

2026-11-08 18:35更新：六类ROI复核的主要误差已通过实际中间特征对照分解。
这部分没有复用主检测的共享参数结论：原ROI浮点图没有跨节点共享的初始化参数。

原64个train校准裁剪重新做真实CUDA/J6M对照，只从训练配对输出估计固定均值及逐通道仿射修正。
随后对原11111个实际BPU输出进行固定166图验证，原对照预测逐项完全一致。
均值修正的烟/纸AP50为39.473%/32.211%，逐通道仿射为39.226%/30.442%；
纸/石量化损失仍超标，两种CPU输出修正均未采用，也没有折入新BPU模型。
参数在读取验证预测前由64个训练配对输出固定，没有在val或test拟合。
证据为`six_output_bias_calibration/`、`six_logit_correction_validation/`。

在原已校准PTQ图上只增加384维GAP输出，原节点、参数、校准及六路输出保持字节一致。
实际O0编译出的HBM SHA-256为
`60bdaed0c15173a60cce0547b572f63d611d3e5d4698958179be355a0afc67f1`，一个BPU子网。
64个原训练裁剪的原六类logit逐项完全相同。取真实BPU GAP后用原浮点头重放，误差为：

| 64个训练裁剪的logit RMSE | 数值 |
|---|---:|
| 完整量化相对浮点 | 0.789256 |
| BPU GAP输入原浮点头相对完整浮点 | 0.786789 |
| BPU原输出相对BPU GAP上的浮点头 | 0.052085 |

这些分量相关，RMSE不能相加；结果支持优先处理骨干特征变化，而不是只调整分类头输出。
证据为`six_feature_tap_measure/comparison.json`及两个实际原始特征/输出文件。

进一步从data_v19的原训练图实际重算7368个六类正裁剪和486个已知非任务裁剪的浮点特征，
同时实际采集全部7854个train和11111个val裁剪的J6M GAP。
验证部分11111个六路原BPU输出全部逐项完全相同；浮点特征上的原分类头COCO也完全复现。
训练/验证的边界、像素SHA、源标注及特征SHA单独保存，验证部分不进入优化器。
板端输入使用stdin，临时特征NPZ在本机下载并核对SHA后删除，完整本机副本保留。
证据为`six_quant_feature_cache/manifest.json`、`float_preparation.json`和`features.npz`。

两组相同初始化的头完成1200步配对训练，用时306.279秒：
一组只使用浮点特征，另一组50%混合实际BPU特征；六类CE加已知非任务均匀目标，
原线性和96宽残差头均可训练，原CNN冻结。先做了每个特征域4次真实梯度更新。
混合900步的结果如下：

| 固定val AP50 | 原浮点头/浮点特征 | 新浮点头/浮点特征 | 原浮点头/BPU特征 | 新浮点头/BPU特征 |
|---|---:|---:|---:|---:|
| 烟头 | 38.370% | 37.450% | 39.082% | 38.210% |
| 纸屑 | 38.509% | 39.633% | 30.507% | 37.273% |
| 碎石 | 100% | 100% | 91.089% | 93.069% |

右侧两列是浮点分类头读取真实BPU特征，不是新完整HBM的结果。
纸屑改善6.766个百分点，但烟头略降、碎石仍未达到原保留要求，全部候选未采用；
`train_six_quant_aware_head/run.json`保留`best_step=0`，没有导出或部署这些新权重。
当前选中的六类框精修仍为浮点39.244%/38.647%，独立测试目标未达到。

根据训练裁剪的误差分解，新增最后三个骨干块23/24/25的精度对照。
保持原浮点权重和64train校准，只对实际17个末端算子及已有池化/分类6个算子请求16位，
用O0先比较精度，实际位宽、速度和收益仍需HBM与11111ROI板验。
准备脚本最初误估至少20个末端算子；已按真实每块3个卷积核对，失败源码/日志单独保留。
旧无配置作业已终止，新`ptq_six_tail16_v2`编译及`six_tail16_v2_postcompile`板验队列实际运行。
不能将请求位宽当成编译器实际采用位宽。

完整主检测的独立参数存储版本已完成64train实际校准/量化并进入O0 HBM编译，
`autolabor-fcos-unshared-full-compile.service`的同一PID2331411保持；完成后自动跑固定166图。
原中心18路O1编译继续，v14/v21均已完成第2轮并继续；最终test、生产选择和实车状态不变。
下方条目保留先前阶段测量。

2026-11-08 18:00更新：完整分类塔的实际BPU对照定位出共享参数存储相关的转换差异。
截取原模型五尺度分类塔，保留四级深度卷积/逐点卷积及各尺度已折叠BN，
使用原64张train图的真实CUDA FPN特征校准。不是此前只含末层卷积的小模型。
共享版和复制40次共享参数使用的版本，零输入及3个真实训练输入的浮点CUDA/ONNX均通过，
最大差2.29e-5；校准数据、权重数值、O0编译选项一致，两份HBM均已实际编译和板验。

以train_00为例，实际BPU相对浮点输出的RMSE：

| 分类输出 | 原共享存储 | 独立参数存储 |
|---|---:|---:|
| stride8 | 0.179661 | 0.179661 |
| stride16 | 3.519080 | 0.176277 |
| stride32 | 3.110128 | 0.254198 |
| stride64 | 3.482630 | 0.142675 |
| stride128 | 3.587061 | 0.298385 |

另外两个真实训练输入及零输入也显示四个粗尺度RMSE至少下降87%，P3不变。
因此不能再用孤立末层卷积的阴性结果推断完整分类塔无共享相关问题。
本次证据确认复制参数存储可消除完整分类塔的大部分异常；
尚未细分到具体某个初始化参数或工具链pass，也不是全检测器精度通过。
证据为`classification_tower_probe/diagnosis.json`、两组实际HBM及原始输出。

完整15路模型已复制88次共享参数使用，并删除660个与输出无依赖的节点。
三张原训练输入的全部15路ORT输出逐项完全相同，ONNX SHA-256：
`b8e87d7fe228d2064b47bc6f86bee3bee1354263b844d9c313fce3ba3ccfc3a9`。
原64train校准张量只做硬链接，字节不变；没有使用val或test调整权重、偏置或阈值。
`ptq_v4_1280_unshared`已开始真实量化，以O0先验证完整精度；
后续速度优化需要实际O1编译和测量，当前没有新完整HBM精度/时延结论。
`unshared_full_postcompile/controller.json`等待当前实际编译PID2331411，
完成后通过计算等价变换报告复用原浮点/NV12参考，再真正运行166张板端对照。

第二组上传时板端/map曾报空间不足。保留两份已完成编译及失败源码/日志，
核对本机完整输入SHA后，仅删除本次两份临时输入（共61303733字节），
改为逐张量校验SHA的stdin流式传输，复用首组已核对结果，第二组实际板验已成功。
没有重启编译、清理用户数据或改变导航；板端/map仍显示available=0，
实读root可用free块约74MB，后续继续采用流式输入。

18路训练中心模型的无Torch解码已通过全部166图，坐标差0、分数差<=5.96e-8、评估完全相同；
全部NV12展开的输入张量SHA也与原浮点缓存一致。真实模型编译仍在继续，自动板验已排队。
详见[18路中心分支板验准备](FCOS_CENTER_BPU_VALIDATION_20261108.md)。
下方条目为先前对照和排查过程，以本段及实际产物为当前进展。

2026-11-08 17:35补充实测：分类头/池化16位对照完成编译及相同11111个ROI板验。
新HBM SHA-256为`8e0ae643dea0922b18b75f4b702758b848b8079bfaab76c160902918974e6f37`，
仍为一个BPU子网。烟/纸AP50为39.141%/30.696%，纸/石相对浮点下降7.814/6.931个百分点；
单ROI任务P95为0.792ms，全候选每图任务累计P95为97.135ms。该配方未采用。
证据为`six_head16_postcompile/comparison.json`及实际HBM、板端原始输出。

共享参数小模型增加真实非零校准输入，并同时比较共享、复制偏置、复制权重及偏置三组。
三组实际BPU输出相同；大幅度输入归一化RMSE约2.02%～2.64%，
小幅度输入约0.05%，没有复现组间差异。证据为`shared_weight_probe/controller.json`。
这只排除了该孤立卷积实验中的共享差异，不能据此判定完整模型转换原因。

另用原64张train校准张量，逐张真实CUDA/BPU对照估计每尺度每类别的输出均值偏差。
P3偏差约0.07～0.27，P4～P7约1.39～4.78；没有使用val或最终test拟合修正量。
将固定修正量在CPU解码前扣除后，166图标准COCO烟/纸为32.349%/23.122%，
叶/石/人反而明显下降，因此固定输出偏置修正未采用，也没有折入BPU重新编译。
未修正对照在全部166图与原BPU结果逐项完全相同。
该诊断虽将解码P95降至9.424ms，但不能以丢失正确目标换取速度。
原始训练校准和板验在`main_output_bias_calibration/`及`main_output_bias_validation/`。

带训练中心分支的18路模型仍在O1编译，尚无新模型精度结论。
下方16:47条目保留原测量与处理过程；最终test、实车和生产选择状态不变。

2026-11-08 16:47更新。以下为私有模型、固定166张val和保存NV12输入的实际J6M结果。
最终test没有评分；没有启动导航、Qt、相机、录包或实车控制，没有切换生产模型。

## 1280主检测模型

原实际量化图删除无输出依赖的Shape分支后，O1编译完成18077.192秒，退出0。
实际HBM为15912392字节，SHA-256
`dc63d04d032644af541468c1d9a3c97345108b219a77f37b4c194ab835675933`。
私有部署路径为`/map/conbine_navigation/fcos-six-sHlYe2et/model.hbm`。
板端按真实张量元数据绑定两路NV12平面及15路FCOS输出，输入1280×1280，原五级stride不变。

相同输入的浮点/BPU标准COCO AP50：

| 类别 | 浮点 | BPU | 下降百分点 |
|---|---:|---:|---:|
| 烟头 | 33.684% | 31.447% | 2.237 |
| 纸屑 | 34.850% | 23.237% | 11.613 |
| 落叶 | 100% | 100% | 0 |
| 碎石 | 100% | 100% | 0 |
| 瓶子 | 69.515% | 34.324% | 35.191 |
| 行人 | 99.824% | 80.704% | 19.119 |

BPU模型任务P95为8.083ms。包含输入复制、输出复制及解码的保存输入处理P95为114.546ms，
其中解码P95为104.377ms。没有把模型任务时间或保存输入时间称为图像采集至地图延迟。
精度损失超过2个百分点目标，此模型不采用。

原始板端结果、输入SHA和统计在`six_v4_1280_pruned_validation/`。
`float_coco.json`、`bpu_coco.json`是另行运行的标准COCO核对；本组数值与内部评估一致。
编译证据在`compile_v4_1280_pruned/`，其成功不代表识别目标已经达到。

## 六类非线性ROI头

O1编译完成3748.100秒。HBM为9580040字节，SHA-256
`428ef3cb3f0760683cff80889e52d9b636ddc8597d84e29c235447b90a5e16df`。
实际模型为一个BPU子网，输入为224×224 NV12的Y/UV两平面，输出六个FLOAT32 logit；
卷积、池化、线性及非线性残差分类均包含在该BPU子网。
板端实际库版本为`3.15.8_(4.11.11 HBRT)`，私有目录
`/map/conbine_navigation/fcos-six-roi-5nRYxO0l`。

对11111个原图ROI全部真实推理，固定浮点主检测/中心候选：

| 类别 | 浮点头AP50 | BPU头AP50 | 下降百分点 |
|---|---:|---:|---:|
| 烟头 | 38.370% | 39.131% | -0.761 |
| 纸屑 | 38.509% | 30.434% | 8.076 |
| 落叶 | 100% | 100% | 0 |
| 碎石 | 100% | 91.089% | 8.911 |
| 瓶子 | 68.272% | 68.672% | -0.401 |
| 行人 | 99.836% | 99.836% | 0 |

六类argmax一致率83.584%，概率最大绝对差的中位数0.1084、P95为0.4323。
单ROI BPU任务P95为0.775ms；对每幅图全部ROI逐一处理，任务累计P95为95.563ms。
这项测量只覆盖分类段，不能替代整链路精度、四路吞吐或采集至地图延迟。
分类段自身的全候选累计开销已经超过每图15ms的计算目标，后续仍需完整配方的候选预算验证。
纸屑和碎石量化损失超标，已写入`ptq_six_residual/NOT_ACCEPTED.json`和
`six_residual_postcompile/decision.json`。

标定报告中，池化输出cosine为0.985359，残差合并后为0.942063。
这提示需要检查分类头量化敏感性，不能证明骨干没有误差。
因此只对池化、三层分类Conv、ReLU及Add请求16位精度；浮点权重、64个训练校准ROI和O1选项不变。
实际采用的位宽、计算单元及精度仍需新HBM和板验确认。
作业为`ptq_six_head16`，服务`autolabor-fcos-six-head16-compile.service`；
`six_head16_postcompile/controller.json`跟随真实编译进程完成后再执行相同NV12对照。

## 输入及转换路径排查

1280模型的预测总数中，落叶从浮点304个增至BPU12554个，
而烟头从5297减到426个。这里包含全部低分预测，不是误检率或真实物体数量。
该变化使不少图达到100框上限，也使解码开销增大。

`diagnose_fcos_input.py`对两张已测val图重新取得全部15路实际BPU张量，
比较正确归一化、重复归一化、原始YUV字节值、仅减均值和仅缩放五种浮点输入假设。
两图重新解码的类别、框、分数与原166图板验对应帧完全一致。
正确归一化的P3分类cosine分别为0.999417、0.999338，
不支持把重复归一化当作当前错误原因。
较粗四级分类输出的均值相对浮点偏正约1～5，位置回归和中心度没有同样的统一偏移。
原始证据在`v4_1280_input_diagnosis/`，仅两图诊断，不能替代全套精度结论。

新路径保留11个跨尺度共享偏置，旧正常优化产物没有共享初始化参数。
对此做了真实BPU小模型对照：使用FCOS实际末层卷积参数，
两分支校准输入幅度不同，分别共享/复制偏置，再在实际零输入下测输出。
两组结果相同，最大偏置误差约2.14e-4和4.77e-6，没有复现共享偏置错误。
它只排除了该小模型的零输入偏置机制，不能排除完整分类塔的其他共享参数或转换问题。
没有据此修改生产参数，也没有把未验证的猜测写成已解决原因。
证据为`shared_bias_probe/controller.json`及两个实际HBM、板端输出。

## 已训练中心分支的完整BPU准备

`prepare_trained_center_ptq.py`加载实际选中的GIoU epoch5，保留原主模型全部15路输出，
再加入中心热图、格内偏移及对数宽高三路输出。
完整ONNX SHA-256：
`df08d3bf25d8efb7cb6a16ec87d907e0818cf721d3ce387393cf501df680d7db`。

三张真实训练图的完整CUDA/ONNX对照通过，最大绝对差2.09e-4；
主模型15路CUDA输出逐项完全相同。
24处原双线性Resize被改为等价空间scale，1处中心辅助最近邻Resize保持；
改写前后ORT结果逐项完全相同。两图批量CUDA/ONNX对照也实际通过，最大差2.09e-4。
没有使用旧两帧记忆试验的权重。

复用原64张训练全图校准，初次构建留下真实PTQ后，
`continue_trained_center_compile.py`已按原方法只删除无输出依赖分支，继续HBDK O1编译。
权重和校准没有重跑或改写。当前为编译阶段，尚无该18路模型的板端精度或时延结论。
证据为`ptq_trained_center1280/`、`compile_trained_center1280_pruned/`和
`trained_center_compile/controller.json`。

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/prepare_trained_center_ptq.py \
  --output runtime/center_export_new_run

PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/continue_trained_center_compile.py \
  --job runtime/center_export_new_run \
  --pruned-job runtime/center_compile_new_run \
  --output runtime/center_compile_new_controller
```

命令输出目录必须使用新名称，避免覆盖已实测证据。以上编译作业已经运行，不必重复启动。
