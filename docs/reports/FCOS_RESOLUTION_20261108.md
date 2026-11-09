# FCOS分辨率、复核开销与高分辨率训练

2026-11-08。固定六类：烟头、纸屑、落叶、碎石、塑料瓶、行人；行人不进入清扫类别。
本轮选用v4第8轮权重，保持原始框和验证划分，比较整图分辨率，再测二次复核的收益。

## 固定验证结果

下表每行都是同一个完整配方，在相同166张val上测量。输入始终保持长宽比、左上补齐，
每张图只调用一次FCOS；复核使用原图中的真实预测框，内部烟/纸/其他三分类。
各项已用COCOeval复核。最终测试仍封存。

| 输入 | 复核 | 烟头AP50 | 纸屑AP50 | 塑料瓶AP50 |
|---|---|---:|---:|---:|
| 896 | 无 | 18.618% | 37.301% | 64.529% |
| 896 | 浮点v4骨干复核 | 23.846% | 37.535% | 64.529% |
| 1280 | 无 | 33.684% | 34.850% | 69.515% |
| 1280 | 浮点v4骨干复核 | 35.738% | 41.854% | 69.515% |
| 1536 | 无 | 36.448% | 30.862% | 70.378% |
| 1536 | 浮点v4骨干复核 | 39.054% | 41.824% | 70.378% |
| 1280 | 加材质区域后的浮点复核 | 35.822% | 42.016% | 69.515% |

提高分辨率有助于烟头小目标，纸屑需要同时改善类别混淆。仅把896改大并没有使两类达到70%。
复核只调整烟/纸分数，其他四类预测逐项保持各自检测器原结果。1280/1536的浮点耗时
来自并发开发主机，J6M性能以新HBM上板测量为准。

证据均位于`runtime/fcos_goal_20261108`：

- `v4_full_resolution_v2/size_{896,1280,1536}`：预测、实际源图SHA、预处理张量SHA和COCO。
- `refiner_v4_on_full1280`、`refiner_v4_on_full1536`：真实候选复核及COCO。
- `resolution_decoder_change/full896_control.json`：896的166张预测与原参考完全相同。

## 已完成的J6M复核段验证

224输入复核模型已生成9534984字节HBM，SHA-256
`4623926f2ae17076db2d8ae9f786d0dbc4d78edb790a4f50dc17276bc4d3b355`。
实际编译元数据显示一个BPU子图、两路NV12平面输入、一个三分类logit输出。
用166张val中5404个浮点v4预测框重建相同NV12，上J6M实测单ROI任务P95为0.7564225ms。
复核量化后烟/纸AP50为22.433%/41.027%，相对浮点23.846%/37.535%，
烟下降1.413个百分点、纸上升3.492个百分点。概率argmax一致率80.64%，
说明量化输出仍有明显数值差异；保持原始logit、概率和逐ROI结果供后续优化。

候选框全部复核时，逐图任务累计P95为68.0842ms。新`evaluate_refiner_budget.py`
在相同预测上比较20种阈值/数量预算，其他四类保持相同：

| 原检测分数门槛 | 每图候选上限 | 烟/纸AP50 | 所选复核任务累计P95 |
|---|---:|---|---:|
| 0.05 | 8 | 21.121% / 38.051% | 5.808ms |
| 0.05 | 16 | 21.833% / 40.513% | 11.526ms |

累计时间是原先实际测得的逐ROI任务时间之和；裁剪、调度和整条检测链路需要另外测量。
此处FCOS框及其余四类来自浮点模型，复核段量化对照独立于整条BPU级联验收。
证据：`refiner_postcompile_v2`、`refiner_bpu_budget`。

## 1280导出、编译与输入绑定

`prepare_resolution_ptq.py`从实际v4权重重新导出，校准只用64张训练原始视图：
六类各8张、另16张已审核的非重点场景，不使用派生裁剪、车辆或留出图校准。
ONNX输入为规范化YUV444，编译器负责运行时NV12减128/除128。
三个真实训练输入的CUDA/ONNX最大差为.0001321/.0002089/.0001478。
24个空间Resize改成`scales=[1,1,2,2]`前后输出逐值相同；实际batch2与分别运行最大差.00002980。

首次准备因ONNX中间尺寸仍为符号而退出；改为观察实际ORT中间张量后再核对尺寸。
后续默认HMCT优化器在120.9395秒后报`corrupted size vs. prev_size`、返回134，未生成HBM。
新`ptq_v4_1280_skipopt`使用同一张已验证图，只跳过HMCT优化器，仍执行校准、量化和HBDK O1。
SDK未改。原失败输入、日志和`failure_note.json`保留。
10:59两次实际batch8校准遍历完成并保存PTQ ONNX；随后HBDK导出因无效Shape分支退出。
该模拟进程1551.951秒后返回0，实际没有HBM，原日志和退出码均保留；验收工具按产物存在性识别失败。
依输出依赖闭包复核，70个Shape全部不参与15个输出。新`prune_saved_ptq.py`移除968个无关节点，
保留1199个计算节点及权重、输入输出序列化逐字节相同；复用已经完成的64图校准和量化阈值。
新`compile_saved_ptq.py`直接续接官方HBMBuilder，11:09已实际成功导出HBIR并进入输入预处理/转换。
没有重做校准、修改SDK或改变有效计算。当前`compile_v4_1280_pruned`继续编译，板端验收尚待完成。

离线候选绑定和验证工具现从实际模型元数据记录输入边长；默认仍896。
九组实际图像/分辨率输入已验证NV12展开后与训练张量逐值相同。
生产启动配置与相机几何保持原样。

```bash
# 查看实际运行中的编译及其等待续接，不重复启动同一作业。
systemctl --user status autolabor-fcos-resolution1280-pruned-compile.service \
  autolabor-fcos-resolution1280-pruned-validation.service --no-pager
tail -n 15 validation/fcos_focus_20261108/v4_1280_pruned_compile.log
cat runtime/fcos_goal_20261108/v4_1280_pruned_postcompile/controller.json
```

## 高分辨率训练与数据

新增`train_resolution.py`，不修改当前运行的`train_native.py`。
在896下48次真实训练样本比较（有/无增强、8个来源、3个随机种子），图像、框、类别、
监督掩码、缩放和RNG状态与原legacy预处理完全相同。
1280下四次真实CUDA更新通过，覆盖六类和负图，损失/梯度有限，分配峰值8.888GB。
证据：`resolution_training_default_equivalence.json`、`resolution_training_smoke/run.json`。

当前v10强化裁剪在训，后续依次是复核20轮、fresh30轮、v12、v13、v14。
v14为1280、12轮、每轮1600图、批2、LR.00005，从固定v4初始化，使用v13训练数据。
这是高分辨率训练配方，不是只改变一个变量的数据消融。
每轮保存权重，其他四类AP50下降超过原基线3个百分点的候选不升级best。

v13数据为1523训练图2325框：128张TACO训练批次新场景下载完成，与1873个既有身份记录
做SHA/D4感知去重后，实际查看8页全图，接受113张、排除15张含不明白色物等场景。
新图仅监督烟/纸/塑料瓶缺席；叶/石/人保持未知，实际CUDA检查确认未知类梯度为零。
原GT及四个留出JSON逐字节不变。最终测试不用于这些选模和阈值实验。

```bash
systemctl --user status autolabor-fcos-hard-crop-train.service \
  autolabor-fcos-refiner-train.service autolabor-fcos-fresh-train.service \
  autolabor-fcos-local-review-train.service autolabor-fcos-natural-negative-train.service \
  autolabor-fcos-resolution1280-train.service --no-pager
cat runtime/fcos_goal_20261108/resolution_training_queue.json
tail -n 5 validation/fcos_focus_20261108/hard_crop_training.log
```

导航、Qt、相机和录包继续关闭。独立本车标注、实物材质核验和米制地面真值仍是实景验收所需数据。

## 纸材质区域补充实验

从[RealWaste作者仓库](https://github.com/sam-single/realwaste)固定提交
`156e8e9154eeb163df30fcfd767f55b19633bb06`，冻结按类别/连续20号文件的训练及留出角色，
只下载其中144张训练角色照片。逐文件Git blob与SHA校验通过，源图524×524。
[UCI原记录](https://archive.ics.uci.edu/dataset/908/realwaste)将它定义为材质分类数据；
本实验只把整张图作为复核分类区域，没有生成新的FCOS目标框或米制真值。
作者README的CC BY-NC-SA4.0声明及作者/论文归属保存在`realwaste_source/attribution.json`。
UCI页面显示的CC BY4.0也单独记录，实际图像来源为上述固定作者提交。

下载样本为64张Paper和各16张Plastic/Cardboard/Metal/Glass/Vegetation。
SHA/D4核对1986个已有/留出身份无重复；实际查看9页全图，接受51张明确纸材质区域、
76张其他材质区域，排除17张袋状包装/混合物/不明白片等样本。
审核是Codex对作者训练照片的任务筛选，保留逐图理由；独立实车真值仍需另行标注。

新`refiner_regions_realwaste`保留原2779条物体记录为严格前缀，加127条显式标记
`region_kind=whole_image_classification`、`gt_object_box=false`的分类区域，共2906条，
内部烟746/纸696/其他1464。原检测训练/四个留出JSON字节保持相同。
仅重新拟合冻结v4骨干的小线性头：复用原2779物体的已校验特征，另提取127区域三种上下文特征。
实际1280验证烟/纸AP50为35.822%/42.016%，相对35.738%/41.854%只小幅提升，
P85/R75仍未达到；其他四类原预测逐项不变。未改当前排队的20轮复核或主检测器训练数据。
证据：`realwaste_region_review`、`refiner_regions_realwaste`、`refiner_realwaste_on1280/coco.json`。

同轮重新搜索到的CigWasteNet，经SHA核对与早期`cigaux`归档完全相同，
1508张训练图均512×512、每图一个class0框，没有简介所述的class1对象。
该来源已在早期辅助实验中试过，不当作新增独立数据，不再重复加入真实场景队列。
核对证据为`cigwastenet_source/existing_source_identity.json`。
