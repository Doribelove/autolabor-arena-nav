# FCOS候选框复核实验与J6M编译

2026-11-08。目标仍为烟头、纸屑各AP50≥70%，P≥85%/R≥75%，最终测试封存。
本报告为固定166张公开val的阶段结果，未将不同方案的最好单项拼成同一个模型成绩。

## 实际浮点结果

| 方案 | 烟头AP50 | 纸屑AP50 | 证据目录（runtime/fcos_goal_20261108） |
|---|---:|---:|---|
| v4整图原结果 | 18.618% | 37.301% | `v4_native_tiles/coco_full.json` |
| v4整图＋官方冻结骨干，2392物体 | 22.399% | 33.665% | `refiner_linear_full` |
| v4整图＋387个作者混淆物，2779物体 | 23.444% | 34.812% | `refiner_linear_confusers` |
| v4整图＋v4已训练骨干，2779物体 | 23.846% | 37.535% | `refiner_linear_v4_backbone` |
| v3原生分块＋首版官方骨干复核 | 49.211% | 26.557% | `refiner_linear_v3_tiles` |
| v3原生分块＋v4骨干复核 | 47.350% | 33.343% | `refiner_v4_on_v3_tiles` |
| v4整图1280＋v4骨干复核 | 35.738% | 41.854% | `refiner_v4_on_full1280` |
| v4整图1536＋v4骨干复核 | 39.054% | 41.824% | `refiner_v4_on_full1536` |

v3原生分块未复核时为47.315%/14.905%。表中复核均以真实FCOS框为输入，
用原始置信度乘同类的三分类概率；不按GT过滤、加框、改NMS或修改其他四类框。
所有方案均已用标准COCOeval核对，重点类P85/R75尚未同时满足。
整图v4训练骨干复核同时小幅改善两类，另保留原生分块的高召回研究方向；均未替换导航模型。

## 训练数据与模型

内部三类是烟、纸、其他；“其他”用于复核，不新增导航垃圾类别。导航仍是六类，行人不清扫。
2392个已有训练物体为烟746、纸645、其他1001。采用原任务GT及132个已审核作者非重点物体框，
不把无标注区域当空背景；派生图里的65个重复任务框和与重点目标相交的10个反例不再采样。

随后从相同训练父图的原始TACO全类标注及Road原始VOC增加387个已知非重点物体，
每类最多16个、每父图最多3个，包含48类包装袋/杯/盒/橘皮/香蕉皮等混淆物。
TACO的Unlabeled litter排除，已复核裁剪和已存在任务对象不重复加入，
与已知烟/纸框相交的候选排除。只读取已有train父图，未打开Road保留XML/图像。
`refiner_objects_confusers/manifest.json`逐物体保存父图SHA、作者类别、框、来源和排除统计。
48类各最大原生框的样图已看过；部分TACO框包含混合物或目标不清，该抽查不等于387框穷举真值确认。

模型复用HEAL官方FCOS的EfficientNet-B3骨干，最后384通道特征做全局池化和1×1三类卷积，
输入224×224原生方形上下文裁剪，物体比例保持、越界黑色补齐。共8224763参数。
固定骨干阶段取1.15/1.4/1.8三种训练上下文，只在CPU拟合小线性头，训练特征均来自CUDA。
训练均值/方差和分类权重折回最终卷积；实际折回误差约1.14e-5（首版）。
推理学习网络整体是ONNX，不在导航CPU运行学习特征。

## 20轮整网微调队列

新增`train_refiner.py`，从表中v4训练骨干的已拟合权重启动20轮/每轮1500物体/批16。
前2轮仅训练分类头，再开放骨干；LR头1e-4/骨干1e-6，BN统计冻结、DropConnect关闭，
FP32且TF32关闭。使用1.3～1.8上下文、中心±.1长边抖动、翻转及90度旋转、整数YUV轻微颜色增强。
同一批实际输入分别在更新前后比较损失，四步为：
.40390→.40129、.22849→.22703（头）；.27127→.15084、.22270→.11830（开放骨干）。
这些是训练数值检查，不是泛化精度结论；`refiner_training_smoke_v2/run.json`及日志保存。
首版开启随机深度且高骨干LR的两步检查也保留，不能用不同增强批次的损失直接断言优化发散。

当前v9已完成12轮，v10实际在训；之后为复核20轮→v11重新训练30轮→v12本机任务标签适配→v13自然反例→v14高分辨率。
此前只替换了仍无子进程的两个等待启动器，真实v9优化器未中断，
`queue_change_refiner_0918.json`保存前后PID/命令及原因。20轮在1/5/10/15/20轮评估真实固定val框，
初始化权重保留作best回退，最终测试不参与。

## J6M量化编译与验证准备

当前选用`refiner_linear_v4_backbone/fitted.pt`准备`ptq_refiner_v4`：
48个train ROI，每内部类16个，每父图≤2、每组≤4；不使用车辆留出或公开验证/测试图校准。
导出是规范化YUV444输入，运行时NV12由编译器执行减128/除128。
三张实际训练ROI上ONNX与CUDA最大logit差分别7.15e-7、9.54e-7、3.22e-6。
ONNX SHA `f4b5542f3364c9863d80baad616fe1edaf240ffae91d78118c17084112cb2299`。
实际OE3.9.1编译3448.017秒完成，生成9534984字节nash-m O1 HBM，
SHA `4623926f2ae17076db2d8ae9f786d0dbc4d78edb790a4f50dc17276bc4d3b355`。
元数据为一个BPU子图、两路NV12平面、一个F32[1,3]输出。
编译期间可选node-info诊断缺输入临时文件报错，主编译返回0；该诊断未视为通过。

实际166张val的5404个已测CUDA候选已重建为原始NV12：406726656字节，SHA
`8e319f0858c3ba3a238d86e3664821e65d1441da89293d77e0711532696d8f46`。
逐ROI保存输入SHA、原图SHA、图/框索引和原浮点概率；OpenCV/NumPy及裁剪源码与浮点参考严格匹配。
首个`refiner_postcompile`因板端Python找不到NumPy而在推理前退出；补充既有vendor路径，
`refiner_postcompile_v2`已用真实TensorEngine和5404个相同ROI完成上板，流式输入未在板端存400MB。
单ROI任务P95 .7564225ms；逐图全部复核任务累计P95 68.0842ms。
烟/纸AP50浮点23.846%/37.535%→BPU22.433%/41.027%，其余四类预测逐项不变。
概率argmax一致率80.64%，输出数值差异仍需跟踪。不同候选预算的完整20组COCO结果在
`refiner_bpu_budget`，分辨率与累计任务耗时说明见[后续实验](FCOS_RESOLUTION_20261108.md)。

此对照隔离的是复核段量化：FCOS框仍为浮点v4，其他四类保持原浮点结果。
因此不当作整条BPU级联、四路吞吐、采集到地图延迟或实车定位验收。
效果合适后还需将胜出的FCOS权重一并编译，评估实际完整级联预算和精度。

```bash
# 实际板端验证准备：使用新输出目录，不覆盖既有证据。
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/prepare_refiner_ptq.py \
  --manifest runtime/fcos_goal_20261108/refiner_objects_confusers/manifest.json \
  --checkpoint runtime/fcos_goal_20261108/refiner_linear_v4_backbone/fitted.pt \
  --source runtime/fcos_selftest_20261107/Heal-main --output runtime/refiner_ptq_new
# 已启动的实际模型用以下命令查看，不重复启动编译：
tail -n 15 validation/fcos_focus_20261108/ptq_refiner_compile.log
systemctl --user status autolabor-fcos-center-train.service \
  autolabor-fcos-hard-crop-train.service autolabor-fcos-refiner-train.service \
  autolabor-fcos-fresh-train.service autolabor-fcos-local-review-train.service --no-pager
```

## 已退出的原v1偏置实验

`ptq_bias8_isolated`实际4191.28秒返回1；前37次逐层调用完成，第38次（index37）
在新Box64/ORT子进程报`free(): invalid next size (normal)`并返回-6，父任务与等待续接均failed，
没有HBM。失败位置为骨干block12 project Conv，147节点前缀，子进程实际18.83秒退出。
原临时前缀随异常清理，未保留当时已校正模型；完整日志/输入/源码和逐层结果仍在。
`failure_note.json`记录实际范围，尚无根因结论，不把此错误归为J6M BPU故障。
暂不重复相同完整作业；后续优先对最终胜出权重选择可验证的量化方案。

## 新自然场景反例准备

已找到本机完整TACO原作者1500图元数据，原主训练主要来自烟、纸、瓶目标子包，已存在部分无映射目标的负样本。
从已有train批次中发现604个不含任何已标烟/纸/塑料瓶及Unlabeled litter的其他垃圾场景，
按固定哈希和每批16张选择128张，已全部下载。SHA/D4与1873个身份参考核对后没有近重复；
实际查看8页全图，接受113张、排除15张不明白物/混合物等场景。
新`data_v13_natural_negatives`为1523图2325框，原任务GT和四个留出JSON保持字节相同；
新图只监督烟/纸/塑料瓶缺席。两批实际CUDA检查通过，未知叶/石/人梯度为零。
v13已排队在v12后训练8轮/1200样本/LR.00005。
原元数据有重复annotation ID309/4040，来源包还增加images/前缀并修正边界/唯一ID；
首次严格ID检查退出后保留日志，改为核对原作者对象内容多重集合，真实对象未被字典覆盖。
下载优先作者地址，403时使用固定Hugging Face镜像提交
`bfac5b10c53ae66922a252bd00a4eacb95a43591`；标签始终来自原作者元数据，不用镜像重排类别ID。
来源：[TACO作者项目](https://github.com/pedropro/TACO)、
[镜像](https://huggingface.co/datasets/pictograph/taco)。原图和固定评估文件保持。
