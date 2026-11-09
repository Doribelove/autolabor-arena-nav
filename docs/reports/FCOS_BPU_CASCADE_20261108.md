# FCOS检测与候选复核的完整BPU链路实测

2026-11-08。本轮把两个已编译模型真正接在一起：第一阶段六类FCOS，第二阶段烟/纸/其他复核。
两个学习网络均由J6M BPU执行，CPU负责JPEG解码、等比例缩放、NV12、原图裁剪和输出解码。
输入来自已保存图像，导航、相机和录包保持关闭。

## 模型与像素一致性

这组基线使用已完成板验的v1六类896模型及冻结v4骨干的224复核模型。
1280版新检测器正在独立编译，本表不将其浮点分数与896板端延迟拼接。

| 项目 | 实际身份 |
|---|---|
| 主检测HBM | `c417ac0a5b4d38307610b6bdb65a15c81f6d796303e7528eedb86cd95b8b52c7` |
| 复核HBM | `4623926f2ae17076db2d8ae9f786d0dbc4d78edb790a4f50dc17276bc4d3b355` |
| 共享常驻执行库 | `f28f55288156b95236762dcf6b57c620bf8465b9961295485591bd9f672c1d23` |
| 实际运行库 | DNN 3.15.8 / HBRT 4.11.11 |
| 计算单元 | 两个模型分别一个BPU子图 |

新增`fcos_cascade_ops.py`为纯CPU几何与NV12适配，未在板端引入Torch网络。
其5404个实际裁剪输入与既有浮点复核参考逐字节相同；166个主检测输入的字节和XY比例也相同。
另外对1280/1536各166张验证输入重建，NV12展开后的FP32张量SHA与已有CUDA参考全部一致。
证据：`cascade_cpu_equivalence.json`、`cascade_high_resolution_equivalence.json`。

`cascade_v1_bpu_full_v2`实际处理166图、4353个量化FCOS候选。
第一阶段的全部框、类别、分数及NV12 SHA与原同模型单阶段板验逐项一致；
其他四类经过复核链路后原结果逐项不变。首次运行缺OpenCV、在加载模型前退出，失败日志保留；
使用既有板端OpenCV4.10依赖后完成整条链路，没有重装系统库或改变生产模型。

## 完整链路精度与量化损失

以下同一组166张固定val、相同模型权重，均复核全部烟/纸候选，COCO IoU=.5。
第二行使用真实量化检测框，再用浮点复核，隔离主检测量化导致的框/分数/裁剪变化。

| 主检测 | 复核 | 烟头AP50 | 纸屑AP50 |
|---|---|---:|---:|
| 浮点 | 浮点 | 22.178% | 45.068% |
| BPU | 浮点 | 19.605% | 42.387% |
| BPU | BPU | 20.330% | 40.066% |

完整量化链路相对完整浮点链路，烟下降1.848个百分点、纸下降5.003个百分点。
纸的损失分为主检测路径2.681个百分点、当前候选上的复核量化2.321个百分点。
瓶子仍下降4.114个百分点；当前精度不满足既定验收目标，保留作开发基线。
此前“固定浮点框的复核量化”结果仅覆盖其中一段，不能替代这次完整链路对照。

证据目录均在`runtime/fcos_goal_20261108`：

- `cascade_v1_float_full`：实际浮点主检测结果＋同一浮点复核网络。
- `cascade_v1_quant_main_float_roi`：真实量化主检测框＋浮点复核。
- `cascade_v1_bpu_full_v2`：两网络实际BPU执行及COCO结果。
- `cascade_v1_quantization_decomposition.json`：六类损失及第一阶段相同输入证明。

## 候选数量与速度的取舍

候选按主检测原分数排序，最多复核8个时，其余烟/纸候选不输出，其他四类保持原结果。
这会改变精度，单独列出对应结果。

| 完整BPU配方 | 烟/纸AP50 | 单图BPU任务累计P95 | 公共原图解码至输出P95 |
|---|---|---:|---:|
| 全部候选 | 20.330% / 40.066% | 59.484ms | 220.784ms |
| 每图最多8个 | 18.473% / 37.084% | 10.665ms | 116.448ms |

公共验证原图包含大尺寸照片，JPEG/PNG解码本身P95约78ms，不能把这组CPU耗时直接当作实车相机耗时。
上表的任务累计来自实际完整运行中两模型的设备调用，图像CPU处理时间另行保留。

## 保存四路图像的实际成组处理

进一步使用既有室外落叶/积水记录的32组完整四视图，共128张，按原四路接口JPEG94编码。
控制组和复核组的128张编码字节、主检测结果全部相同；控制组也同时驻留两个模型，关闭复核调用。
均采用一个CPU预处理线程并串行提交BPU任务。

| 配方 | 含输入等待的处理速度 | 四视图纯处理P95 | 每图BPU任务累计P95 |
|---|---:|---:|---:|
| 仅主检测控制组 | 11.219组/秒 | 91.893ms | 4.835ms |
| 主检测＋最多8个复核 | 7.273组/秒 | 147.103ms | 10.806ms |

把SSH启动、模型加载和预热也算进整次32组调用，复核组为5.175组/秒。
这些是保存输入的完整BPU处理测量；相机曝光同步、实时采集、TF和地图发布需要另测，
也没有用无标注四视图计算实车识别精度。
证据：`cascade_four_view_control`、`cascade_four_view_cap8/comparison.json`。

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 tools/fcos_selftest/validate_cascade_saved.py \
  --main-profile runtime/fcos_goal_20261108/six_normalized_o1_candidate/candidate_profile.json \
  --refiner-controller runtime/fcos_goal_20261108/refiner_postcompile_v2/controller.json \
  --four-view-inventory runtime/fcos_goal_20261108/vehicle_review/inventory.json \
  --maximum-rois 8 --output runtime/cascade_four_view_new
```

把四路输入参数换成`--data runtime/fcos_goal_20261108/data_v13_natural_negatives`，
即可对固定val做整链路COCO；使用新输出目录保留原证据。`--main-only`用于配对速度控制。

## 导航接口的分辨率适配

`surround/fcos_image.py`新增可选`input_size`，默认896；`bev_fcos_worker.py`根据实际张量绑定
和模型配置读取尺寸，并用于预处理、解码和输入形状元数据。原图坐标映射、相机标定和类别顺序不变。
166张真实输入验证了默认896与原实现的字节/比例相同，1280/1536另有332次输入核对。
更新后的真实J6M四路原协议再次处理32组128图，检测框、类别、分数与原结果全部相同，约10.56组/秒。
该复测主检测没有启用复核，也没有启用1280新模型。
证据：`runtime_resolution_adapter/pixel_equivalence.json`和`actual_protocol_comparison.json`。

原最终测试集继续封存。当前30轮完整检测器训练运行，1280新HBM编译运行；
后续优先提升完整方案的识别精度，再对选定方案做最终测试和实景米制定位验收。
