# 自测六类 FCOS / J6M BPU

2026-11-09当前版本：实物定向第2轮的六类FCOS HBM已部署J6M并更新正式profile。
只识别前视ZED左目RGB，左/右/后ISX仅参与BEV和Qt预览；行人不进入清扫候选。
入口`config/bev_detector.json`为`fcos_selftest_bpu`、`detection_cameras=["front"]`，
模型与各类阈值在`config/selftest_fcos.json`。实际32组保存画面前视BPU协议和四路预览结构检查通过。
用户已确认当前效果足够，停止额外训练/优化；Qt、导航、相机和录包保持关闭。
完整模型身份、实测及复现命令见[当前采用版本](FCOS_VEHICLE_TARGET_TRAINING_20261108.md)。
下文为此前开发过程，旧COCO80默认和四路均识别等描述不代表当前配置。

2026-11-07，用户确定只做：烟头 cigarette、纸屑 paper、落叶 leaf、碎石 stone、
瓶子 bottle、行人 person。前五类为垃圾；行人单独显示，不进入清扫候选。
用户现已提供 `/home/slam/Downloads/dpx` 的五个 COCO 压缩包，任务恢复。
首轮 20 轮训练及导出已完成，耗时 3846.18 秒；第 17 轮最佳，验证 mAP50=0.689301。
最终 ONNX、96 张训练集校准输入及候选编译配置已保存到
`runtime/fcos_selftest_20261107/export_final`，三图/15 输出对照最大差 0.00013924。
首个六类 nash-m HBM 已完成编译及 J6M 实测，166张验证图上BPU任务P95为13.13ms。
纸屑/碎石/瓶子量化AP50分别下降约4.00/5.11/2.98个百分点。检测头16位对照未改善，
全局INT8校准搜索、局部投影16位及128图校准均未通过精度目标；编译器归一化方案
任务P95为12.36ms，纸屑量化损失仍为2.27个百分点。保存四视图原实测6.28Hz，
同归一化HBM的CPU预处理4线程候选实测7.93Hz。现继续bias8、后视遮罩校准和O1编译；
原O2作业达到时限退出，没有该方案性能结果。
生产配置仍为原 COCO80 person/bottle 基线，候选仅在私有目录验证。
导航、Qt 与相机保持用户关闭后的状态，训练不自动启动导航或清扫。

2026-11-08 当前训练：v4已完成12轮，验证选择分数.48979高于v1 .47612；
v5已在1038张纯实拍图上完成12轮3971.51秒，未超v4最佳；P2亦完成12轮5440.64秒，未胜出。
新增SALSA数据经过来源框与
类别范围审查，v7数据1161图1963框，已完成12轮4179.63秒，未超原最佳；v8已正式开训。
新增框为209烟头、10纸屑，另有58张无正目标的纸类反例；
v8纸屑为1247图2239框，v9中心竞争类监督和v10强化裁剪（1389图2304框）继续排队；
详见[本轮数据审查](reports/FCOS_DATA_REVIEW_20261108.md)。最终test继续封存。
本文件下方保留来源与早期实验记录；最新状态见[长期目标与进展](FCOS_OPTIMIZATION_GOAL.md)，
板端数据与命令见[六类BPU基线验证](reports/FCOS_BPU_VALIDATION_20261108.md)。

## 白纸屑与黄色烟头优化（2026-11-08）

用户要求网上找数据继续优化这两类。已获取并核对：

- [CigWasteNet 来源仓库](https://github.com/KabirAhmad4/Intelligent-Cigarette-Butt-Detection-and-Localization-Using-YOLOv8-Detection)，
  固定提交 `7e633c9b8a1d174b1606518524c37e88945a8220`，ZIP SHA-256
  `94f6ea31a64de02551416ab7eb51d3c47c3b481e031a5f1a79ce7ff6c923a888`，159367524 字节。
  实查 2000 图，每图恰一个 class 0 OBB，未见 class 1，与 README 部分统计不一致。
  来源 LICENSE 为 MIT；其独立实拍/场景来源未核实。仅从原 train 划分选 800 图作辅助，
  不用该来源声称实车精度。OBB 四角转为轴对齐框，保留黄色/白色滤嘴等外观。
- [CLICK Trash v2](https://data.mendeley.com/datasets/htcvvz6fm2/2)，CC BY 4.0。
  从公开 5.57GB ZIP 用 HTTP Range 取 218 张需要的图片和三份多类 COCO 标注，逐成员
  校验 ZIP CRC 并记录 SHA-256；没有宣称完整 ZIP 的 SHA 已校验。下载约 912.64MB，
  此为最终分段下载运行的网络字节，先前尝试的下载量另在日志中。
  train 取 180 图、200 个 Crumbled Paper 框及同图 33 个塑料瓶框；其中 51 图没有本任务
  正目标，用塑料袋、纸杯、锡纸等作纸屑反例。该来源 val/test 各取 19 图单独保留。

合并后训练集 **1682 图、2414 框**。旧 val=166/test=122 的 JSON 字节完全一致，图片以
硬链接保留原内容。对新增数据检查文件 SHA 及与留出集的 pHash/dHash，未发现重复；
不把感知哈希检查等同于已证明场景/物体独立。未新增垃圾类别，行人仍独立且不进入清扫候选。

误报切图显示原模型会把部分瓶子判为烟头、白塑料袋判为纸屑。新一轮：

1. 从 v1 最佳权重续训，12 轮，每轮重采样 1200 图，batch=2，AdamW 基础 LR=0.0001。
   烟头/纸屑采样优先级各 3，其他各 1；烟头辅助来源每图系数 0.2，并在类内归一化，
   避免辅助图数量压过原来源。保留其他四类及背景样本。
2. 重点类别以 70% 概率按目标尺寸裁剪原图，使短边约 16～48 网络像素；其余延续 40%
   裁剪，保持 896 输入、原 FCOS 结构和 15 输出。推理图接口没有因训练改动发生变化。
3. 对已匹配的真实标注正点，六类均监督，抑制同一位置的错误类别；未标注背景继续只监督
   该来源已知类别。实际 FCOS target + FocalLoss 梯度检查通过：真实类别上升、其他类别
   下降、未知背景梯度为零。此选项仅 `--focus` 启用，旧模式可复现。
4. 用原验证集选择权重，分数为 `0.5 × 六类 mAP50 + 0.5 × 烟头/纸屑平均 AP50`，
   同时记录每类精确率/召回率和 CLICK 独立验证结果。初始 v1 权重也作为候选保存，
   不把一次较差的续训结果无条件覆盖它。模型选择不使用测试集。

新数据两类、其他四类及无正目标样本的4次前向/反向更新检查通过。上述v2已完成12轮，
没有超过v1；结果保留在`runtime/fcos_focus_20261108/train_v2`。
建立长期目标后，原`autolabor-fcos-focus-finish.service`和等待导出服务均已停止，
未执行最终测试集对比。当前继续按验证集迭代，最终测试保留到方案确定后。

```bash
systemctl --user status autolabor-fcos-road-train.service autolabor-fcos-p2-train.service --no-pager
tail -f validation/fcos_focus_20261108/road_training.log
cat runtime/fcos_goal_20261108/train_v5_road_real/run.json
```

数据清单、来源许可、标注预览在 `runtime/fcos_focus_20261108`。证据在
`validation/fcos_focus_20261108`，包括去重/分组检查、误报切图和损失检查。

### 已实测的分块对照（仍为 v1 权重）

同一 166 图验证集，整图 + 四块 60% 宽高的重叠裁剪；只合并烟头/纸屑，其他类别保留
原整图检测，框坐标恢复到原图后逐类 NMS。使用同一 896 模型，CPU 准备裁剪，未来可复用
BPU 推理；当前只是 CUDA 离线对照，5 次推理开销还没有 J6M HBM 实测。

| 指标 | 整图 | 整图 + 分块 |
|---|---:|---:|
| 烟头 AP50 | 14.68% | 31.45% |
| 烟头召回率（置信度 0.4） | 31.18% | 59.14% |
| 烟头精确率（置信度 0.4） | 23.77% | 17.46% |
| 纸屑 AP50 | 37.90% | 36.31% |

分块提高烟头检出，同时增加误报；未据此直接启用生产分块或降低阈值。新训练是否改善
两类识别，以训练结束后的固定测试集对照为准。

## 本轮数据和训练

合并 TACO 三个子集时按来源图像 ID 与 SHA-256 去重，合并同图标注；109 次重复引用
已消除，64 张 EXIF 旋转图已在私有副本转正。加上 Penn-Fudan 行人数据，共 990 张、
2012 个目标框，训练/验证/测试分别 702/166/122 张。原压缩包不改写。

| 类别 | 训练框 | 验证框 | 测试框 |
|---|---:|---:|---:|
| 烟头 | 479 | 93 | 95 |
| 纸屑 | 104 | 16 | 39 |
| 落叶 | 127 | 28 | 36 |
| 碎石 | 169 | 47 | 21 |
| 塑料饮料瓶 | 188 | 109 | 38 |
| 行人 | 314 | 78 | 31 |

瓶类采用 TACO 的 Other plastic bottle、Clear plastic bottle；包内 104 个玻璃瓶框
不作为本次任务正样本。行人只作独立识别类，保持不进入垃圾清扫候选。

TACO 按 batch、FOD-A 按连续编号块、Penn 按连续编号块划分，RoadGarbage 保留原测试集。
分组和文件哈希无跨集合重复；来源没有完整的场景/物体身份，所以不宣称物体级完全独立。
落叶仅 30 张原图，主要为蓝色室内地面；碎石来自机场跑道，需本车实景补充验证。
烟头整图缩放至 896 后有 348/667 个框短边不足 8 像素，因此训练含 40% 原图裁剪、
水平翻转、轻度亮度/饱和度扰动。验证/测试只做固定缩放补边，不做随机增强。

不同来源只监督已标注类别：TACO 监督烟头/纸/塑料瓶，RoadGarbage 监督纸/落叶，
FOD-A 监督碎石，Penn 监督行人。损失掩膜按 HEAL target 的 batch-major 展平顺序构建，
实测未标注类别梯度为零，已标注类别有梯度，避免把缺标类别误作负样本。

训练使用 HEAL 原始 EfficientNet-B3、BiFPN、FCOSHead、DynamicFcosTarget 与损失函数。
ARM CUDA 环境只导入实际 FCOS 依赖，绕开无关量化 attention 包初始化；不伪造 Horizon 插件。
预训练模型只更换分类输出层，瓶子/行人分别迁移 COCO 39/0 通道，其他四类学习新通道。
小 batch 固定 BN 统计量；初次 FP16 检查出现非有限梯度，正式训练使用已验证的 FP32。
六类代表样本的 6 次实际前向/反向/参数更新通过，GPU 峰值约 4.51GB。
这说明训练链路可运行，不代表六类准确率或 BPU 量化精度达标。

输入训练契约为与现有板端输入同源的 OpenCV I420/NV12 平面，最近邻扩展 UV 后
`(YUV-128)/128`。导出 ONNX 接受原值 YUV444，归一化在图内；编译后的 NV12 转换、
真实张量布局与浮点/BPU 一致性仍须实际对照，不能直接替换现有常驻库的 80 类绑定。

已用第 1 轮权重验证导出：3 张来自不同来源的训练图片、15 个输出张量，对照实际
CUDA FP32（禁用 TF32）与 ONNX Runtime CPU，最大绝对差约 0.000457；产物在
`runtime/fcos_selftest_20261107/export_verified`。这次同时准备了 24 张校准输入，未编译 HBM。
当前 ARM PyTorch CPU 对相同权重产生 NaN，CUDA 输出有限；因此导出与浮点数值对照采用
训练所用的 CUDA 后端。开启 TF32 时回归张量差最大约 0.176，关闭后降至上述量级，
这属于浮点后端对照，不能当作 BPU 量化误差。原始失败和通过日志均保留。

```bash
cd /home/slam/robot_j6m_ws_conbine
# 重建相同数据（保留来源压缩包）：
python3 tools/fcos_selftest/prepare_dpx.py
# 查看当前真实训练进程、日志和每轮验证：
systemctl --user status autolabor-fcos-selftest-train.service --no-pager
systemctl --user status autolabor-fcos-selftest-export.service --no-pager
tail -f validation/fcos_selftest_dpx_20261107/training.log
cat runtime/fcos_selftest_20261107/train_v1/run.json
# 新开一次独立训练；不要与当前任务重复启动，也不要覆盖 train_v1：
PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  OPENBLAS_NUM_THREADS=2 /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/train_native.py --output runtime/fcos_selftest_20261107/train_v2 --epochs 20
# 若要手动再导出一次；每次使用新目录，已有自动任务写 export_final：
PYTHONPATH="$PWD/runtime/fcos_selftest_20261107/python:$PWD/tools/fcos_selftest" \
  OPENBLAS_NUM_THREADS=2 /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/export_native.py \
  --checkpoint runtime/fcos_selftest_20261107/train_v1/best.pt \
  --output runtime/fcos_selftest_20261107/export_v1
```

数据、标注预览：`runtime/fcos_selftest_20261107/data/selftest6/`；
训练日志、源包哈希、检查记录：`validation/fcos_selftest_dpx_20261107/`。
验证指标只在每个来源已标注的类别上计算，公共数据结果不能替代自测场地六类实测。
量化校准只选训练集图片，不使用验证或测试图。导出命令不表示量化编译或部署已完成。

## 当前完整导航

`config/bev_detector.json` 当前选择 `fcos_selftest_bpu`。现有官方 COCO80 HBM 在
启动后在 J6M BPU_CORE_0 常驻运行，四路原始图像识别后使用原 BEV 地面投影、融合和 Qt 接口。
当前只输出 person / bottle，只有 bottle 进入清扫候选；这不是已训练的六类模型。
后视车体遮挡掩膜保持。普通导航、地图、局部规划、底盘状态未改变。

模型 SHA-256：`1daacc7dfde181b65872c47f4fe5db84fd31f19d3ad56aa1fa1d902bb5ffd7fa`。
已与 [官方模型仓库](https://huggingface.co/OpenExplorer/fcos_efficientnetb3) 的模型文件校验值核对。
原 CUDA YOLO 权重保留。识别接口沿用 18884，完整导航下次启动也使用上述配置。

```bash
bash scripts/bev_perception.sh status
# 需要恢复原识别时，仅切换可选识别服务：
BEV_DETECTOR_BACKEND=cuda bash scripts/bev_perception.sh start
```

上面的环境变量仅对该次启动有效；默认后端由 `config/bev_detector.json` 指定。

源码包 `/home/slam/Downloads/Heal-main (1).zip` SHA-256 为
`7177dbfef7939dcede09b8062e847d61b3cfdc5003e009ce7fc6fdef7f9e0cc9`，版本 0.14.0。
私有副本在 `runtime/fcos_selftest_20261107/Heal-main`。新 NumPy 解码器按包内源码实现
位置 top-K、ReLU 回归距离、分类与中心度乘积开方及逐类 NMS。直接提取并执行原 HEAL
Torch 解码方法，与 5 类/80 类各两个随机案例对照通过，最大坐标差约 0.000031 像素；
另验证负距离及任务类别过滤。此项不代表完整训练前处理或实际识别精度验收。

12 次板端单图推理耗时约 4.2～4.6ms，实时四路含传输与 CPU 后处理约 3.4fps（当次快照）。
实采四路探测中未出现检测框，因此没有本轮垃圾定位精度或三类识别通过结果。
证据在 `validation/fcos_selftest_20261107/`。导航与相机保持运行，助手没有发清扫或运动命令。

## 数据准备

优先 COCO JSON：原始图片及对应 JSON，框为原图像素坐标。YOLO 检测格式也可，需完整
`images/`、`labels/` 和 `data.yaml`。分割多边形可以转换成检测框。仅有分类文件夹、模型
权重或画了框的展示图不能替代框标注文件。

| 类别 | 样本要求 | 已查来源 |
|---|---|---|
| cigarette | 地面烟头，含小尺寸及不同光照 | [TACO](https://github.com/pedropro/TACO) |
| paper | 散落纸片、揉皱纸、纸巾 | TACO 的 Normal paper、Tissues、Wrapping paper、Magazine paper |
| leaf | 硬质地面上的真实落叶，单片为主 | [Fallen Leaves v4](https://universe.roboflow.com/toxic-plants/fallen-leaves-tph84/dataset/4)，105 张，下载需要登录 |
| stone | 清扫场地的小碎石，尺寸、视距接近实际测试物料 | 已查岩石挖掘数据尺度偏大，仍需适合小碎石的标注图片 |
| bottle | 地面饮料/矿泉水塑料瓶，横放、直立、压扁 | TACO 的 Clear plastic bottle、Other plastic bottle |
| person | 行人全身、局部遮挡、不同距离 | [Penn-Fudan](https://www.cis.upenn.edu/~jshi/ped_html/) |

首版建议每类 200～500 张有差异的原图，数量是训练准备建议，不是比赛门槛。
保留空地、阴影和车体等负样本；同一张图中的六类目标要完整标注。
连续视频帧和同一原图的增强版本应放在同一数据划分，避免训练/验证泄漏。
公开数据用于预训练，最终还需本车四路相机的实景样本检查尺度、镜头与地面视角差异。

已下载到 `runtime/fcos_selftest_20261107/` 的内容：TACO 原始标注及部分镜像图片、
Penn-Fudan 完整 170 图数据包、部分岩石候选数据、官方浮点权重（SHA-256 校验通过）。
下载清单保留每文件结果，未完成项没有记成成功。TACO 部分图像带 EXIF 旋转，原始标注
对应旋转后的尺寸，后续转换需要 `ImageOps.exif_transpose`；当前尺寸检查拒绝了这些图，
不可直接忽略该差异训练。网络 SSL 错误的条目需要重试。

`tools/fcos_selftest/prepare_heal.py` 已在私有副本生成 `configs/fcos_selftest6`，
同时修改分类头、目标分配、背景标签、损失与解码器的类别数为 6，NASH_M 目标保持。
该 HEAL 配置只完成生成与语法检查；本轮已通过 `train_native.py` 在本机运行实际浮点模块，
具体进度见文档上方。依赖放在本任务私有 `python/` 目录，没有修改系统或原 YOLO/Qwen 环境。
