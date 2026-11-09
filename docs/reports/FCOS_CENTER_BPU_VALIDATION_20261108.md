# 已训练小目标中心分支的18路BPU验证

2026-11-08。原六类FCOS保持五级分类、距离回归、中心度共15路输出；
增加已训练的stride4中心热图、格内偏移、对数宽高三路输出。
该分支补充烟头和纸屑的小目标候选，后续六类复核仍可将同一候选归为唯一类别。

## 模型和输入

浮点模型来自`train_v4_legacy_crops/best.pt`和`train_center_aux_giou/best.pt`，
后者是实际训练选择的epoch5。没有使用旧的两帧记忆试验权重。
完整ONNX为`ptq_trained_center1280/export/fcos_center6.onnx`，SHA-256：
`df08d3bf25d8efb7cb6a16ec87d907e0818cf721d3ce387393cf501df680d7db`。

输入1280×1280，训练/浮点端使用`(YUV444-128)/128`，运行端为NV12的Y/UV两平面。
64张原训练图用于量化校准；固定166张val只用于验证。最终test没有打开评分。
主检测15路输出保持原stride8/16/32/64/128；辅助三路为：

| 输出名 | 导出NCHW形状 | 含义 |
|---|---|---|
| `small_heatmap_s4` | 1×2×320×320 | 烟头/纸屑中心logit |
| `small_offset_s4` | 1×4×320×320 | 两类各自的格内x/y偏移 |
| `small_log_size_s4` | 1×4×320×320 | 两类各自的对数宽高 |

`fcos_center_tensor.py`根据实际输出名识别辅助三路，将其余15路交给原`FcosBinding`。
支持输出重新排序及NCHW/NHWC布局，读取真实元数据，不假定输出缓冲区的排列。
原生产15路绑定和解码文件没有修改。

## 已完成的验证

`probe_center_board_decoder.py`核对缓存对应的epoch05和已选best权重逐项完全一致，
随后在全部166张真实CUDA缓存输出上，比较原Torch解码与仅依赖NumPy的板端CPU解码。
原3×3中心峰值筛选、sigmoid、格内坐标、指数尺寸、有效图像区域及160像素范围保持。
非重点四类保留主检测结果，烟/纸继续使用原IoU0.6合并规则。

实际结果：

- 166张全部通过，最大分数差`5.960464477539063e-08`，最大框坐标差`0`像素。
- 合并后的完整评估结果逐项相同，烟/纸AP50为34.698%/34.969%。
- 使用真实缓存张量构造反序、交替布局的绑定检查，主15路及辅助3路还原逐项相同。
- 保存的全部166帧NV12重新展开、归一化后，逐帧字节SHA与原中心分支输入完全一致；
  原图SHA、顺序、固定val标注SHA也一致。
- 解码对照用时22.495秒。这是开发验证耗时，不是单帧板端时延。

证据为`runtime/fcos_goal_20261108/center_board_decoder_probe/run.json`、
`predictions.json`和`nv12_preflight.json`。绑定检查使用模拟元数据；
这些结果不代表18路HBM的实际元数据、量化精度或板端速度。

## 编译后的自动流程

`autolabor-fcos-trained-center-validation.service`已启动，
等待同一个真实`autolabor-fcos-trained-center-compile.service`完成，不重启慢编译。
随后`validate_trained_center_bpu.py`执行：

1. 检查编译进程的终态、报告和非空HBM，通过匹配的HBDK读取实际张量和计算单元。
2. 检查原166帧NV12/浮点权重/验证集身份，核对已通过的CPU解码源码未变。
3. 上传到独立J6M目录，核对HBM及已有张量执行库SHA。
4. 使用原常驻模型加载、内存分配和任务提交接口，实际运行全部166帧。
5. 保存全量预测、逐帧任务/复制/解码时延、两个原始张量样本及标准COCO对照。

结果目录为`runtime/fcos_goal_20261108/trained_center_postcompile/`。
独立离线板验会串行使用现有板端测量资源，导航没有新增检查或运行依赖。
最终报告分别列出模型任务P95、解码P95、保存输入的推理加解码P95。
该步骤仍未覆盖ROI复核、四路实时吞吐、采集至地图延迟或本车米制定位。

复现解码对照时使用新目录：

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/probe_center_board_decoder.py \
  --output runtime/reproduce_center_decoder
```

复现保存输入的完整板验（需要同一编译产物、实际J6M连接和已核对的缓存）：

```bash
PYTHONPATH=runtime/fcos_selftest_20261107/python:tools/fcos_selftest \
  /home/slam/robot_ws/.venv/fod_yolo/bin/python3 \
  tools/fcos_selftest/validate_trained_center_bpu.py \
  --output runtime/reproduce_center_bpu_validation
```

当前自动作业已排队，无需重复启动。本文记录的已测量项目限于上面的浮点/CPU对照，
18路HBM的最终精度与速度以真实`comparison.json`为准。
