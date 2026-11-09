# 环视 BEV 识别与导航调参合并版

目录 `/home/slam/robot_j6m_ws_conbine`，当前分支 `1027`。
本目录是独立 Git 仓库，两个来源的源码快照和合并记录均在本仓库保存，原目录保留。

[2026-11-09备份及当前模型文件](docs/BACKUP_20261109.md)：包含已部署的六类FCOS权重、ONNX、HBM和匹配BPU绑定，可用`python3 tools/reproduction.py verify`核对。

AI 开发必须遵守 [开发约束](DEVELOPMENT_CONSTRAINTS.md)，不得自行增加影响正常导航的运行限制。

**当前识别配置（2026-11-09）**：前视 ZED 左目 RGB → 六类 FCOS（J6M BPU）→ 地面二维定位 → BEV 标点及逐点清扫。
左、右、后三路 ISX 只参与环视 BEV 拼接和 Qt 预览，不送入检测模型、不产生清扫目标。
类别为烟头、纸屑、落叶、碎石、水瓶、行人；行人不作为垃圾。
现场雨伞误报后，碎石运行阈值已提高到60%；其余类别沿用原各类阈值。
当前采用实物定向训练第2轮的1280输入 HBM，`config/selftest_fcos.json` 已切换；
`config/bev_detector.json` 设置 `fcos_selftest_bpu`、`detection_cameras=["front"]`。
本批104张验证图的原始NV12 BPU五类平均AP50为91.45%，实际JPEG协议分别为100%、99.31%、79.20%、97.72%、84.09%。
32组保存实车画面的前视单路BPU协议、地面投影及四路预览结构检查通过；尚未启动本轮实车测试。
用户确认效果足够，停止继续训练和指标优化；旧模型、原识别配置备份均保留。
权重、ONNX、HBM及当前配置固定在`runtime/fcos_goal_20261108/selected_vehicle_best`，该目录不随源码Git提交。
完整导航下次正常启动会采用这版；本次未启动Qt、相机、导航或录包。
完整记录见[本批实物定向训练及部署](docs/FCOS_VEHICLE_TARGET_TRAINING_20261108.md)。
2026-11-09 11:28已按用户要求关闭完整导航、Qt、BPU识别、BEV和四路采集；模型和碎石60%阈值保留。
此前实际启动已确认前视六类BPU、四路BEV和Qt视觉页实时更新，约5fps；
当次雷达/底盘无反馈，定位等待初值，不代表行驶已就绪，未开始清扫或录包。
J6M的`/map`空间已满，新会话和原样复制的调参文件改放`/userdata/conbine_navigation`，
ISX采集运行文件原样复制至`/userdata/conbine_camera/surround_recalibrated_20261101`；地图与标定内容不变。
相机服务由宿主机启动，避开导航隔离环境无法连接用户systemd总线的问题；普通导航不等待视觉就绪。
下方进展日志为历史记录；日常启动命令见“当前使用说明”。

20:25按用户新提供的已标注实物启动独立定向训练，旧暂停队列不恢复。
新406张训练图1509框，合并后2045图3965框；本批104张val单独评估，152张test保留。
首轮本批五类平均AP50从67.59%到91.69%，落叶15.53%→82.46%、碎石44.55%→95.25%。
纸屑及原公开烟头有下降，第一轮权重保留但未选最终模型，12轮训练继续。
后续私有J6M量化和双验证集板验已排队，尚未生产切换。
数据、前后对照及命令见[本批实物定向训练](docs/FCOS_VEHICLE_TARGET_TRAINING_20261108.md)。
以下19:48暂停及更早训练描述为历史记录。

19:48按用户要求暂停训练及后续自动续训，5个训练/队列服务均已停止；权重和完成的第4轮检查点保留。
原O1编译继续收尾，不自动恢复训练。当前六类推荐浮点方案为`six_box1280`，
四个权重路径/SHA及原166图COCO报告固定在`runtime/fcos_goal_20261108/selected_best/manifest.json`。
以下训练中描述为暂停前历史状态。

896检测器O1任务P95为4.82ms；两模型每图最多复核8个候选时，保存四视图实测7.27组/秒，
每图BPU任务累计P95为10.81ms。这组完整BPU配方的烟/纸AP50为18.47%/37.08%；
完整量化精度仍未达目标，当前默认后端保持原COCO80，六类候选仅在私有目录验证。
精度与延迟对应配方、输入身份和复现命令见[完整BPU链路实测](docs/reports/FCOS_BPU_CASCADE_20261108.md)。

浮点1536＋原复核方案的固定val烟/纸AP50为39.05%/41.82%；
1280＋GIoU中心辅助＋材质复核方案为37.52%/42.09%，是两套不同配方。
30轮重新初始化主检测训练已完成14768秒，未胜过原选择；
v12/v13已分别完成8轮3008/2746秒，均未超过原选择；v14的1280训练已开始，后续v15/v18/v20依次继续。
数据、各组COCO结果和训练入口见[误报与定位排查](docs/reports/FCOS_DATA_AND_LOCALIZATION_20261108.md)、
[小目标候选与框误差实验](docs/reports/FCOS_SMALL_CENTER_AUX_20261108.md)。

用户最新要求按六类互斥分类优化：分类头输出烟头、纸屑、落叶、碎石、瓶子、行人六路，
每个候选取唯一类别，行人保持非垃圾。清理后的训练数据为1614图2428框；
六类线性首版烟/纸AP50为37.21%/38.17%，非线性残差头按较弱重点类选择600步，结果38.37%/38.51%。
1280主检测及新六类头均已实际完成nash-m O1编译和J6M固定val板验；
主模型任务P95 8.08ms，六类头单ROI P95 .775ms，量化精度损失超标，均保持私有、未采用。
分类头16位对照已完成真实J6M板验，纸/石仍下降7.81/6.93个百分点，未采用；
带训练后中心辅助分支的18路模型O1继续编译。
实测数值和输入/转换排查见[新HBM实测与排查](docs/reports/FCOS_QUANTIZATION_DIAGNOSIS_20261108.md)。
当前候选在93个验证烟头中仅65个框达到IoU .5，重点继续改善候选和小目标框定位，
原残差框精修选择烟/纸39.24%/38.65%；追加浅层空间特征的配对纸屑下降，未采用。
另从同一已下载作者包筛出25张地面照片28个原作者烟头框，合并1639图2456框；
新图四步1280 CUDA检查通过，v20在v18之后续训，原训练和留出版本不改。
仅在已知正目标上增加六类交叉熵的v21训练已实际开始，使用1639图版本；
四次真实梯度检查及四步完整训练器集成通过；首轮尚未胜出，继续训练。
直接在解码端强制六类竞争损失纸屑和行人；原校准版本的64张训练图偏置修正也未改善整体精度，均不采用。
19:40进展：完整主检测复制共享参数存储的版本已完成166图真实J6M验证，
烟/纸AP50为32.33%/35.50%，瓶子67.14%；原共享版本分别31.45%/23.24%/34.32%。
对应原浮点33.68%/34.85%/69.51%，瓶子量化损失仍为2.38个百分点；
本版O0任务P95为26.99ms，暂不采用，同一已量化模型的O1优化编译继续。
完整分类塔同O0对照证实存储相关差异，但量化后只复制偏置的试验无效，具体转换环节仍未细分。
六类ROI模型改用官方默认校准后，真实11111裁剪的纸屑AP50为37.27%、碎石100%，
纸屑量化损失从8.08降到1.24个百分点，瓶子仍损失3.18个百分点。
原64个训练裁剪估计的固定均值修正已折入末层六个偏置，重新编译并完成实际11111裁剪J6M验证。
新HBM全部六类量化损失均小于2个百分点，烟/纸AP50为39.91%/36.82%，瓶子67.17%；
CNN、池化、六类残差头及补偿均在一个BPU子网，单ROI任务P95为1.013ms。
这部分使用固定浮点候选框，不能作为完整BPU检测链路成绩。
另新增1897个来自训练GT匹配候选框的裁剪，共9751个训练裁剪；
配对1200步头训练未满足其他类别保留要求，不采用。尾部16位实测也未通过。
v14/v21均完成4轮，尚未超过原保留方案；后续v15/v18/v20队列不变。
18路中心分支编译继续，解码准备见[中心分支板验准备](docs/reports/FCOS_CENTER_BPU_VALIDATION_20261108.md)。
原始证据、对应配方和复现命令见[量化排查报告](docs/reports/FCOS_QUANTIZATION_DIAGNOSIS_20261108.md)。
导航、Qt、相机和录包保持关闭，生产模型选择不变。
原图对比入口支持五套已测配方，含选中的六类框精修；两张已有val图的十次实际推理与参考一致。
用户新图片尚未收到，收到后先用于独立测试。
说明、结果与命令见[六类互斥分类与原图测试](docs/reports/FCOS_SIX_CLASS_REFINER_20261108.md)。
验收目标见[持续优化目标](docs/FCOS_OPTIMIZATION_GOAL.md)，历史基线及命令见
[六类 FCOS / J6M BPU](docs/FCOS_SELFTEST.md)。

**本地 Qwen 语义指令（2026-11-07）**：完整导航已接入本机 Qwen3-VL-8B，
将自然语言归类为查询、相对/地图导航、区域覆盖、BEV垃圾定点清扫和任务控制，
只输出现有 15 个工具的结构化计划。Qt 的 AI 页使用“解析导航指令”，
未开启 AI 控制时预览步骤；BEV清扫接入当前 `/bev_cleaner`。
配置、构建和复现说明见 [本地 Qwen 导航指令](docs/LOCAL_QWEN_NAVIGATION.md)。

**安卓手机语音入口（2026-11-07）**：已增加同一局域网内可安装到手机桌面的网页 App，
手机录音上传后由本地 Whisper 和 Qwen 处理，执行权限沿用 Qt。
桌面“手机语音导航”中有连接二维码、证书和说明；可用
`python3 scripts/mobile_voice.py start` 单独启动，新的完整导航也会自动带起。
详见 [手机连接、启停及验证记录](docs/MOBILE_VOICE_NAVIGATION.md)。

**另一台电脑复现（2026-11-02）**：从 GitHub 的 `1027` 分支克隆，先看
[迁移、依赖与启动说明](docs/REPRODUCE_20261102.md)。仓库包含当前源码、YOLO 权重、
四路标定/采集快照和本次新建地图；ROS/Jetson/J6M 系统依赖及实验录包需另外准备。
下面历史实验记录不代表当前运行状态，实际状态用 `bash scripts/conbine_live.sh status` 查看。

**IGO 局部规划（2026-11-07）**：已增加 `igo_local_planner/IGOLocalPlannerROS`，
全局规划保持原样；支持阿克曼前进、倒车、覆盖任务换向和完整外廓避障。
默认 `config/conbine_live.json` 已选择 `"local_planner": "igo"`，下次完整启动生效；
未指定此字段的其他配置继续使用 TEB，改成 `"teb"` 可回退。
首次需先执行 `bash scripts/validate_igo.sh build`，生成独立的 `runtime/igo_devel`。
已完成 J6M CPU 离线求解及隔离 ROS 闭环仿真；没有进行实车控制实验。
断电后已提供不接入底盘的实时传感器/规划查看启动方式，详见下文和
[算法、验证结果和启动方式](docs/IGO_LOCAL_PLANNER.md)。
本机生成的 [路线图](validation/igo_20261107/igo_routes.png) 和
[交互回放](validation/igo_20261107/igo_simulation.html) 可以直接查看；验证目录不随源码提交，
在其他电脑上按说明重新运行测试生成。

只查看实时雷达、定位、规划和 Qt，明确不启动底盘接口时使用：

```bash
bash scripts/bev_perception.sh start
bash scripts/conbine_live.sh start --no-chassis
```

此参数仅作用于本次启动：不打开 USB-CAN，不启动 M2 驱动、速度下发网关和需要该网关的
FOD 仲裁器；Qt 标题显示“规划查看 · 底盘接口关闭”。原普通启动方式保持不变。
已有会话需先 `bash scripts/conbine_live.sh stop` 再切换模式。有地图模式仍需真实雷达数据和
正确初始位姿，缺少 TF 时 `move_base` 会等待，设置了 IGO 参数不等于插件已经初始化。
底盘关闭时没有轮速 `/odom`，因此该模式用于静止规划查看，不能当成实车闭环控制验证。
当前 BPU 算子和录包输入验证的实际进展见 [IGO BPU 进展](docs/IGO_BPU_PROGRESS.md)；
2026-11-07 用户已确定实际导航继续使用 **J6M CPU IGO**；BPU 实验代码、HBM 和结果保留，
剩余实验编译与自动对照已停止，不随正常导航启动。
生产 IGO 仍使用 CPU，没有将小算子测试当成完整规划加速。
批量预测与参考线代价的独立实验、完整车体约束和复现入口见
[IGO BPU 批处理实验](docs/IGO_BPU_BATCH.md)。该实验不发布实车控制命令。
21 步合成一次模型调用的独立尝试及数值边界说明见
[IGO BPU 融合实验](docs/IGO_BPU_FUSED.md)。

**旧地图自动配位姿**：综合页地图上方新增“自动匹配位姿”按钮，点击后搜索一次当前位置和
朝向；不点击不匹配，失败不自动重试，也不发送运动命令。匹配不可靠时保留原定位，手动初值
功能仍可用。首次构建 `bash scripts/build_auto_initial_pose.sh`，再重启 Qt/导航加载。
详见 [按钮逻辑、接口与验证](docs/AUTOMATIC_INITIAL_POSE.md)。

## 当前使用说明（2026-11-09）

日常实验使用本节命令，均在 **Jetson 主机的 `slam` 用户桌面终端**执行。
当前组合为 **四路相机拼接BEV＋仅前视六类FCOS识别（J6M BPU）→ 地面二维定位 → 导航逐点清扫**。
前视使用ZED左目RGB，左/右/后使用ISX；ZED深度关闭。Qt保留四路画面，仅前视带识别框。
HEAL特征BEV保留为研发试验；当前使用几何BEV和已部署的单个六类FCOS HBM。

### 1. 启动完整程序：Qt、导航、相机、BPU识别、清扫节点

连接J6M、MID360、底盘USB适配器和四路相机后，在本机执行：

```bash
cd /home/slam/robot_j6m_ws_conbine

# 结束可能残留的“仅相机显示Qt”，避免重复占用识别接口。
bash scripts/camera_surround.sh stop

# 在后台启动四路采集、BEV和前视BPU识别，不弹出独立相机窗口。
bash scripts/bev_perception.sh start

# 启动真实导航、底盘接口、主Qt和新版BEV清扫节点。
bash scripts/conbine.sh live-start
```

完整导航只显示主Qt，四路采集与BEV处理在后台运行；在Qt的“视觉”和“BEV 视野清扫”页查看结果。
主Qt窗口标题是 **“Autolabor 合并版 · 真实导航”**。默认使用单MID360和原地图
`map_20260829_221335_gimp_cleaned`，启动保留正常底盘指令链路，但不会自动开始清扫或恢复旧目标。
Jetson地址为 `192.168.10.50`，J6M为 `192.168.10.100`，真实ROS master为
`http://192.168.10.100:11583`。这些命令使用本机已安装的工程环境，不需要另开ROS master。

相机/YOLO先在宿主机启动，是为了避开导航隔离环境内不能访问用户systemd总线的问题。
程序由用户服务托管，启动后可以关闭终端。对已运行的服务再次执行 `start` 会复用现有实例；
需要重新初始化时使用下面的“完整重启”，不会因为再次执行 `live-start` 就重开Qt。

### 2. 在Qt中开始视觉清扫实验

#### 地下车库地图2：自行选区覆盖

当前自选区域入口使用同一张地下车库地图，不加载固定的66.9%路线：

```bash
bash scripts/bev_perception.sh start
bash scripts/conbine_live.sh start --config config/garage_manual_coverage.json
bash scripts/record_cleaning_experiment.sh start 新的自选覆盖实验名称
```

已有另一导航会话时先正常停止再切换配置。进入 Qt 的 **清扫** 页：

1. 点击 **框定覆盖清扫范围**，在地图上依次点击区域顶点。
2. 点击 **确认区域并生成轨迹**，查看该区域的清扫线。
3. 点击 **开始覆盖清扫**，按 Qt 原有确认框开始执行。

当前沿用1.2m作业宽、车辆轮廓及转弯约束。区域由操作者选择，不自动开始任务。
自选模式使用现有选区规划器；固定回型路线和旧实验数据另行保留。

#### 地下车库地图2：考虑车体的回型覆盖

本版固定为用户接受的 **66.9%** 覆盖，约 **3641/5444m²**。
保留车体余量后的 **1.94×1.00m** 外廓、**1.35m** 最小转弯半径、**1.2m** 作业宽。
清扫段和连接曲线均通过静态地图离线采样检查，预览不再用未验证直线跨接障碍物。
本次已启动完整导航与实验录制；路线的离线检查不代表实车跟踪验收。

下次启动并加载预览：

```bash
bash scripts/bev_perception.sh start
bash scripts/conbine_live.sh start --config config/garage_navigation1.json
bash scripts/record_cleaning_experiment.sh start 新实验名称
bash scripts/garage_coverage_button.sh start
bash scripts/start_garage_coverage.sh --plan-only
```

路线载入后，左下角“地下车库 · 一键覆盖清扫”窗口的 **一键开始覆盖清扫** 按钮亮起，
点击一次即调用现有覆盖服务，不再弹第二次确认，也不会自动开始。窗口显示后台录制状态；
主Qt的“清扫”页保留进度、暂停及取消操作。Qt内的原开始按钮仍保留原确认对话框。
任务开始从当前真实位姿重新规划入场曲线。也可用 `bash scripts/start_garage_coverage.sh`
生成并开始导航。
原定位、急停和动态避障检查保持。覆盖导航尚未自动控制刷盘、风机或喷淋。

[连续路线图](validation/garage_drivable_coverage_20261101/verified_route.png) ·
[路线及验证说明](docs/GARAGE_CONTOUR_COVERAGE_20261101.txt)

#### 新场景：边建图边定位的区域覆盖清扫

新场景不使用旧地图，直接执行：

```bash
bash scripts/online_coverage.sh start 覆盖清扫1
```

若操作者已确认所选框为平地区域，可改用下面这一条启动命令，给该框加入可通行先验
（两条启动命令选一条执行；已有同名实验时换一个新名称）：

```bash
COVERAGE_CONFIRMED_FLAT=1 bash scripts/online_coverage.sh start 覆盖清扫1
```

该入口正常结束上一导航会话，启动MID360/FAST-LIO实时建图定位、二维在线地图和覆盖规划，
Qt打开后自动开始完整录制，再向Qt送入预设清扫框。已有相机/YOLO后台服务继续复用。
不需要预先绕场建图或设置旧地图初始位姿。`map`代表本次FAST-LIO启动原点，重新启动
会建立新的场景坐标系；原有历史地图文件保留。

默认区域沿启动时车头方向长10米、横向宽3米，中心在车前8米、左侧3米；
四顶点相对采样车位为`(3,1.5)、(13,1.5)、(13,4.5)、(3,4.5)`米，随后固定在场景中。
实际采样位姿和变换后的顶点保存在本次录包的`region_request.json`。
Qt自动生成覆盖轨迹，**由操作者点击“开始覆盖”执行**，入口不会自动发运动目标。
作业宽度按已提供的清扫装置宽度设为0.80米，重叠率沿用15%；有效刷宽不同时在Qt调整。

在线地图持续累积MID360扫描，覆盖任务使用稳定的场景身份，地图增长不会清空任务。
占用/未知区域仍按原有碰撞规则处理，实际可覆盖面积以Qt计算结果为准；新场景不等于
所有区域都已被传感器观测。该模式的扫描距离上限为20米，未命中射线沿用原建图器8米
清空范围；未观测区域不直接填成可通行。现有转弯半径、车辆外廓和避障流程继续使用。
使用`COVERAGE_CONFIRMED_FLAT=1`时，只将操作者确认的矩形内尚无障碍证据的未知格用于
可通行先验；实时障碍及尚未累计足够帧数的障碍候选优先保留，框外未知格不改。
该先验单独记录为`online_map/flat_region_prior.json`，原始观测地图另存于`observed_map/`。

```bash
bash scripts/online_coverage.sh status
# 实验完成后停止录制，导航/相机继续运行。
bash scripts/online_coverage.sh stop-recording
```

数据在`rosbags/覆盖清扫1/`；在线地图文件在本次`runtime/conbine_live/session-*/online_map/`。
停止录制时复制当时的二维地图和建图日志到录包目录；原始点云/IMU、在线地图、覆盖状态、
路径及Qt录像也在录包中。结束整套程序仍使用第3节步骤。下一次实验使用新的名称。
录制Qt画面时请保持桌面解锁；系统锁屏期间ROS和视觉数据仍会录制，但Qt视频可能是黑屏。

#### 已知地图下的视觉垃圾清扫

1. 等待地图加载，点击 **“② 设置初始位姿”**，按车辆真实位置与车头方向在地图上拖动。
   每次完整重启后重新设置，等待定位状态变为 `LOCALIZED`。
2. 在 **“视觉”** 页查看前视识别框、左/右/后三路预览和融合BEV结果，确认前方待扫垃圾被识别。
   红色后视遮罩是车体排除区域。
3. 打开 **“BEV 视野清扫”** 页，确认目标已定位，点击 **“开始视野清扫”**。
   做两件垃圾实验时，开始前确认两件都已进入目标列表。
4. 程序按可达路径选择目标、接近、重新观察，再执行前进清扫段。点击
   **“停止本次清扫”** 可结束本轮任务，程序和相机继续运行。

**移动中漏检不会再删除本轮待扫目标。** 开始后保存目标的地图位置，重新识别到时更新；
接近后仍漏检则按最后记录位置继续执行清扫段。界面显示“待处理N个（暂未检出M个）”。
`COMPLETE` 表示本轮记录目标均获得轨迹通过证据，`PARTIAL` 表示仍有目标不可达或轨迹未通过，
具体原因保存在清扫状态和日志中。任务结束/取消后，下次开始按当时观测创建新轮次，
不会自动恢复上一轮任务。刷子参考轨迹通过估计点仍需现场核验实际拾取效果。
实现与验证见[目标记忆修复记录](docs/BEV_TASK_MEMORY_20261101.txt)。

### 3. 完整停止：包括Qt、导航和四路相机

若正在录制清扫实验，先执行 `bash scripts/record_cleaning_experiment.sh stop` 正常结束录制。
若仅使用旧ROS录包入口，则执行 `bash scripts/record_localization_test.sh stop`。
然后依次执行并等待每条命令结束：

```bash
cd /home/slam/robot_j6m_ws_conbine

if systemctl --user is-active --quiet autolabor-conbine-live.service; then
  bash scripts/conbine.sh live-stop
fi
bash scripts/camera_surround.sh stop
bash scripts/bev_perception.sh stop
bash scripts/camera_bev.sh stop
bash scripts/four_camera_view.sh stop
```

`live-stop` 停止主Qt、真实导航、底盘接口和随主会话运行的清扫节点；其余命令关闭
独立预览Qt、YOLO、BEV及相机采集。只关主Qt会触发主导航会话退出，但独立相机服务可能继续运行，
所以关闭整套程序请使用上述完整流程。软件停止采集并释放设备，不代表切断相机电源。

### 4. 完整重启：Qt也重新打开

如有录包，先按上一节正常停止录制。下面是已用于本车的完整重启顺序：

```bash
cd /home/slam/robot_j6m_ws_conbine

if systemctl --user is-active --quiet autolabor-conbine-live.service; then
  bash scripts/conbine.sh live-stop
fi
bash scripts/camera_surround.sh stop
bash scripts/bev_perception.sh stop
bash scripts/camera_bev.sh stop
bash scripts/four_camera_view.sh stop

bash scripts/bev_perception.sh start
bash scripts/conbine.sh live-start
```

完整重启会结束当前任务、清空本轮目标记忆，并重新建立定位会话；Qt打开后按第2节设置初始位姿。
单独重启BEV/YOLO/清扫节点不会重开Qt。主Qt由真实导航会话托管，需要重开主Qt时按本节重启。

### 5. 查看状态和定位问题

```bash
cd /home/slam/robot_j6m_ws_conbine
bash scripts/conbine.sh live-status
bash scripts/bev_perception.sh status
bash scripts/four_camera_view.sh status

systemctl --user show \
  autolabor-conbine-live.service \
  autolabor-conbine-four-camera-view.service \
  autolabor-conbine-camera-bev.service \
  autolabor-conbine-bev-yolo.service \
  -p Id -p ActiveState -p MainPID
```

完整启动时清扫节点是主会话的子进程，不要求存在独立的 `autolabor-conbine-bev-cleaner.service`。
下面的ROS命令可读取定位和清扫状态：

```bash
cd /home/slam/robot_j6m_ws_conbine
source /home/slam/robot_ws/.deps/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://192.168.10.100:11583
export ROS_IP=192.168.10.50
unset ROS_HOSTNAME

rostopic echo -n 1 /fast_lio/localization_status
rostopic echo -n 1 /bev_cleaner/status
```

| 看到的状态 | 含义与操作 |
| --- | --- |
| `WAITING_INITIAL_POSE`，或“等待导航定位TF” | 在主Qt设置真实初始位姿，等待定位完成。 |
| YOLO状态为 `waiting`、接口返回503 | 尚无新检测结果；先看四路采集和BEV是否运行，再看YOLO日志中的错误。 |
| 当前可定位目标0个 | 检查四路原图检测框、遮罩和BEV点位；当前没有可加入新任务的目标。 |
| 任务进行中“待处理>0、暂未检出>0” | 目标仍在本轮任务中，程序继续使用记录位置；无需因漏检重启。 |
| `PARTIAL` | 查看 `pending_targets`、`skipped_reasons` 和实际场景，未完成目标没有计作清扫通过。 |
| 能看相机但没有实车地图/定位 | 检查是否打开了独立预览Qt；实车实验使用第1节完整入口。 |

当前会话信息在 `runtime/conbine_live/session.json`，其中 `local` 指向本次会话目录：

| 日志或数据 | 位置 |
| --- | --- |
| 主程序启动失败、整体退出 | `runtime/conbine_live/supervisor.log` |
| Qt、底盘网关、清扫任务日志 | 当前会话目录下 `qt.log`、`gateway.log`、`bev_cleaner.log` |
| YOLO识别状态与错误 | `runtime/bev_cleaning/yolo.log`、`http://127.0.0.1:18884/state` |
| BEV融合 | `runtime/surround_recalibrated_20261101/bev_viewer.log` |
| 四路相机采集 | `runtime/four_camera_view_20261101/viewer.log` |
| 实验录包 | `rosbags/localization/日期_时间/` |

需要保留清扫过程并在后续查看Qt画面时，使用完整录制入口：

```bash
bash scripts/record_cleaning_experiment.sh start 清扫1
bash scripts/record_cleaning_experiment.sh status
# 实验结束后正常封包；不会停止导航或相机，也不会取消正在执行的清扫任务。
bash scripts/record_cleaning_experiment.sh stop
```

`rosbags/清扫1/`是本次日期目录的命名链接，连续录制时不移动正在写入的文件；下次实验换一个名称。
ROS全话题以LZ4压缩、每60秒或2GiB分包，包含地图、TF、点云、定位、路径、速度、目标和清扫状态。
`visual/take_*/visual_*.bag`另外保存Qt使用的完整BV02识别报文和MV01四路RGB/融合图报文；
话题为`/experiment/http/vision`和`/experiment/http/views`，类型为`std_msgs/UInt8MultiArray`。
报文保留原时间戳、源帧ID、标定和模型信息，`packets.jsonl`记录接收时间与SHA256。
这是当前约5Hz视觉服务的数据，不是相机原生帧率或硬件同步采集；源帧序号跳变会记录，
识别流的跳变也可能来自检测器自身跳过的融合帧。

`visual/take_*/qt_*.mkv`为5fps Qt窗口录像，可直接使用视频播放器查看当时界面；
`qt_frames.jsonl`保存实际截取时间。只录当时可见的Qt页面，其他页面仍可利用保存的数据重建。
录制服务独立于Qt自带录包按钮，顶部“录包”指示不一定反映此服务状态，以`status`命令为准。
互动式Qt回放使用下面的专用入口，普通`rosbag play`不会自动恢复HTTP画面。
不要把含历史控制话题的包直接回放到实车ROS master。ROS参数快照在`parameters_start.json`，
相机标定、遮罩、清扫配置和RViz配置在`assets/`；正常停止时另保存本会话日志。

只需ROS数据时仍可使用`bash scripts/record_localization_test.sh start`，该入口不录HTTP图像或Qt录像。

#### 回放清扫实验：地图、点云、车辆轨迹及四路识别/BEV

结束录制并正常关闭实车程序后执行：

```bash
bash scripts/replay_cleaning_experiment.sh start 清扫2
bash scripts/replay_cleaning_experiment.sh status
# 也可使用左上角回放控制窗口的按钮。
bash scripts/replay_cleaning_experiment.sh pause
bash scripts/replay_cleaning_experiment.sh resume
bash scripts/replay_cleaning_experiment.sh restart
bash scripts/replay_cleaning_experiment.sh video
bash scripts/replay_cleaning_experiment.sh stop
```

窗口标题为“清扫2 · 完整导航回放（未连接实车）”，可切换Qt各页面；按原速播放一次后保留窗口，
点击“从头播放”重看。“原始Qt录像”打开连续的现场录屏。回放使用独立网络命名空间、
本地ROS master和图形设备，不连接底盘/相机，也不重新运行定位、规划、识别或清扫控制器。
地图、TF、点云及状态来自录包；黄色轨迹由录制的`/localization`位姿累积，仅代表当时的定位估计。
BV02的JPEG字节、检测与标定保持原样，只适配Qt实时接口的时间检查和重新播放时的帧ID；
原始时间保留在回放元数据中。暂停时部分Qt实时状态可能因没有新消息显示超时。

清扫2的现场结果按用户反馈记录为成功；该包中BEV清扫节点全程`IDLE`、定位全程`LOST`，
回放保留这些状态，没有补造自动清扫任务或规划路径。运行日志与状态位于`runtime/cleaning_replay/current/`。

若旧全局地图未完成初始对齐，使用**重新定位建图模式**：

```bash
bash scripts/replay_cleaning_experiment.sh stop
bash scripts/replay_cleaning_experiment.sh start 清扫2 mapping
```

此模式以`camera_init`为局部原点，使用包内原始`/livox/lidar`与`/livox/imu`重新运行FAST-LIO，
累积持久点云地图和位姿轨迹，并启动现有无静态地图的move_base/TEB，按录制的激光扫描更新
滚动代价地图。四路识别与BEV继续同步回放。旧`map`、全局定位结果、TF及规划输出不进入
重算链路，`body -> base_link`外参从本次录包读取；本地FAST-LIO可执行文件复制到私有回放目录使用。
地图、配置与输出均在回放目录，原工程和实车参数保持不变。

控制窗口的“从头播放”会重新初始化FAST-LIO、点云地图和导航后端。每轮重播或正常关闭时，
点云地图保存到该会话的`mapping_round_N/map.pcd`。黄色线是重算位姿的轨迹；若通过Qt给出
新目标，规划只作离线对照，车辆位置仍按录制的传感器运动重建，不会跟随新指令改变。
此模式无旧地图定位对齐步骤，也不把原包的`LOST`伪改成全局定位成功。

清扫2已将这套局部建图流程随录包保存，包括固定版本的脚本、程序、导航参数、
首次完整重算的点云地图及验证记录。以后复现本次效果可直接执行：

```bash
bash rosbags/清扫2/回放局部建图.sh
# 校验保存的工作流与原始bag/视频
bash rosbags/清扫2/回放局部建图.sh verify
```

入口默认使用录包内的固定版本启动`mapping`模式，仍依赖本机ROS/Jetson环境；
详情在`rosbags/清扫2/replay_workflow/README.txt`。原始bag未改写，新回放结果仍写入
`runtime/cleaning_replay/`，不会覆盖录包内的参考结果。

### 6. 启动入口的区别

| 需求 | 入口 | 范围 |
| --- | --- | --- |
| 实车YOLO视觉清扫 | 第1节：`bev_perception.sh start` + `conbine.sh live-start` | 相机、YOLO、真实导航、主Qt、清扫节点。 |
| 仅启动真实导航和主Qt | `bash scripts/conbine.sh live-start` | 导航使用原地图；相机模块独立，完整视觉实验仍按第1节启动。 |
| 仅查看四路相机 | `bash scripts/four_camera_view.sh start` | 四路采集窗口，不启动导航或YOLO。 |
| 仅相机、BEV、YOLO | `bash scripts/bev_perception.sh start` | 没有新Qt/导航，可供已有主Qt读取。 |
| 独立视觉预览Qt | `bash scripts/camera_surround.sh start` | 使用私有ROS master 11587，无真实导航；不能用于实车清扫。 |
| 离线导航调参预览 | `bash scripts/conbine.sh start` | 隔离的合成地图/TF导航预览，不是 `live-start`。 |
| 单MID360无图建图 | 先 `live-stop`，再 `bash scripts/conbine.sh mapping-start` | 无图模式，由Qt开始/结束建图，不自动替换默认导航地图。 |

独立视觉预览Qt与完整实车模式使用同一组识别接口，应先停止当前模式的Qt/YOLO再切换，
不要同时启动两套识别进程。`camera_surround.sh stop` 只结束独立显示会话，
四路采集与BEV仍需按第3节关闭。`camera_bev.sh start` 的原始默认配置是三路，
本车四路实验统一通过 `bev_perception.sh` 或 `camera_surround.sh` 选择四路配置。

### 7. 当前配置与功能记录

| 设置 | 文件与当前值 |
| --- | --- |
| 四路相机、外参、BEV范围 | [four_camera_bev.json](config/four_camera_bev.json)：RX1/0左、1右、2后；左右翻正180°。 |
| 清扫观察范围 | 同上 `observation_region.distance_from_edges_m`：距车体前/后/左/右边缘各5m，实际范围X `[-5.52,6.22]`、Y `[-5.40,5.40]` 米。 |
| 后视白色车体遮罩 | [bev_detection_masks.json](config/bev_detection_masks.json)。 |
| BEV与底盘对齐、刷子位置 | [bev_cleaning.yaml](src/application/autolabor_fod_control/config/bev_cleaning.yaml)：`rig_to_base_xyyaw=[0,0,0]`，刷子参考前伸1.22m。 |
| 导航地图与主机配置 | [conbine_live.json](config/conbine_live.json)：固定原8月29日地图、单MID360。 |

检测器环境变量只在新进程启动时生效，不能对已运行的服务通过再次 `start` 热切换模型。
当前默认FCOS输入1280，仅前视识别后做地面投影；六类阈值见`config/selftest_fcos.json`。
识别相机由`config/bev_detector.json`的`detection_cameras`指定，当前只包含`front`；四路BEV配置不变。
详见[四路视觉与后视排除](docs/VISION_FOUR_VIEWS_MASK_20261101.txt)、
[距车体边缘5m设置](docs/BEV_EDGE_RANGE_20261101.txt)、
[漏检目标记忆](docs/BEV_TASK_MEMORY_20261101.txt)及
[车体尺寸与刷子参考](docs/VEHICLE_CONTACT_HEIGHT_20261101.txt)。
HEAL源码已取得并做过BPU试验，当前未用于垃圾清扫；见
[HEAL试验记录](docs/HEAL_BEV_BPU_PREVIEW_20261101.txt)。

## 历史开发记录

以下保留开发当时的状态、命令和限制；日常启动以本README顶部“当前使用说明”为准。

<details>
<summary>本合并目录此前的开发记录（展开查看）</summary>

2026-11-01 已按最新测量设置BEV/MID360/原底盘中心平面对齐，并纳入前伸70cm、
总宽80cm清扫装置：原点不变，外廓前1.22m/后0.52m/半宽0.40m。BEV平面外参已在线
生效；导航轮廓将在下次真实启动加载。刷子已确认在最前沿，参考点为中心前1.22m；
按用户实测base_link离地25cm、雷达离地90cm，雷达相对Z改0.65m。官网确认原底盘
尺寸，但未给出base_link的25cm定义，故该高度标为用户实测。详见
[接触点、高度与官方核对](docs/VEHICLE_CONTACT_HEIGHT_20261101.txt)。

2026-11-01 按最新要求，默认识别已切回项目的 **YOLO11-GAM / best6.pt / Jetson CUDA**。
沿用原640输入和0.25阈值，输出金属、塑料、纸、玻璃、厨余五类；四路画面、BEV二维定位
及后视车体遮罩保留。已在线切换并验证约4.87fps，左视塑料瓶有检出但存在间歇漏检。
启动仍为 `bash scripts/camera_surround.sh start`；需要切回FCOS时可在停止Qt/识别后用
`BEV_DETECTOR_BACKEND=fcos_bpu bash scripts/camera_surround.sh start`。
本次实际报文、模型SHA和界面截图见 `validation/vision_yolo_switch_20261101/`。

2026-11-01 Qt“视觉”页已显示**前/左/右/后四路带框原图＋融合 BEV 二维点位**，
后视白色蘑菇头以红色区域标出，并从识别及定位中排除。遮罩配置为
`config/bev_detection_masks.json`，修改后重开 Qt/识别即可生效。新入口默认打开视觉页；
相机与程序当前保持运行，真实导航未启动。实拍连续25组均识别到左视瓶子，车体区域
误报已排除；遮罩外仍有类别误判。实现及验证见[五画面与车体排除记录](docs/VISION_FOUR_VIEWS_MASK_20261101.txt)。

2026-11-01 此前接入 **地平线 FCOS-EfficientNet-B3 / J6M BPU**，
四路彩色原图逐路识别，按相机标定估算地面接触点，在 BEV 显示米制位置并合并重复观测。
不使用深度；BEV 拼接及几何定位仍在 CPU。显示 COCO80 原始类别，瓶子/杯子作为清扫候选，
其余物体仅显示。启动 `bash scripts/camera_surround.sh start`；已有会话需先 `stop` 再启动。
实测单路模型调用中位4.25ms，四路含传输/前后处理中位130.20ms，连续识别约4.74fps。
当前场景雨伞能检出，也有类别误判，不能据此宣称垃圾专用识别或米制精度通过。
详细实现、启动/回退命令及验证见[FCOS 与 BEV 接入记录](docs/BEV_FCOS_BPU_20261101.txt)。

2026-11-01 按用户最新要求撤回深度融合：ZED SDK深度实际关闭，仅输出左目RGB，
恢复四路地面投影，保留重叠取图和垃圾点去重。相机/Qt已重开，约5fps。
见[撤回深度记录](docs/BEV_NO_DEPTH_20261101.txt)；此前深度试验只作历史记录。

2026-11-01 四路BEV已启用重叠区单路取图；二维垃圾去重增加双向原图框核对，
支持合并跨视角材质分类不一致的同一物体。Qt已在线更新，约5fps。
[重叠消除记录与对照图说明](docs/BEV_OVERLAP_FIX_20261101.txt)；实物交界去重与米制误差仍待验证。

2026-11-01 按用户最新目标，当前入口改为**四路原图识别 → 地面二维投影 → 重叠观测合并 → BEV 标点**。
此前接通过垃圾 HBM 的 J6M BPU 后端及 FCOS；最新默认恢复 Jetson 的 best6.pt，如上。
这条路径无需等待 HEAL 或 x86 编译环境。历史检测器仍可选择 `BEV_DETECTOR_BACKEND=cuda`
或 `BEV_DETECTOR_BACKEND=bpu`。早期几何/协议20项及Qt8项通过，真实BPU离线回放贯通。
实车米制误差和重装后的rig/base对齐尚未验收；当前交付是地面观测融合。
实现、实测时延、识别局限与命令见[四路垃圾地面定位记录](docs/BEV_GROUND_DETECTION_20261101.txt)。
以下 x86/HEAL 材料用于保留的学习式特征融合研发路线，不再阻塞上述入口。

已为用户的 Intel/AMD Windows 电脑准备 [WSL2 编译环境安装步骤](docs/X86_WINDOWS_SETUP_20261101.txt)
和本地迁移包；该电脑尚未连接验证。Jetson 的 QEMU 已加载新编译器/官方 BC，尚未完整编译。

2026-11-01 OE 3.9.1 开发包已解压核对，官方 Hugging Face 浮点权重/HBM/BC 已取得。
新运行库在 J6M 跑通六相机基线，BPU 均值 16.36ms，常驻适配器复测通过。
命令和实测范围见 [OE 3.9.1 接入记录](docs/OE391_SETUP_20261101.txt)；仍需 x86 主机、
HEAL 源码及同步米制数据，尚无四路垃圾 HBM。该轮结束时相机和 BEV 已关闭；当前状态见上方新记录。

2026-11-01 新增四路特征 BEV 开发模块和独立 RViz 地图观测链路，详见
[J6M 特征融合开发记录及命令](docs/BEV_FEATURE_J6M_20261101.txt)。官方六相机 HBM
已在 J6M 实测，四路浮点原型及 ROS 合成回放通过；本车垃圾模型仍缺 HEAL 访问权限、
匹配的 x86 OE 开发环境和同步米制训练数据，尚未训练/编译为四路垃圾 HBM。
现有相机预览继续使用像素平面投影，不将其标为新 BPU 特征模型。

2026-11-01 按用户重装后的尺寸更新相机外参：左右/后视高0.80m，左右间距0.43m，
后视在左右中点后0.24m，前视在中点前0.96m、高0.32m；镜头主光轴下俯角为
左右22°、后视15°、前视0°。RX1端口0/1/2分别为左/右/后，左右图像翻正180°。
四路参数在 `config/four_camera_bev.json`，三路入口也同步相同的新安装参数。
`bash scripts/camera_surround.sh check` 检查参数，用 `start` 打开BEV/YOLO Qt。
已按当前端口重读Flash、重新生成硬件GDC，四格源和新外参BEV预览曾实测约5fps；
本轮未启动YOLO/Qt清扫或导航。曝光同步、米制精度仍待实测，保留真实盲区。
新标定和验证见[安装更新记录](docs/BEV_GEOMETRY_20261101.txt)，
原实现历史见[后视接入记录](docs/FOUR_CAMERA_SURROUND_20261029.txt)。
Qt 的“BPU 预览”页现已由唯一的“BEV 视野清扫”页替代，综合页也复用同一融合识别图。
后端按实际前/左/右/后来源显示四路环视。相机组与原底盘中心现已确认XY重合，
当前 `rig_to_base_xyyaw=[0,0,0]`，旧 `[0.20,0,0]` 仅为历史记录。
当前导航会话及清扫机构自动控制尚未接通，不能称为完整自主拾取清扫。

合并的主要功能：

- 原 Qt 三路相机视频、端口 0/1/2 切换、GDC 去畸变与 J6M BPU 检测/材质分类显示。
- 导航调参页：覆盖规划、转场 TEB、Hybrid A*，后端确认与参数永久保存。
- Qt 与覆盖后端统一将选区拟合成最小面积外接矩形。
- 环视 BEV 垃圾检测、米制相对位置及视野内逐步清扫；原垃圾地图标注和页面已删除。
  安装外参按用户要求预留，本地构建及227项检查通过，尚未部署/实车验收。
  机构自动控制仍未接入，轨迹通过不等于实际拾取；详见[本次功能说明](docs/BEV_VISIBLE_CLEANING_20261027.txt)。

入口 `scripts/conbine.sh {build|test|start|stop|status}`。
保留的离线预览为真实相机观察加隔离导航调参：相机数据来自已有环视服务，导航使用合成
地图/TF/零速里程计，调参值只保存在本目录；不连接实车导航或启动底盘。
2026-10-24 新增独立真实导航入口：
`bash scripts/conbine.sh live-start`、`live-stop`、`live-status`。雷达由 J6M 直接接收，
本机接底盘 USB 适配器并打开合并版 Qt，正常启用原有速度下发链路。其配置与离线预览完全独立。
按后续指令永久采用单 MID360 建图/避障/定位，不再依赖前后 LD19。带地图启动直接加载
已建好的 `map_20260829_221335_gimp_cleaned` 原 PCD 及配套 YAML/PGM，默认配置和原件
校验值在 `config/conbine_live.json`，不会跟随 `latest/current` 自动换图。操作者已设置真实初值，
代价地图/车体轮廓已恢复；每次冷启动需按车辆实际位置在 Qt 设置初始位姿。
本次额外固定禁动及非零速度退出逻辑已删除，原急停、避障与通信超时处理保留。
停止实机会话后可用 `bash scripts/conbine.sh mapping-start`
进入无图模式，再由 Qt 启动/结束新的单 MID360 建图；新地图不替换上述默认先验。
单雷达改造和当前验证见 [本次交接](docs/MID360_ONLY_ARCHITECTURE_20261024.txt)。
使用范围和验证见 [真实导航启动记录](docs/CONBINE_LIVE_NAVIGATION_20261024.txt)。
来源、运行依赖和验证进度见 [合并交接](docs/CONBINE_INTEGRATION_20261023.md)。

定位精度测试录制：`bash scripts/record_localization_test.sh start`，
查看/结束分别使用 `status` / `stop`。录制当前真实导航 master 的全部话题（包含后续新话题），
涵盖 MID360 原始点云/IMU、三维点云、定位、TF、地图、底盘和导航状态。
文件位于 `rosbags/localization/日期_时间/`，LZ4 无损压缩，每分钟或2GiB分包，
同目录保存参数、原始 PCD/二维图和运行配置；独立录制服务不修改导航控制逻辑。

下面两源的历史运行状态和旧启动命令不代表本目录当前状态。

</details>

<details>
<summary>视觉与导航来源工程的历史说明（旧路径和旧命令，展开查看）</summary>

## 视觉来源的历史记录

# J6M 四路环视实验分支（2026-10-20）

当前目录 `/home/slam/j6m-dev-b-surround`，分支 `vision-bpu-surround`。
相机镜像已从用户上传的完整包整理、校验，环视观察框架与离线演示已搭建；
相机尚未安装，真实标定与硬件验收待完成。
后续已完成独立 BEV 软件环境：`runtime/surround_env/`，
统一入口 `distribution/j6m_bpu_navigation/surround/bev.sh`。
`check` 检查软件环境，`demo`/`images` 离线生成 BEV，`view` 显示结果；
另有外部图像流和 J6M 原生采集入口，当前仅完成离线验证。

2026-10-21：实时鱼眼去畸变改为 GDC 必需路径，检测、预览与 BEV 实时输入共用
PYM/NV12 → GDC 透视图；缺少或异常的 GDC 输出不回退 CPU。
CPU 去畸变仅保留离线参考，BEV 地面投影/融合仍在 CPU。
新配置、捕获库与离线验证见 [GDC 接入记录](docs/team/handoffs/B/20261021_surround_gdc.txt)。
尚未部署到 J6M，四路实板性能待接机验证。

入口、标定模板、镜像位置、安装后逐步操作和验证范围见
[四路环视说明](distribution/j6m_bpu_navigation/surround/README.md)。
父目录 `j6m-dev-b` 的 ZED 方案保留。本分支没有刷机、部署或启停车辆。
下面保留继承的历史项目说明；其中部署状态和运动授权不代表本分支现状。

---

## 导航调参来源的历史记录

# 2026-10-23 独立 Qt 调参开发工作树

本目录：`/home/slam/robot_j6m_ws_navigation_tuning_20261023`，分支
`feature/qt-navigation-tuning-20261023`。新增“导航调参”页（覆盖规划/转场 TEB/混合 A*）和
最小面积外接长方形选区。无需重启；覆盖及转场参数须在取消预览/任务空闲后调整，
Hybrid 在当前搜索完成后切换。三组参数均保存，下一次重启继续使用修改值。
使用及隔离验证入口见 [本次说明](docs/QT_NAVIGATION_TUNING_20261023.md)。
本机离线调参 Qt 可用 `scripts/navigation_tuning_preview.sh {start|stop|status}`；
参数由后端持久保存。未部署、未启动实车；下方原目录启动方式和板端状态为继承历史，不能直接用于本新目录。

# robot_j6m_ws 导航优化专用候选版（2026-09-07）

2026-09-14 后续参数调整：初始捕获改为3%～97%，连续10帧消失后的前进距离
改为0.50m；已部署为J6M Release `20260914_095005`并带原地图完整启动，运行参数核验
通过。当前等待操作员设置本次真实初始位姿。

2026-09-14：修改前源码已保存到 `0914` 分支，检查点 `043e28d`。本地新增视觉初始
捕获5%～90%、AI视觉完成/停车交接分离，以及未指定yaw时到点朝向不限。后者配套修改
导航桥、普通Navfn计划策略和TEB到达判定；不能只更新MCP。随后按用户授权已统一停机，
部署J6M Release `20260914_091120`，两端接口/关键文件和静态健康通过；Qt/导航未启动，
详见[0914修改与验证](docs/AI_VISUAL_NAVIGATION_0914.md)。

2026-09-12 16:58：按用户要求已关闭当前双机机器人程序，并将本目录 `0912`
视觉同步版部署为 J6M 导航 release **`20260912_165656`**。板端静态健康及10项文件
哈希核验通过；Qt/导航保持关闭，未自动恢复任务，原运动授权保留。
部署记录见 [视觉伺服同步记录](docs/VISUAL_SERVO_SYNC_0912.md#后续授权部署1658)。
下文“未部署”仅指先前源码同步阶段。

2026-09-12 视觉伺服最新源码已从同级 `robot_j6m_ws_vision_0908` 的
`robot_j6m_ws_vision_0912` 工作树同步到本目录 `0912`，没有切换分支。
当前规则为锁定目标连续10个正常检测帧消失后，再前进0.30m即提交清扫完成；
初始有效距离上限8m，取消面积关联门及深度平面拒绝，AI另等本轮真实停车回执后
才进入下一步。导航侧覆盖连续性修复和AI详细失败反馈保留；本次未部署、未重启Qt。
范围及验证见 [视觉伺服同步记录](docs/VISUAL_SERVO_SYNC_0912.md)。下方日期条目为历史。

2026-09-12 源码检查点已保存到 `0912`（`5cb44aa`）。同级视觉工作树的新分支
`robot_j6m_ws_vision_0912` 保留该修改前快照，旧视觉源码（含未提交修改）另存为
`backup/vision-0908-before-0912`（`41f32d4`）。随后仅本目录修复视觉 MCP 的具体原因
透传及“未启动／已启动未完成／启动不明”反馈，原视觉 COMPLETE 和运动保护未改。
AI 回归 216 项、隔离场景 49 项、本地 Release 构建通过；未部署或重启实车。
复制的是源码，不包含跨目录运行环境迁移；视觉副本的启动路径仍须适配，不能直接运行。
详见 [0912 备份与视觉反馈修复](docs/AI_VISUAL_FEEDBACK_0912.md)。以下条目为历史快照。

2026-09-12 01:20 当前工作空间已按双机职责完成部署：J6M运行包发布为
`20260912_011633`，板端静态健康、关键文件哈希和共享服务MD5检查通过；NVIDIA侧Qt、
AI/MCP、视觉及其余工作空间包已重新完成Release构建并更新当前`devel`。部署后两端保持
停止，未发初值、任务或速度，尚未进行实车验收。部署证据见
`validation/full_workspace_deploy_20260912/release_20260912_011633/`。当前源码仍有未提交
修改，部署成功不等于已经生成Git版本。

2026-09-12 AI连续任务修复：已修复返回点漏采集、动作前半句过早提交、视觉退出误报完成，
新增有界3/4秒续句和本视觉会话完成/停车回执。最低原话“清扫A区后回到当前点进行视觉清扫”
先记录map位姿，再覆盖A、返回记录点、开启视觉；最终真实云端25/25、隔离场景47/47、
真实视觉节点合成传感器11/11通过，非实车/真实音频验收。完整15个MCP工具和控制流程见
[AI语音控制与本地ASR](#ai-语音控制与本地-asr)，详见
[修复报告](docs/AI_CONTROL_REPAIR_20260912.md)。新视觉回执现已随J6M
`20260912_011633`配套部署，仍需完整启动和实车验收。以下日期记录为历史快照，不代表
当前机器人运行状态。

2026-09-11 深夜AI修复：删除Qt心跳超3秒自动撤权/取消，保留底盘及真实控制后端失联
保护；连续指令可先冻结可信地图位姿，再依次执行区域覆盖、返回该点、视觉清扫。
本地回归和12项云端计划测试通过，尚未启动实车验证；正常生效需完整启动同版本Qt和AI。
今天两轮日志的不同失败原因及修复边界见[AI控制审计与修复](docs/AI_CONTROL_AUDIT_FIX_20260911.md)。

2026-09-11 待清扫垃圾新版已在 `robot_j6m_ws_vision_0911` 完成，本机构建与隔离测试
通过，现已部署J6M `20260911_160159` 并按用户要求带原静态地图完整启动，运行检查通过。
点击清扫后复用普通点导航到垃圾附近约1.5m，停车后由原视觉伺服完成清扫；综合页、
其他导航和覆盖移动逻辑保持不变。当前等待本次真实初值，底盘报告遥控/机器人急停，
需操作员确认现场安全；未进行实车清扫验收。新接口、验证范围和部署说明见
[待清扫可部署版本](docs/PENDING_LITTER_READY_20260911.md)。

2026-09-10 待清扫垃圾本地候选：Vision Qt 已合入 `0909`，所选垃圾采用普通导航到近处、
视觉伺服接管，再按前方清扫参考点的前进轨迹在 10 cm 内覆盖坐标判定完成；倒车不计。
普通视觉/语音与覆盖导航原移动流程保留。构建和隔离测试通过，已部署到 J6M
`20260910_233119`，板端校验通过，尚未进行实车验收；按用户要求两套服务保持停止，
等待用户自行启动 Qt。实现、参数和验证见
[待清扫垃圾控制交接](docs/PENDING_LITTER_CLEANING_20260910.md)。

**2026-09-10 现场语义修正：** “前门区域/正门口/前边大厅”等唯一匹配到前大厅，
“侧门的大厅/侧边入口大厅”等唯一匹配到侧门厅；“查看周围垃圾，有垃圾就清扫”直接规划
FOD 视觉伺服。单独“原点/零点”默认地图原点。28 种当前目录口语、9 种动态目录场景及
整段历史录音的 plan-only 云端回归均通过；“现在那个点”因未保存坐标仍会明确追问，不能
跳过。最新结果见 [动态区域语义同步与运行记录](docs/VOICE_DYNAMIC_REGION_SYNC_20260910.md)。

**2026-09-10：智能语音完整同步到 `0909` 并已用本目录统一重启。** 当前 Qt/AI 均来自
`robot_j6m_ws_navigation_20260907`，旧视觉服务已停止。区域口语匹配改为每次读取动态
区域目录的通用语义规则；“到某区域并清扫”只生成区域覆盖任务，模糊区域不再被编造成
点导航。现有目录云端预览 10/10、新增内存区域 6/6、语音/MCP 隔离测试 164 项及
Release/583 项启动检查均通过。当前等待本次真实初值，语音、解析、控制授权均为关闭，
未执行计划。详见 [动态区域语义同步与运行记录](docs/VOICE_DYNAMIC_REGION_SYNC_20260910.md)。

2026-09-09 智能语音新增伪语音过滤、自然停顿合句、短片段等待补充及三轮上下文。
操作员 60 秒原始录音已完成 small/medium/large 数字回放和真实云端计划预览；
本地构建完成，运行中程序未重启。结果及仍有的 ASR 错词/漏句见
[语音合句与上下文验证报告](docs/SMART_VOICE_TURN_FIX_20260909.md)。

覆盖导航独立开源发布目标为用户指定的 `cl4mat/autolabor-coverage-navigation`。
提交清单、源项目文档、克隆构建及发布步骤见 [公开发布流程](docs/COVERAGE_OPEN_SOURCE.md)。
公开副本由白名单导出，保留定制 TEB/底盘接口和测试；不复制整机运行资产或原 Git 历史。
当前公开 main 为 `0350307`，GitHub Actions 的 Noetic 构建、单元测试和真实插件合成
场景均通过；公开仓库地址：<https://github.com/cl4mat/autolabor-coverage-navigation>。

**2026-09-09：智能语音冷启动与解码延迟已优化。** 语音授权后会在不开麦的状态下异步
加载并预热当前 Whisper 模型，Qt 的 `LOADING` 阶段禁止录音和智能监听；文本识别关闭
无用时间戳，自动断句尾静音由 800 ms 缩短为 600 ms。small/medium/large 已用同一套
16 条中文合成指令完成独立冷进程测试，默认继续推荐 medium。原因、准确率、耗时和测试
边界见 [智能语音优化报告](docs/SMART_VOICE_OPTIMIZATION_20260909.md)。

**2026-09-09 11:22：三轮操作员实车实验已记录完成。** 清扫均速为
1.08/0.98/0.91 m/s；J6M 整机采样峰值 56.9%，Hybrid 搜索时 move_base 峰值约 195%
（100% 为一个核）。第三轮出现多次换向接续重规划及执行无进展暂停，恢复后完成，
不能算无人干预通过。运行参数 5 米清扫检查 / 4 米入口恢复已核对。用户结束实验后只停止
被动记录，程序和既有运动设置未改变；下方凌晨停止状态为历史。
详见 [CPU、速度和转场分析](docs/HYBRID_CPU_EXPERIMENT_20260909.md)。

**2026-09-09 00:36：清扫前方 5 米检查已部署到 J6M `20260909_003347`。**
修改前代码保存在本地 `0908` 分支的 `9c69b7d`。检查距离可在
[coverage_global_planner.yaml](src/application/autolabor_coverage/config/coverage_global_planner.yaml)
调整，随车辆位置推进；入口准入和 4 米恢复总长限制保持不变。构建、193 项 Python
测试、36 项隔离插件检查及板端校验通过。MID360 无载波，完整程序已统一停止，
未恢复旧任务；现场恢复链路后再完整启动。详见
[修复、配置和部署记录](docs/SWEEP_COLLISION_HORIZON_20260909.md)。

**2026-09-08 21:45：4 米触发修复已部署并完整启动。** J6M release 为
`20260908_214006`，运行参数和代码校验一致，runtime 检查通过，Qt 地图 READY。
当前等待操作员设置本次真实初始位姿；手动实验监测已恢复，车辆保持零速。
独立视觉会话已结束。详见 [修复及部署记录](docs/ENTRY_RECOVERY_TRIGGER_FIX_20260908.md)。

**2026-09-08：入口恢复触发已在本地修复，恢复 4 米上限。** 仅有可信最终入口越界记录、
且实际位姿在入口容差之外时启用；入口合格仍按原流程进入清扫。149 项状态机及 193 项
覆盖包 Python 测试通过，本机 Release 构建通过。尚未部署，J6M 仍为 10 米旧触发版本
`20260908_192331`；独立视觉 Qt 会话保留。详见
[触发条件、验证与发布边界](docs/ENTRY_RECOVERY_TRIGGER_FIX_20260908.md)。

**2026-09-08 21:08：按用户要求，仅视觉 Qt 已打开并持续运行。** ZED RGB-D 与 J6M FCOS
筛选实测约 14.9 Hz；导航、定位、底盘及雷达模块已停止。当前使用独立视觉会话，
下方导航运行状态为历史记录。详见 [仅视觉会话记录](docs/VISION_ONLY_SESSION_20260908.md)。

**2026-09-08 19:40：已按用户要求解除暂停，恢复操作员手动实验。** 本次真实初值已设置，
定位 LOCALIZED，10 米恢复上限生效；后台持续记录。助手自动多轮实验保持停止。

**2026-09-08 19:30：入口恢复总长已按要求改为 10 米并部署生效。** 原地图完整冷启动及
一分钟静止检查通过，实验保持暂停；本次新会话需操作员重新设置真实初值。
详见 [10 米参数变更与验证](docs/ENTRY_RECOVERY_LIMIT_20260908.md)。

**2026-09-08 16:56：主运动授权已开启并完成冷重启。** 实际运行门为 true、FOD=false，
最终线速上限 1.60 m/s；原静态地图 READY，严格 runtime 检查通过。当前新会话等待操作员
重新设置真实初值，后台实验记录已恢复。详见 [主运动授权记录](MOTION_AUTHORIZATION_20260908.md)。

历史记录 **2026-09-08 16:36：本目录完整程序已启动。** GNSS 版已停净并保存为本地提交 `9603e23`。
当前候选带原静态地图启动退出 0，严格 runtime 通过，Qt 地图 READY；20 秒最终指令及双轮
反馈全零。本次定位仍等待操作员设置真实初值，两个运动门保持 false；J6M release 未变。
最新状态见 [AGENTS.md](AGENTS.md)，下方“保持停止”是此次启动前的保存记录。

2026-09-08 本地垃圾误框优化版现保存在 **`feature/litter-perception-optimization-20260908`**。
本机后处理与 Qt 已加入几何筛选和原始框对照；待确认目标仍显示。程序保持停止，供操作员
次日启动验收；J6M 模型和 release 未变。完整原因分析、适用范围、验证及验收命令见
[垃圾识别优化交接](docs/LITTER_PERCEPTION_OPTIMIZATION_20260908.md)。
原 `feature/navigation-optimization-20260907` 分支保留 `99e8ac9`，下述为其历史记录。

本目录是独立工作树 `/home/slam/robot_j6m_ws_navigation_20260907`，Git 分支为
`feature/navigation-optimization-20260907`。它复制了 2026-09-07 开工时
`robot_j6m_ws_optimized_20260905` 的源码和当前地图；原工作区不在本目录内，也没有被清理、
重置或修改。J6M 使用独立运行根 `/map/robot_j6m_navigation_20260907`，不会覆盖
`/map/robot_j6m_optimized_20260905` 的 release 链。本次部署后的 J6M `current` 指向
`20260907_214928`，完整实现、验证结果和运行边界见
[NAVIGATION_OPTIMIZATION_20260907.md](NAVIGATION_OPTIMIZATION_20260907.md)。

2026-09-07 收工：首入口预览修复已部署，206 项针对性测试和 15 项隔离 ROS 集成检查通过。
用户已断开底盘及雷达供电，完整程序保持停止。明日验收步骤、当前版本、剩余问题和
证据恢复方式见 [验收交接](docs/ACCEPTANCE_HANDOFF_20260908.md)。实车首入口显示、
TEB 行驶和 J6M Hybrid 转场 CPU 尚待验收。

历史记录 2026-09-07 Qt 闪退修复已构建并冷启动生效：隔离业务/RViz 回调队列，ROS 重连保留原生
渲染窗口；ZED 关闭位置跟踪及隐式开启跟踪的深度稳定。283 项汇总检查与真实 Ogre 的
1000 次页签切换、5 次重连测试通过。当前候选 active/MainPID=2161491，Qt 地图 READY，
SDK 跟踪 INACTIVE；60 秒最终指令与轮速全零。新会话仍 WAITING_INITIAL_POSE，需操作员
重新设置真实初值，两个运动门保持 false。详见 [Qt 闪退修复记录](QT_CRASH_FIX_20260907.md)。

历史记录 2026-09-07 17:48：ZED 必需节点以 SIGSEGV 退出并带停 UI 伴随链后，已通过统一入口完成一次
完整冷重启。当前服务 active/MainPID=1667551，Qt 静态地图 `READY`，严格 runtime 检查通过；
新会话为 `WAITING_INITIAL_POSE`，需要操作员按车辆真实位置重新设置初值。主运动与 FOD 运动门
均为 `false`，10 条最终速度样本全零。当前没有实体麦克风，AI 节点在线但语音采集不可用。

## 2026-09-07 导航优化

覆盖转场的 Hybrid A* 已从 move_base 内的同步服务调用改为可取消的 action 任务。
搜索在 action 执行线程内运行，move_base 的 ROS 回调可以继续处理状态、取消和新的重规划请求；
覆盖管理器每 50 ms 检查取消、任务代次和总截止时间。新规划或任务取消会撤销旧搜索，等待其退出
后再提交下一次搜索，旧结果不会覆盖新任务。

每次搜索先从同一份代价地图快照裁出 `6 m × 6 m` 窗口，失败后扩大为
`10 m × 10 m`，仍失败才搜索完整地图。三层超时分别为 `0.75 s`、`1.25 s`、`3.00 s`，
滚动/恢复调用的总预算为 `5.00 s`。每一层同时启动两条独立 Hybrid A* 搜索：一条使用
`1.05` 启发权重，另一条使用 `1.35`；首条可行路径出现后保留 `0.10 s` 比较窗口，优先选择
换向次数更少、预计执行时间更短的路径。搜索主循环、障碍启发式和解析连接都响应取消请求。

move_base 在后台搜索期间继续执行现有安全路径或保持等待状态；后台超时只让本次 action 返回
明确的 timeout/no-path 结果，由覆盖状态机按现有恢复策略处理，不会冻结 move_base 主回调。
旧 `precompute_transitions` 服务仅为兼容测试和旧客户端保留，正式覆盖管理器使用
`/move_base/CoverageGlobalPlanner/plan_hybrid_transitions` action。

本机全量构建、静态检查和 J6M 原生部署使用：

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh build
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh check --static
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh deploy
ssh root@192.168.10.100 /map/robot_j6m_navigation_20260907/dual_host/bin/health_check.sh
```

部署命令只在 J6M 的 ARM64 chroot 中编译新 release 并原子切换本候选版的 `current`，不会启动
车辆。初建本工作树时没有复制旧运动授权，主门保持 false；2026-09-08 已按用户要求通过
本候选入口创建授权并开启主门。部署或静态检查不等同于实车导航验收。

## 当前完整程序：一键启动、重启和停止

本节为 **2026-09-07 导航候选版的操作入口**。所有命令都在 **AGX / NVIDIA 主机的
`slam` 用户终端**执行，可以从任意目录复制运行。使用
`/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh`，它负责候选版隔离和
两机生命周期管理；下方历史章节中的 `/home/slam/robot_j6m_ws`、`robot_ws` 路径属于旧版本。

当前网络为 AGX `192.168.10.50` ↔ J6M `192.168.10.100`，MID360 使用独立的
`192.168.1.50` ↔ `192.168.1.112` 链路。启动前给两台计算机、交换机、MID360 和
USB 扩展坞供电，保持 CAN、前后 LD19、ZED 原有接线，并登录 AGX 图形桌面。
当前配置文件为 [config/dual_host.env](config/dual_host.env)。

### 1. 一键启动完整程序（加载当前静态地图）

从已停止状态启动导航、感知和 Qt 操作台：

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh start \
  --map-set /home/slam/robot_j6m_ws_navigation_20260907/global_maps/map_sets/map_20260829_221335_gimp_cleaned </dev/null
```

这一条命令会检查两条网络和 ZED USB 3.x 连接，同步 J6M 时间、运行配置和选定地图，
启动 J6M ROS master，再联动拉起以下模块并执行启动检查：

| AGX / NVIDIA | J6M |
|---|---|
| MID360 驱动、USB-CAN/M2、前后 LD19、最终速度看门狗 | Livox relay、FAST-LIO、已知地图定位、融合避障 `/scan` |
| ZED RGB/深度、当前 `detect_and_classify` 检测/分类后端 | map_server、move_base/TEB、覆盖清扫管理、FOD 仲裁 |
| Qt/RViz、AI/MCP 和已配置的本地 ASR | 原生常驻 BPU 双模型服务、CenterPoint 候选感知 |
| FCOS RGB-D 桥与 BPU 结果显示 | FCOS 的 BPU 推理 |

当前 `BPU_PERCEPTION_ENABLED=true`，BPU 感知随完整程序启动并持续运行，无需另开限时演示。
CenterPoint 仍为候选观察链，学习型障碍物控制接入保持关闭。

等待启动命令返回 `0`，并看到以下完整成功提示后再操作 Qt：

```text
Dual-host project is ready and managed by autolabor-navigation-20260907.service.
```

服务托管成功后可以关闭启动终端；`</dev/null` 只是关闭命令的标准输入。
Qt 窗口出现本身不代表启动检查已通过。

### 2. 一键完整重启（保留当前地图选择）

程序已经运行、Qt 异常或需要重新初始化整套链路时执行：

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh restart \
  --map-set /home/slam/robot_j6m_ws_navigation_20260907/global_maps/map_sets/map_20260829_221335_gimp_cleaned </dev/null
```

它会先检查连接，再同步停止旧实例并冷启动两端。每次重启都显式带上 `--map-set`；
单独执行 `restart` 会进入无图 FAST-LIO 模式，不会自动沿用上次地图。
运行期间切换地图也使用 `restart`，不要只重启 Qt、NVIDIA 网关或某个传感器节点。

上面固定使用当前这套地图。以后要加载最近一次完整建图结果，可把 `--map-set` 后的路径
换成 `/home/slam/robot_j6m_ws_navigation_20260907/global_maps/map_sets/latest`；
`latest` 会随新地图保存而变化。

### 3. 一键停止完整程序

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh stop </dev/null
```

停止流程取消当前导航并暂停导航，关闭 AGX 的 Qt/视觉/感知伴随进程和硬件网关，
关闭 J6M 导航及本次 BPU 服务，并校验进程归属、ROS 注册和 CAN 端口释放。
等待命令返回 `0`，并看到：

```text
Dual-host shutdown complete: managed NVIDIA PID records, ROS registrations, CAN ownership and the J6M stack are clear.
```

完整停机可能需要数分钟；等待它返回后再启动。不要同时执行多个启停命令。
正常关闭 Qt 也会触发主栈退出；需要明确确认两端均已停止时，以本节 `stop` 的结果为准。
若停止返回非零，先查看它报告的残留或远端不可达原因，不能把窗口消失当作两端已停止。
上述命令只重启/停止项目进程，不重启两台计算机；若以后完成本候选版的现场授权，启停流程
不会自行清除其授权标记。

### 4. 状态、运行检查和日志

完整运行状态与严格数据流检查（检查本身不会停止服务）：

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh status </dev/null
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh check --runtime </dev/null
```

轻量服务状态和最近日志：

```bash
systemctl --user show autolabor-navigation-20260907.service -p ActiveState -p MainPID
journalctl _SYSTEMD_USER_UNIT=autolabor-navigation-20260907.service -n 100 --no-pager
```

AGX 日志在本目录 `log/dual_host_launcher_*/`、`log/nvidia_ui_*/` 和 `log/ros/`；
J6M 日志在 `/map/robot_j6m_navigation_20260907/logs/`。
启动失败时按日志排查网络、传感器或检查失败项，再使用完整重启入口；不要绕过检查或手改 ready 标记。
服务停止后，`status` 因 ROS master/节点已退出而返回非零属于预期；停止是否成功以
`stop` 返回值及上述服务状态为准。

### 5. 静态地图启动后的操作

每次完整冷启动都需要本次车辆的真实初始位姿。在启动命令返回成功、Qt 地图显示
`READY` 后，由操作员点击“② 设置初始位姿”，在地图上按车辆实际位置和车头朝向拖动，
等待定位状态变为 `LOCALIZED` 后再发起新任务。本次已完成初值且定位正常时无需重复设置。
程序不会自动复用旧初值或恢复旧导航目标。

当前配置中的主运动门为 `MOTION_ENABLED=true`、最终线速上限 `1.60 m/s`，
默认导航前进/倒车上限为 `0.80/0.30 m/s`。2026-09-10 用户已要求持久开启
`FOD_MOTION_ENABLED=true`，两端配置已同步；下一次正常完整启动即加载。
本独立工作树已于 2026-09-08 按用户要求创建自己的运动授权标记，并完整冷重启核对生效；
正常启停保留授权。静态定位、传感器、急停、失联和任务入口检查继续生效，启动不自动恢复旧任务。
当前配置不需要额外追加 `--authorize-fod-motion`。FOD仍需由操作员在Qt发起清扫或
视觉伺服任务；语音采集、AI解析和AI控制仍按Qt内各自的授权流程操作。

仅在建图或明确需要无图增量里程计时，使用以下独立模式：

```bash
# 已停止时，无图启动
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh start </dev/null

# 已运行时，完整重启切换到无图模式
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh restart </dev/null
```

## 历史变更记录（保留当时状态，日常启停以上节为准）

2026-09-06 双感知接入：修改前已保存 GitHub 备份分支/标签和本地完整源码副本。
已按用户确认的左目安装几何接入 FCOS＋ZED 深度、J6M CenterPoint 候选链路；
真实 RGB-D＋Qt 并行实测约10–14 Hz，997项测试通过，J6M current=20260906_152402。
MID360目前无网络载波，真实点云验收未完成；学习型障碍物控制接入关闭，正式垃圾模型保留。
最后所有测试与导航服务均停止，主运动配置true、FOD=false、1.60上限及既有授权标记保留。
架构、安装参数、实测和回退见 [双机感知接入记录](DUAL_PERCEPTION_20260906.md)。
下方 FCOS 28.22 Hz 为历史 RGB-only 测试，不能替代本轮深度/导航验收。

2026-09-06 12:39：FCOS 已改为 BPU 模型常驻，移除旧 2 秒取帧限制，默认最高 30 Hz。
独立实机测试：15 Hz 相机识别 14.90 Hz；30 Hz RGB 相机识别 28.22 Hz，结果源帧年龄
平均 85 ms。正常导航相机仍为原 15 Hz，完整导航并行性能未验收。代码、实测和启动/回退见
[FCOS 性能优化记录](FCOS_PERFORMANCE_20260906.md)。本轮进入时导航已停止，测试结束后
相机/Qt/BPU 也已退出；没有启动导航或运动。主运动配置 true、FOD=false、授权标记保留，
J6M 候选导航 release 仍为 20260905_160700。下方运行会话描述均为历史。

2026-09-06 00:13：按用户明确授权及现场确认，主运动门已开启并冷重启实际生效，最终线速
上限 1.6 m/s，FOD 运动仍关闭，全部安全保护保留。静态地图与持续 BPU 已显示；
随后已收到初始位姿并实测 LOCALIZED，没有自动发车。见 [运动授权记录](MOTION_AUTHORIZATION_20260906.md)。
下方 false/等待现场确认的描述为历史状态。

本目录为 `/home/slam/robot_j6m_ws_navigation_20260907`，原项目不应改动。
23:21：已再次按要求关闭旧 Qt，带原静态地图冷重启 Qt/导航并恢复持续 BPU，地图与框图已显示。
静止检查通过，当前等待新的初始位姿；最新状态见
[静态地图重启记录](STATIC_QT_RESTART_20260905.md)。

22:42：BPU 到点卡住已定位为旧演示时限，用户要求持续运行后已修复两端截止。
实测同一进程超过 11 分钟/340 帧仍更新，当前保持持续运行，导航未重启。
伴随入口现在无参数默认持续模式，不再加 `--seconds 600`；新状态和方法见
[持续 BPU 修复记录](CONTINUOUS_BPU_20260905.md)。下文到点退出是历史记录。

22:08 后续：用户已明确要求启动完整导航，并要求综合页显示 BPU。综合页已显示真实 BPU
检测框图，完整冷启动及 20 秒静止链路检查通过；当前候选导航运行、原版停止，等待初始位姿。
实验桥约 22:16 到期后保留旧图，正式 YOLO 后端未切换。最新状态、启动/切回方法以
[综合页 BPU 接续记录](FULL_NAV_BPU_OVERVIEW_20260905.md) 为准。
以下 21:16 及更早的“全部停止”描述是当时状态，不是本次交付状态。运动仍未授权。

21:16 后续：导航 Qt 已新增可选“BPU 预览”页并完成真实 ZED/J6M 显示及暂停/恢复验证，
不等同于原 YOLO/五材质后端已迁移。当前全部测试进程已停止；入口、截图和限制见
[Qt BPU 验证记录](experiments/j6m_bpu_20260905/QT_PREVIEW_RESULTS.md)。原项目与导航 release 未变。
当前结果、限制和回退流程以 [OPTIMIZATION_REPORT.md](OPTIMIZATION_REPORT.md) 为准；
下方原 README 保留作历史资料，**其绝对路径、版本号、性能和实车验收结论不代表本候选版**。
所有候选版操作均通过 `scripts/optimized.sh` 的只读根文件系统隔离入口进行。

2026-09-05 16:59 已按用户要求启动完整导航并保持静止：
`MOTION_ENABLED=false`、`FOD_MOTION_ENABLED=false`，地图已显示。
17:08:57 后收到现场初始位姿，代价地图已发布；17:11 已能进入 LOCALIZED，
但短时窗口仍有 DEGRADED/ALIGNING，尚不能判定定位稳定性通过，详见报告。
18:22 续测因左轮小幅非零反馈安全中止，双机栈已停止，原版也停止；
相机有近距离遮挡。详见 [静止续测记录](STATIONARY_FOLLOWUP_20260905.md)。
下列静止启动方式仅供现场确认安全问题后使用；当前不要自动重启。避障、急停和失联停车保护均保留。
本副本没有复制 `runtime/motion_authorized.ok`，没有发送导航目标或执行移动测试。
以后首次运动前仍需确认区域、速度上限、现场急停和定位/传感器状态，不能直接开放运动。

19:27 后续：用户确认完全静止；BPU 迁移已完成参考 FCOS 的板端离线试跑、原模型 ONNX
导出及 30 项浮点一致性检查，但尚未生产切换、尚无 GPU 节省量实测。
当前缺少 x86 OpenExplorer 量化编译环境，详情见
[BPU 实验阶段结果](experiments/j6m_bpu_20260905/RESULTS.md)。本轮没有重启相机或导航。

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh start \
  --map-set /home/slam/robot_j6m_ws_navigation_20260907/global_maps/map_sets/latest
```

仅当另外授权本次 FOD 运动且已完成其安全检查时，才在上面的启动命令末尾加
`--authorize-fod-motion </dev/null`；此参数不绕过现场运动授权门，也不跨重启继承。

```bash
/home/slam/robot_j6m_ws_navigation_20260907/scripts/optimized.sh stop </dev/null
```

---

# 原项目历史 README（以下非候选版运行指令）

这是从 `/home/slam/robot_ws` 当前工作树提取出的独立 ROS Noetic 工作空间。原工作空间及其 68 项未提交改动没有被修改；新目录不包含旧 Git 历史，也没有复制旧 `build`、`devel`、日志、rosbag 或虚拟环境。

## 当前状态

- NVIDIA 端 23 个包已用 Release 配置编译通过；当前静态检查结果汇总为 936 项通过、
  0 错误、0 失败、0 跳过。
- `fast_lio_localization` 已通过编译、相关测试和现有 bag 重放验证；覆盖清扫的几何规划、
  已知区域持久化、多区域队列、Qt、静态地图启动、暂停桥和部署契约测试均已纳入同一
  测试汇总。
- J6M Ubuntu 20.04/ROS Noetic chroot 已存在于 `/map/autolabor_runtime/rootfs`。
- J6M `current` 当前实测指向版本 `20260904_163527`；本轮固定档位 TEB、直接 Hybrid A*
  线间转场和入口目标区域机制已经部署。local costmap 为 `20 × 20 m`、
  `0.10 m` 分辨率、`10/11 m` 障碍标记/射线清除距离；静态 TEB 普通导航/扫掠基线前视为
  `4 m`，Hybrid 固定档位前视为 `2 m`，并启用 `control_look_ahead_poses=2`。三次实车实验后
  已确认旧版首线 Navfn 分支错误复用了 `2 m` Hybrid 前视；当前版本已改为继承普通导航的
  `4 m` 基线，并将 Hybrid 无进展窗口和异常取消后的重试等待都设为 `2.0 s`。NVIDIA/J6M
  构建与远端安装态健康检查均通过；关键源码与 install-space SHA-256 一致，时钟中点偏差
  `-3 ms`。2026-09-04 曾用 `latest` 地图完整冷启动并完成三次实车覆盖记录；三轮共 8 次线间
  转场均最终完成，但 6 次触发偏离、无进展或搜索失败恢复，旧版固定 10 s 等待累计约 80 s。
  更早两轮暂停还暴露了固定倒车反号候选和 1.20 m 前进距离后置拒绝门；该距离门已删除，
  恢复仍受 4.0 m总长、碰撞、曲率和入口合同约束。新 release 随后已完成静态地图冷启动、
  Qt 目视和两轮实车观察，但操作员前进上限仍为 1.10 m/s，尚未完成受限低速实车验收。
- 当前本地覆盖源码不再预计算任务级可执行 Hybrid 全局轨迹：首入口先限制在静态已知自由
  最短距离 `+0.30 m` 的端点候选带，再用无路径 Dubins 秒级代理的确定性 beam search
  联合决定任意清扫线顺序/方向，不再强制物理相邻；每个区域首线用一个 Navfn + TEB 普通
  导航 action 入场，同一区域
  后续换行从实时位姿一次直接 Hybrid A* 到下一入口。完整连接按 cusp 拆成固定档位的
  move_base action，每段都由 TEB 闭环跟踪，cusp 换挡前确认实测零速；输出 mux 只校验
  TEB 指令新鲜度、档位、曲率及全局插件的安全许可，不再实现任何自定义路径跟踪控制律。
  cusp 零速后先检查实测位姿能否以同档切向且不小于 1.35 m 半径接回缓存后缀；可接就
  继续，不可接才从实测位姿到原最终入口重算完整剩余路径，cusp 本身不是异常触发器。
  全局插件以 1 Hz 校验未来 3 m costmap，失效时 mux 立即零速并由管理器从实时位姿到最终
  入口整段重算。Hybrid 最终入口搜索区域放宽为 `0.30 m / 20°`，清扫前使用
  `0.40 m / 0.40 m / 25°` 的位置/横向/航向入场硬门；中间 cusp 仍为
  `0.25 m / 0.20 rad`。超差时使用倒车优先且限制总长的
  Hybrid 恢复；当前路径连续偏离会精确取消并从实时位姿重算。覆盖、Hybrid、TEB 和 launch
  已统一为 `1.35 m` 最小转弯半径，TEB 输出端另做硬曲率投影。本地 Qt、ROS 消息和 J6M
  控制链源码已完成适配；J6M 控制链已随 release `20260904_163527` 部署。与仅把区内
  转场改为 Navfn + TEB、同时将 TEB 前视改为 8 m 的同图同路线 A/B 仿真相比，当前架构
  的转场总时间为 `55.498 s`（其中包含一次 `21.000 s` 的入口恢复），对照为
  `308.510 s`；因此 8 m Navfn 对照没有进入生产。详见
  [当前覆盖导航架构](docs/COVERAGE_NAVIGATION_ARCHITECTURE_20260903.md)和
  [当前 TEB 仿真验证](coverage_gz_sim_tree/TEB_FIXED_GEAR_VALIDATION_20260904.md)，完整 A/B
  数据见 [Navfn+TEB 转场对比](coverage_gz_sim_navfn_teb_tree/NAVFN_TEB_TRANSITION_COMPARISON_20260904.md)。首轮当前
  架构实车故障的路径、时间线和日志判读见
  [2026-09-04 实车实验记录](docs/COVERAGE_REAL_ROBOT_EXPERIMENT_20260904.md)。39 次旧转场
  数据使用已删除的自定义跟踪器，只保留为历史对照。
- release `20260904_163527` 在 17:32/17:56 又完成两轮实车观察。第一轮因一批行人阻挡使
  TEB/move_base 中止；车辆已到清扫线另一端附近，但 sweep action 的异常终态先被返回为
  `blocked`，没有再执行有向完成复核，重试遂错误要求返回约 8.7 m 外的原入口，并被 4.0 m
  局部恢复包络拒绝。行人离开后人工恢复仍不能改变这一状态。第二轮无人阻挡对照用
  100.16 s 完成 3 条线，2.0 s无进展门成功处理一次 TEB 近车致命代价；两次转场仍用
  21.69/32.55 s并记录 36 次固定档位反号候选归零。上述两轮前进上限均为 1.10 m/s，
  只作为异常/恢复证据，不属于不高于 0.30 m/s 的受限低速验收。第一轮暂停后还发生一次
  ZED `-6` 退出，经 required vision 和 `wait -n` 生命周期连锁关闭 Qt 与双机栈；Qt 本身
  没有崩溃栈。详细证据仍见上述实车实验记录。2026-09-06 候选源码已修正清扫中断后
  的原入口重试，改为保留连续进度并续扫剩余直线；该修正尚未部署或做实车验收，见
  [清扫中断恢复修正](docs/COVERAGE_SWEEP_RESUME_20260906.md)。
- 两机 ROS 普通消息和 Livox 自定义消息已在当前临时网段双向验证。
- J6M relay、FAST-LIO、避障融合、增强点云、move_base 与 FOD 仲裁已在实机数据流中完整拉起，并通过连续启停清理验证。
- 三地图建图、跨帧静态过滤和地图同步已完成 bag 验证；当前 `latest` 为
  `map_20260827_184123`。已知三维图定位采用 FAST-LIO
  高频里程计加低频多尺度 ICP。旧版覆盖清扫 V1 已完成静态地图冷启动、Qt 目视和低速
  实车分段验收；当前每区首线与普通点到点使用 Navfn + TEB，区内换行使用直接 Hybrid A*
  并由 TEB 跟踪固定档位 cusp action，精确扫掠仍由 TEB 强制跟踪清扫线。新架构已通过本地编译和离线
  测试；首轮操作员参数实车实验已经暴露倒车固定档位 TEB 反号重置和恢复候选后置拒绝，尚未
  完成整轮或通过低速验收。旧版现场整轮任务曾因人群封路、雷达被遮挡和操作员遥控接管而安全
  暂停。

Hybrid A* 的搜索状态、g/h 代价、Reeds–Shepp 候选选择、历史完整路线重评分方案和参数归属，
见 [docs/HYBRID_ASTAR_COST_CALCULATION.txt](docs/HYBRID_ASTAR_COST_CALCULATION.txt)。该文档
使用纯文本分式和 Unicode 数学符号，不依赖 Markdown 数学渲染。

## 机器分工

NVIDIA：MID360 网口驱动、USB-CAN/M2、前后 LD19、ZED、可切换视觉模型、Qt/RViz，以及最终 `/cmd_vel` 看门狗。

J6M：ROS master、Livox topic relay、FAST-LIO、高频里程计上的已知地图 ICP 定位、
MID360/LD19 避障融合、map_server、move_base + TEB、FOD 安全仲裁。

原 `/home/slam/robot_ws` 继续承担机场 GPS 模式；不要用其中的旧一体化脚本启动本双机模式。

当前视觉配置临时选择外部 `/home/slam/LocateAnything` 中的
`nvidia/LocateAnything-3B`；原 YOLO11-GAM 权重和运行环境未删除。视觉推理实际在
NVIDIA 执行，J6M 只接收 `/fod/detections` 和活动模型契约，不保存模型副本。
LocateAnything 当前只用于识别显示：其逐框置信度未校准、实测延迟为数秒，适配器
固定关闭运动资格并不向 J6M 提供可用的逐框深度。Qt 显示侧另以检测源帧时间戳匹配
ZED 注册深度和 CameraInfo，在框内做保守点云聚类、异常值剔除并显示簇深度中位数；
该显示结果只发布到 `/fod/vision/results`。恢复运动型视觉伺服前应把后端切回已验收的
YOLO，或先完成 LocateAnything 的标注校准和实时性验收。

Qt“视觉”页右侧的“视觉识别模型切换”可在 LocateAnything-3B（唯一 `trash` 类）、
YOLO11-GAM（`best6.pt`，五类）与 `detect and classify`（单类 YOLO11-GAM 检测后
YOLO11-cls 五材质分类）之间选择。只有视觉控制已停车、覆盖任务和 move_base
目标均为空、状态新鲜且里程计确认零速时才能应用；后台会再次独立校验模型 SHA、类别
契约和停车状态，然后执行双机完整冷重启。当前静态地图模式会保留，但一次性的
`--authorize-fod-motion` 不会跨重启继承。

## 第一次接线与配置

在 NVIDIA 主机：

1. WCH USB 转网口适配器（MAC `50:54:7B:E3:C9:10`）直连 MID360，NVIDIA 为 `192.168.1.50`，MID360 为 `192.168.1.112`。
2. ASIX USB 千兆网口（当前永久 MAC `6C:1F:F7:C4:96:B8`，USB `0B95:1790` / `000000000011CA`）接入 USB 扩展坞，扩展坞 RJ45 接交换机；J6M 也连接该交换机。NVIDIA 为 `192.168.10.50`，J6M 为 `192.168.10.100`。
3. USB-CAN、前 LD19、后 LD19 均连接 NVIDIA。
4. ZED 2 必须接在真正的 USB 3.x 数据口；`lsusb -t` 中视频端必须显示 `5000M`
   或更高，`480M` 只代表 USB 2.0 降级，SDK 不会正常出图。
5. 用 VS Code 编辑 [dual_host.env](/home/slam/robot_j6m_ws/config/dual_host.env)，不要猜串口。

当前 MID360 安装外参以底盘 `base_link` 为参考：X 向车头 `+0.20 m`、Y 为 `0.0 m`、Z 为 `+1.00 m`，姿态与车体同向。前后 LD19 分别位于
`(+0.46, 0, 0.20) m` 和 `(-0.46, 0, 0.20) m`，各自只保留朝车外的
`120°` 有效视场。更换安装位置后应同步修改 `dual_host.env` 中的外参，再重新部署并重启 J6M 栈。

导航避障点云当前会删除 `base_link` 中 `X=[-0.75,+0.75] m`、`Y=[-0.50,+0.50] m` 的 `1.5×1.0 m` 车体矩形内部点（含边界），保留矩形外且符合原有 `0.5–12.0 m` 距离和高度条件的点。矩形过滤在 MID360 外参变换之后执行，因此已包含雷达相对底盘前移 `0.20 m` 的偏置。范围由 `MID360_CROP_*` 配置控制。

识别串口：

```bash
cd /home/slam/robot_j6m_ws
./scripts/discover_devices.sh
```

本车已通过“只拔车头雷达”的方式确认固定 USB 物理口：`1-4.4` 为车头
LD19、`1-4.3` 为车尾 LD19。两只 CH341 的 USB 序列信息相同，因此使用物理口
生成可读的稳定别名；首次配置或重装系统后执行：

```bash
./scripts/install_dual_lidar_udev.sh
./scripts/install_zed_udev.sh
```

第二条命令一次性安装 ZED 的 `video` 组权限和开机后定向 coldplug 服务。该服务等待
Jetson 首轮 udev 枚举稳定后、NetworkManager 启动前，加载 ASIX/WCH、FTDI、CH341 和
UVC 驱动，并只对本车配置中 USB ID 与序列号匹配的网卡以及已知传感器重新触发 udev。
MID360 专用 WCH 网卡若仍无载波，还会只重置这一精确设备一次。它同时解决 ZED usbfs
（以及内核生成时的 hidraw）节点遗留为 `root:root 0600`、CAN/LD19 驱动未绑定和网卡
冷启动卡死的问题。SDK 4 可直接使用 f781 usbfs，因此 hidraw 未生成本身不作为启动失败条件。
它需要管理员密码；项目的一键启动命令本身不会静默提权。

为降低断电重启复发率，应先给交换机、J6M、MID360 和有源 USB 扩展坞供电并等待链路灯
稳定，再启动 NVIDIA；ZED 保持在原生 USB 3.x 数据口，两张网卡和串口设备保持当前物理口。
安装后可用 `systemctl is-enabled autolabor-zed-coldplug.service` 确认服务为 `enabled`。

运行配置使用 `/dev/autolabor/lidar_front` 和 `/dev/autolabor/lidar_rear`。
只要两个 USB 插口保持不变，`/dev/ttyUSBn` 如何变化都不会交换前后角色；改变接线后
必须重新做单设备插拔确认。确认后才把 `CAN_PORT_CONFIRMED`、
`DUAL_LIDAR_PORTS_CONFIRMED` 改成 `true`。

若输出包含 `IN_USE_BY_PID`，先明确停止占用该设备的旧 `robot_ws`/串口进程；新网关会拒绝冲突，不会自动杀进程。

交换机、J6M 和 MID360 均已连接、供电后，在 NVIDIA 首次配置时执行一次：

```bash
sudo /home/slam/robot_j6m_ws/scripts/configure_network.sh --apply
/home/slam/robot_j6m_ws/scripts/network_check.sh
```

该脚本先验证 MID360，再切换 J6M 地址；Wi-Fi 默认路由不会交给机器人网口。

## 一键启动和运行模式

每次启动先给交换机、J6M 和 MID360 供电，并确认 ASIX USB 网卡经扩展坞到交换机、
J6M 到交换机、MID360 专用 USB 网卡到 MID360 的链路灯均已亮。不要按可能变化的
`eth0/eth1/eth2` 名称判断 USB 网卡。启动器先按永久 MAC 识别；MAC 变化时只允许用配置中
完全匹配且唯一的 USB VID:PID + 序列号兜底，不会把另一个现存 `ethN` 误认成目标网卡。

以下命令均在 NVIDIA 主机执行。

启动器会先运行 `scripts/zed_camera_check.sh`，校验序列号、USB 3.x 速率和当前用户
访问权限；ZED 启用时还必须收到 `/fod_camera/image_raw` 与注册深度首帧才会写入
ready。可选 LD19 或检测结果短时缺流仍按降级告警处理，但“ZED 节点存在、实际无图”
不再算启动成功。

### 一键命令总览

以下命令使用绝对路径，可以从任意目录执行。末尾的 `</dev/null` 只表示启动命令不读取
终端标准输入；完整进程树仍由 transient `autolabor-dual-host.service` 托管，它不会
跳过模型、定位、运动授权、急停或其他安全检查。

无静态地图、无本次视觉运动授权：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --start </dev/null
```

从完全停止状态加载最近静态地图，但不额外授予视觉运动权限：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --start \
  --map-set /home/slam/robot_j6m_ws/global_maps/map_sets/latest </dev/null
```

从完全停止状态加载最近静态地图，并且只为本次托管运行授予 FOD 视觉运动权限：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --start --map-set /home/slam/robot_j6m_ws/global_maps/map_sets/latest --authorize-fod-motion </dev/null
```

这是当前推荐的视觉控制实验一键启动命令。Qt 窗口出现只表示图形进程已经拉起，不能据此
判断整条双机链启动成功；必须等待命令以状态 `0` 返回，并看到：

```text
Dual-host project is ready and managed by autolabor-dual-host.service.
```

在这行成功提示出现前不要发送 `/initialpose` 或进入视觉模式。若终端出现
`FAIL Summary: ... failures`，启动器会按 fail-closed 规则同步关闭 Qt、NVIDIA 网关和 J6M，
此时不是 Qt 闪退。先检查已有测试结果：

```bash
cd /home/slam/robot_j6m_ws
catkin_test_results --all build/test_results
```

修复并重新运行对应测试，确认汇总为 `0 errors, 0 failures` 后，再原样执行上面的一键启动
命令。不要删除失败 XML、修改 ready 标记或绕过 `health_check.sh` 强行启动。

如果双机栈已经运行，必须完整冷重启才能切换为同样的静态地图＋本次视觉授权模式：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --restart \
  --map-set /home/slam/robot_j6m_ws/global_maps/map_sets/latest \
  --authorize-fod-motion </dev/null
```

查询状态和同步停止两端：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --status </dev/null
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --stop </dev/null
```

`--authorize-fod-motion` 是一次性运行覆盖：它让本次 NVIDIA/J6M 进程看到
`FOD_MOTION_ENABLED=true`，但不修改 `config/dual_host.env`。停止本次服务后该覆盖即失效。
该参数要求持久配置中的 `MOTION_ENABLED=true`，并要求
`runtime/motion_authorized.ok` 已由现场安全确认流程创建；缺少任一条件时启动会拒绝继续。
它只授予控制器通过全部预检后输出非零速度的资格，不会自动进入视觉行驶。静态地图模式
下的 move_base 导航和覆盖清扫仍必须根据车辆真实位置发送 `/initialpose` 并等待
`LOCALIZED`；视觉伺服本身使用本次启动的局部 `/odom`，不依赖 GPS 或全局定位。
由操作员在 Qt“视觉行驶模式”中点击“立即单独启动”后，最近有效深度 FOD 不小于
`5 m`、数据过期、急停或任一控制权/反馈检查失败时都保持零速。“启用智能控制”属于
可选相机图像质量控制，不是视觉行驶入口。Qt“视觉”页可在控制器停车时将目标锁定阈值调为
`0.25–0.95`（默认 `0.30`，冷重启恢复默认）。该页只对白色/浅色侧栏使用黑色文字；
相机画面、彩色按钮和安全告警等有色背景保留原字色。周期性 raw CAN 安全查询只由
NVIDIA 的 M2 驱动发出：平均尝试率限制为 `3.0 Hz`，周期加入 ±20% 去同步抖动，每项
安全状态最多重试 4 次后公平轮转；J6M 视觉控制器只监听回包，`8.00 s` 未更新即中止，
明确的不安全回复仍会立即中止。

### 视觉控制（定点清扫）实车使用

视觉行驶不会随开机或一键启动自动生效。完整条件是：主运动门为
`MOTION_ENABLED=true`、`runtime/motion_authorized.ok` 存在、本次启动带
`--authorize-fod-motion`、ZED/YOLO/注册深度/局部 odom/轮角/CAN 安全状态均新鲜，最后
再由操作员显式进入视觉模式。少一个条件都保持零速。

测试前必须确认车辆架空或位于封闭净空测试区、人员远离车轮、实体急停可用、CAN
物理端口已确认；当前默认接近和盲区速度均为 `0.20 m/s`。当前视觉命令不经过
move_base、TEB 或 costmap 障碍规划，MID360/LD19 的导航避障不会替视觉模式绕障或停车，
因此必须清空车辆前方至少 `7 m`，不能把本功能当作具备避障能力的自主导航。

推荐从完全停止状态启动：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --start \
  --map-set /home/slam/robot_j6m_ws/global_maps/map_sets/latest \
  --authorize-fod-motion </dev/null
```

若已启动但漏了 `--authorize-fod-motion`，不能在运行中补授权，必须用上文的
`--restart --map-set ... --authorize-fod-motion` 完整冷重启。启动返回
`Health check passed (--runtime)` 后，静态定位可能仍为 `WAITING_INITIAL_POSE`：这会阻止
move_base/覆盖导航，但不会单独阻止视觉伺服，因为视觉阶段只使用局部 `/odom`。不要把
这种视觉可用性误写成车辆已经完成 `map` 全局定位。

Qt 操作入口：

1. 打开“视觉”页，确认相机、YOLO、深度和视觉控制器状态均在线；
2. 需要时在停车状态调整“目标锁定置信度”，范围 `0.25–0.95`，默认 `0.30`；
3. 点击“立即单独启动”进入视觉模式；“启用智能控制”只控制相机图像质量，不会授权行驶；
4. 需要停车时点击“退出视觉模式并恢复相对导航”。

也可以在 NVIDIA 终端通过模式仲裁器操作。联动模式下不要直接调用
`/fod_visual_servo/set_enabled`：

```bash
cd /home/slam/robot_j6m_ws
source scripts/load_config.sh
source scripts/setup_env.sh

./scripts/fod_mode.sh status
./scripts/fod_mode.sh start
./scripts/fod_mode.sh watch
./scripts/fod_mode.sh stop
```

正常状态序列为：

```text
DISABLED -> PRECHECK -> ACQUIRE -> APPROACH
         -> EDGE_ARMED -> LOSS_CONFIRM -> STEER_SETTLE
         -> BLIND_ADVANCE -> FINAL_STOP -> COMPLETE
```

常用只读监控：

```bash
rostopic echo /fod_visual_servo/status
rostopic echo /fod_navigation_mode/status
rostopic echo /cmd_vel_safe
rostopic echo /cmd_vel
```

`/fod_visual_servo/status` 中应重点看 `state/reason`、`raw_can_age_sec`、
`detection_age_sec`、`odom_age_sec`、`wheel_angle_age_sec`、`target_depth_m`、
`horizontal_error`、`vertical_fraction` 和实际命令。原始 CAN 四项查询只由
`/m2_driver` 负责，平均尝试率 `3.0 Hz`、周期抖动 ±20%、每项最多重试 4 次；视觉端
`8.0 s` 没有新回复会停车，明确急停回复立即停车。同一物体偶尔被模型同时标成两个类别
时，只有框 IoU 不低于 `0.80`、锚点距离不超过画面对角线 `0.02` 且注册深度相差不超过
`0.15 m` 才作为同一几何目标继续跟踪；两个真实相邻目标仍按歧义停车。

当前底部门限仍保持 `bottom_fraction=0.88`。如果目标在到达画面底部中央前被车体前缘
遮挡，状态会以 `target was lost before reaching the bottom gate` 中止；按现场决定通过
调整相机安装角度保证目标能进入底部门，不要为绕过机械遮挡直接放宽该安全门。任何
`ABORT` 都会锁存零速；排除原因后先执行 `./scripts/fod_mode.sh stop` 明确退出，再开始下一轮。

整套双机栈停止仍只用统一入口：

```bash
/home/slam/robot_j6m_ws/scripts/start_dual_host.sh --stop </dev/null
```

### AI 语音控制与本地 ASR

以下以2026-09-12本工作区`robot_j6m_ws_vision_0911`源码为准。AI/MCP、Qt和ASR在NVIDIA，
覆盖管理器、move_base/TEB和FOD仲裁/视觉控制在J6M。AI复用已有控制入口，不直接发速度，
不修改Qt综合页手动导航逻辑。专项说明见[sweeper_mcp说明](src/sweeper_mcp/README.md)。

#### 三项授权与会话

三项授权和智能监听每次冷启动都默认关闭，相互独立：

| 授权 | 作用 | 关闭时 |
|---|---|---|
| 语音输入 | 允许本地ASR，授权后先异步加载/静音预热模型；录音仍需另行开始 | 麦克风不开启；撤权停止采集并废弃迟到识别，手工文字不受此门限制 |
| AI语义解析 | 允许向云端发送识别文字/手工文字及脱敏任务结果 | 文本只在本地显示，不调用云端；撤权取消当前AI任务并关闭控制授权 |
| AI控制 | 允许已校验计划调用变更类MCP工具 | 仅预览，不执行机器人动作；撤权取消当前AI所属任务 |

Qt与AI节点每次启动使用随机私有会话令牌；变更类MCP调用另需节点内部能力令牌。
2026-09-11已删除“Qt心跳超过3秒自动撤销全部授权并取消任务”的逻辑。兼容的`heartbeat`
接口只作一次性认证，`ui_session_alive`表示会话已认证；Qt确认后不再周期调用。
状态发布定时器不再执行超时取消。主动取消、主动撤权、节点关闭清理仍保留。

这不等于删除底盘速度看门狗、急停、定位、传感器、避障、主运动/FOD授权或J6M对真正
AI导航后端失联的GoalID租约保护。关闭Qt仍由统一生命周期关闭AI和主链；不能只换新Qt
而继续连接旧AI节点。AI授权不会替操作员解除急停，也不会给冷启动系统发送初始位姿。

#### 本地ASR、合句和上下文

Qt使用NVIDIA本机Whisper，不上传原始音频；`sweeper_ai`通过JSON-lines托管隔离ASR worker。
worker没有ROS、云端密钥、Qt令牌或MCP控制能力。模型可选`small`、`medium`、`large`，
默认`medium`，`large`对应`large-v3`。本工作区checkpoint：

```text
runtime/asr/models/small.pt
runtime/asr/models/medium.pt
runtime/asr/models/large-v3.pt
```

首次安装创建`runtime/asr/venv`，使用适配JetPack的CUDA PyTorch和固定Whisper版本；模型
下载到`.partial`，SHA256通过后才原子改名。运行中的worker不会联网补下载缺失模型。

```bash
./scripts/optimized.sh run bash scripts/install_whisper_asr.sh
```

私有配置为Git忽略的`src/sweeper_mcp/config/sweeper_mcp.yaml`，必须由当前用户持有且
权限0600；禁止将含密钥的配置`rosparam load`到共享master。`input_device: auto`或空值
只读枚举ALSA capture，优先USB麦克风，使用稳定card ID；不选择monitor或Jetson APE虚拟端点。

手动录音为“开始录音→停止并识别”；智能语音需另行确认启用，二者互斥。模型仅在录音、
监听、识别均空闲时切换。LOADING预热阶段不允许开麦。

智能语音先做能量/WebRTC人声检测、平稳噪声/置信度/重复输出过滤，再按约1秒静音切出
音频段；识别后交给`VoiceTurnBuffer`合句，不是partial-token流式转写。默认时序：

- 普通查询/澄清补答等待1.5秒；运动/清扫动作句等待3秒；带“先/然后/之后”等连续动作
  或未完尾部等待4秒；孤立短片段6秒过期。对应`turn_quiet_s/turn_command_quiet_s/turn_incomplete_s/turn_fragment_ttl_s`。
- 等后续采集及已采集片段识别完成，语气词不作为指令；“停止/取消/暂停”等短指令不因字数被过滤。
- 可说“说完了”提交草稿；最近3轮、60秒上下文支持区域补答，已执行任务不作为待执行步骤重放。
- 完整轮次进入最多8条FIFO，前一任务结束后再处理下一条；排队超过30秒的语音作为陈旧指令丢弃。
- 停止监听、撤销语音/解析授权、取消任务或节点关闭清除相应草稿/排队结果；控制授权变化也清空
  未派发语音，避免旧预览口令在事后升级为执行。

2026-09-12修复了完整动作前半句在1.6/2.5秒停顿后提前派发的问题。等待有明确上限，
不是无限录音；超过3/4秒的停顿仍可能成为新轮次。此为合句策略，不代表Whisper识别准确率提升。

#### MCP工具全表：5个只读、10个变更

权威定义为[tools.py](src/sweeper_mcp/src/sweeper_mcp/tools.py)，ROS实现为
[ros_backend.py](src/sweeper_mcp/src/sweeper_mcp/ros_backend.py)。无参数工具必须传`{}`。
所有工具拒绝未知字段、错误类型和非有限数；变更工具需要AI控制能力令牌。

| 工具 | 类型 | 参数 | 实际功能/边界 |
|---|---|---|---|
| `get_robot_status` | 只读 | 可选`capture_map_pose: bool`，默认false | 查询机器人/安全状态；true时额外采集可信map位姿，不发送目标 |
| `get_navigation_status` | 只读 | `{}` | 查询AI持有的确切GoalID，兼顾该目标监督；不以别人最新目标代替 |
| `list_saved_coverage_regions` | 只读 | `{}` | 查询当前地图匹配的区域名称与UUID |
| `get_coverage_status` | 只读 | `{}` | 查询覆盖状态、批次、归属、地图摘要及定位/底盘/避障就绪 |
| `get_visual_servo_status` | 只读 | `{}` | 查询模式、视觉状态/活动标志、AI归属、完成协议、本次session ID/result及持久完成回执 |
| `navigate_relative` | 变更 | 必填`forward_m,left_m`；可选`delta_yaw_deg` | 未给转角时按新鲜map定位换算位置，最终朝向不限；给转角时保留原相对位姿语义；前/左各[-30,30]m，角度[-180,180]° |
| `navigate_map_pose` | 变更 | 必填`x_m,y_m`；可选`yaw_deg,expected_map_digest` | 导航到明确map点；省略yaw则朝向不限，明确yaw[-180,180]°则必须对齐，位置须在有效空闲地图内；摘要用于冻结返回点的地图绑定 |
| `cancel_navigation` | 变更 | `{}` | 只精确取消当前AI GoalID，不取消Qt手动目标或覆盖全部目标 |
| `start_spot_cleaning` | 变更 | `{}` | 检查完成协议后经原FOD仲裁启动，记录新会话ID及完成序号基线；无目标接管不算完成 |
| `stop_spot_cleaning` | 变更 | `{}` | 新鲜状态必须仍匹配AI持有的视觉会话；经原仲裁器停车/退出，不停止其他会话 |
| `start_coverage_cleaning` | 变更 | 必填`regions`；其余见下表 | 经`/coverage/start_batch`顺序清扫已保存区域，包含入场导航 |
| `pause_coverage` | 变更 | `{}` | 经`/coverage/set_paused=true`暂停AI当前覆盖批次 |
| `resume_coverage` | 变更 | `{}` | 经`/coverage/set_paused=false`请求恢复，仍受安全条件检查 |
| `skip_coverage_region` | 变更 | `{}` | 经`/coverage/skip_current`跳过AI当前批次的本区域 |
| `cancel_coverage` | 变更 | `{}` | 经`/coverage/cancel_batch`按确切batch ID取消AI整批区域队列 |

`regions`为1–20个不重复的现有区域精确名称或UUID，禁止云端编造多边形。覆盖规划可选参数
省略时使用Qt清扫页即时保存的参数；下表是MCP输入范围，不是最终底盘放行速度：

| 可选参数 | 含义/输入范围 |
|---|---|
| `operation_width_m` | 清扫宽度0.30–3.00m |
| `overlap_percent` | 重叠率0–50% |
| `max_speed_mps` | 最大前进速度0.10–1.60m/s |
| `allow_reverse_transit` | 是否允许转场倒车，布尔值 |
| `reverse_speed_mps` | 最大倒车速度0.05–0.80m/s |
| `max_angular_speed_rps` | 最大角速度0.10–1.00rad/s |
| `linear_accel_mps2` | 最大线加速度0.10–2.00m/s² |
| `angular_accel_rps2` | 最大角加速度0.10–1.00rad/s² |
| `direction_change_penalty_sec` | 换向附加时间0–30秒 |
| `segment_handoff_penalty_sec` | 分段交接附加时间0–30秒 |
| `transit_replan_period_sec` | 转场重规划间隔1–10秒 |

工具总数不含`submit_plan`：它是云端提交计划的函数接口，不是第16个机器人MCP工具。
没有GPS/经纬度、直接`cmd_vel`、急停释放、主刷/边刷/风机/喷淋开关或旧TCP设备控制工具。
“视觉清扫/视觉伺服/查看周围垃圾，有垃圾就清扫”对应`start_spot_cleaning`，不表示上述
清扫机械部件已经受AI独立控制。

#### 计划生成、返回点记录与区域理解

手工文字或已合并语音进入同一个`AgentRunner`，基本流程为：

```text
完整请求 → 尝试只读记录机器人位姿 + 动态区域目录 → 云端唯一submit_plan
       → 本地整份校验 → 无控制授权则预览 / 有授权则顺序执行与终态等待
```

`submit_plan`必须唯一，`steps`每项包含`tool,arguments,description`。默认最多8步，超限整单
拒绝，不截断执行；缺信息必须`needs_clarification=true,steps=[]`，拟议动作只能写入
`understood_sequence`。参数允许有边界的JSON格式归一化，但不补猜缺失值/括号，不接受
截断或多个对象；失败最多要求云端重新提交一次完整计划，重试之前零动作。

区域每轮从当前地图完整目录读取。通用提示按地点主体、明确方位和语义匹配；唯一匹配
输出精确名称/UUID，多候选或冲突要求澄清。没有为某张地图硬编码前门/大厅别名；新增
区域下次请求参与匹配，目录变化清除旧区域上下文。“去某区域，在那里清扫”只生成覆盖
任务，不额外先导航到模糊区域中心。点导航必须有用户明确坐标、地图原点或可信位置记录。
单独“原点/零点”默认map位置(0,0)，朝向不限；“基地/充电点”等没有坐标时不得编造。

最低验收原话：**“清扫A区后回到当前点进行视觉清扫”**。完整行为顺序为：

1. 请求云端和执行动作前，`get_robot_status(capture_map_pose=true)`查询并记录一次当前位置
   和朝向。真实配置名称为`A`时，“A区”应匹配到`A`，不新建区域。
2. `start_coverage_cleaning(regions=["A"])`；等该批次完成并释放覆盖/导航所有权。
3. `navigate_map_pose(x_m=记录值,y_m=记录值,expected_map_digest=记录摘要)`；
   等同一个GoalID成功。
4. `start_spot_cleaning()`开启视觉伺服。

第一步是本地固定前置动作，云端计划显示后面三个动作。记录来自已LOCALIZED的
`map→base_link`，TF年龄不超过0.5秒（允许未来0.1秒偏差），数值/四元数有效且采集前后
地图摘要一致；不能用camera_init相对里程计代替。返回默认朝向不限；明确要求保持原朝向才填记录的yaw，绝不在覆盖后重新取点。
语音记录时刻是完整请求进入规划时，不是录音起始时刻；未完成澄清补答可保留本轮记录，
新独立任务不复用旧预览/执行记录。人的位置、未保存历史点、缺定位仍要求补充。

每个新请求在云端规划前尝试采集可用位姿，不再依赖少数返回关键词；独立短停止/取消指令
跳过此采集，澄清补答沿用原记录。通用指代规则支持“回来/现在这儿/原地/机器人目前停着的
位置”等。快照存在不代表所有位置都已知，人的位置、未记录的历史位置仍须补充。
未指定名称的“去区域清扫”也不得默认选择目录第一项。

#### 执行、失败处理与日志

普通导航使用NVIDIA预分配GoalID，经`/navigation_goal/action_request`进入J6M安全桥；同ID
目标回显、坐标系/完整位姿及状态须匹配。取消经`/navigation_goal/cancel_request`，未知或
LOST不当作已经停车，未确认精确取消前保留执行锁。AI监督同一目标时才续J6M租约，
独立存活的定时器不能伪造监督。Qt综合页仍使用原simple-goal入口，功能未改。

地图绝对导航核对锁存`/map`与新鲜覆盖状态的完整地图摘要、LOCALIZED、旋转原点、目标
范围和空闲栅格，发布前再复核。`expected_map_digest`在后端要求64位小写十六进制，
由本地绑定返回点，不允许云端随意生成。含返回点的计划每个变更步骤前再核对原地图和定位。

覆盖启动预分配batch ID，响应丢失仍按该ID取消/等待，而非直接释放控制权。只有COMPLETED
且active/batch_active均false才进入下一步；FAILED、CANCELED、COMPLETED_PARTIAL不算整步成功。
导航、覆盖异常等待其精确安全终结，不得误取消或误接续其他操作者任务。

视觉工具仍经原FOD仲裁接管，保留硬件/传感器时效、仲裁停车及运动授权。J6M视觉状态包含
`ai_completion_protocol=1`及`visual_session={session_id,result,sequence,last_completion}`。
每次实际启用生成新ID；当前本地参数为10帧消失后前进0.50m，在传感器/取消状态复核通过的COMPLETE处
生成递增回执并发送零速，初始stopped=false；新的有效里程计确认停车后才置true。
回执在退出DISABLED后保留。ABORT/取消不生成完成回执，下一会话不能消费上一轮回执。

AI启动记录新会话ID及启动前序号；同ID的新COMPLETE回执表示清扫成功（cleaning_completed）。
下一步另需stopped=true、视觉active=false且仲裁恢复导航模式（ready_for_next_step），
不会重新按AI自己的距离/朝向条件判断清扫。状态丢失、查询报错、
手动退出、ABORT、旧回执/会话替换均不能作为成功。失败尝试退出本AI会话；退出未确认或
启动响应丢失且归属不明时保留占用门，禁止后续AI导航/覆盖，不能假称已停车或擅停外部任务。
仅服务发现失败且尚未发请求时不留下占用；已确认的无目标空操作也不算清扫成功。
模式状态先于停车回执到达时，在原任务超时内继续等待，不把暂缺回执误报为清扫失败。
状态异常需通过原统一流程排查，不能靠重新发AI任务绕过。旧5cm/20cm预停车位移、
底部中央及5mm最终漂移完成门已被当前本地10帧加0.50m规则替代；仲裁实际停车确认仍保留。

视觉状态另提供 `visual_reason` 和 `mode_reason`，区分控制器原始原因与仲裁原因。
未发现新会话时保留模式服务的 `service_message`；仅明确保持 GPS 且新鲜状态仍停用时
报告未启动，响应丢失等情况报告启动未确认，不推断“周围没有垃圾”。视觉执行失败结果
带 `execution_state`、清理前状态及 `cleanup_state/cleanup_detail`；最终失败摘要依据
本地证据生成，不再交给云端把“已启动但未完成”改写成“未执行清扫”。退出服务应答
不等于物理停车确认，更不等于清扫成功；失败仍阻止余下步骤。

关键REQUEST、TRANSCRIPT、PLAN、PLAN_REJECTED、STEP、AUTH、FINAL事件按request_id写入
AI日志，包含输入、计划、工具参数、结果、拒绝原因和耗时；敏感形态脱敏，不记录原始音频
或私有密钥。核查`log/nvidia_ui_<会话>/ai.log`及`log/ros/<会话>/sweeper_ai-*.log`。
9月11日旧日志未完整保存原话和计划，不能倒推所有动作都属于同一AI请求。

#### 最新验证与部署边界

2026-09-12上述三类问题已修复，并补充泛指区域不得默认选择、人的位置不得用机器人快照
冒充、视觉启动回执到达前取消需补做本会话退出。最终验证：

- 真实云端25/25：基础12、扩展返回表达8、最低原话重复5；平均2.00秒、最长2.70秒，
  均一次响应。当前目录真实，map位姿合成；只规划，无机器人动作。
- 隔离执行/异常/停顿47/47：含18份最终云端三段计划回放、10组停顿、17个控制场景和
  2个视觉后第四步对照。正常完成才继续，未完成/中止/取消不继续。
- AI/MCP/ASR单测206、视觉控制单测84、Qt源码契约52均通过；真实视觉节点配合合成传感器
  的11项隔离ROS测试通过，验证普通/选定目标完成、回执跨停用保留和原故障保护。
- Release、静态检查、视觉包暂存安装及新模块导入通过。静态输出639为已有catkin结果汇总，
  不是本轮新测639项；各层测试不累加作实车验收。

方法和完整边界见[修复报告](docs/AI_CONTROL_REPAIR_20260912.md)。原49场景42通过、7失败
及本轮中间失败均保留，参见[原模拟报告](docs/AI_CONTROL_SIMULATION_20260912.md)。
脚本：[simulate_ai_control.py](scripts/simulate_ai_control.py)、
[check_ai_return_plans.py](scripts/check_ai_return_plans.py)。

本次改了NVIDIA AI代码及J6M视觉结果元数据，未改视觉运动策略/停车阈值，也未改综合页、
导航桥、覆盖/TEB或底盘逻辑。必须配套部署J6M后统一重启，旧板端无完成协议时AI会拒绝
启用视觉；不能只重开Qt认为新版全部生效。共享ROS服务定义本轮未变。
本轮未部署、未启停实车/Qt、未发真实目标/速度、未做录音播放或Whisper模型实测，
未改私有配置/授权/真实区域、未提交或推送。最后一次板端历史核对为`20260911_160159`，
旧master曾仍监听；本轮未重新核对运行状态，后续启停须按统一流程确认两端旧会话停净。

### 无静态地图启动

日常建图、录包或只需要 FAST-LIO 增量里程计时，使用默认启动：

```bash
cd /home/slam/robot_j6m_ws
./scripts/start_dual_host.sh
```

不传 `--map-set` 时不会加载历史 PCD，也不会启动 map_server 和已知地图定位器。
FAST-LIO 在本次启动建立的 `camera_init` 坐标系内输出增量里程计。这也是 Qt
“录入静态地图”功能要求的运行模式。

### 实验性可选项：加载静态地图启动

三维已知地图定位加二维导航目前按实验功能交付，只有显式传入 `--map-set` 才会启用；
默认启动不会读取历史地图，也不会启动定位器或改变现有无图导航基线。

注意：下面的一键命令只负责加载地图并拉起定位链，不包含车辆当前初始位姿。
地图文件本身不知道车辆本次上电后停在旧地图的什么位置，因此每次静态地图模式
冷启动后都必须重新发送 `/initialpose`。

从完全停止状态首次加载最近完成的地图集：

```bash
./scripts/start_dual_host.sh --start \
  --map-set global_maps/map_sets/latest
```

如果双机栈已经在运行，切换到静态地图模式必须冷重启：

```bash
./scripts/start_dual_host.sh --restart \
  --map-set global_maps/map_sets/latest
```

启动器会验证 `manifest.yaml` 和三类地图是否完整，将选中的地图集原子同步到 J6M，
然后启动以下链路：

```text
map_server ------------------------------> /map（move_base 二维静态地图）
FAST-LIO --------------------------------> camera_init -> body
fast_lio_localization + map_3d/map.pcd --> map -> camera_init
静态外参 --------------------------------> body -> base_link
```

默认给 move_base 加载 `map_fused_2d`。需要只使用前后 LD19 建成的二维图时：

```bash
./scripts/start_dual_host.sh --restart \
  --map-set global_maps/map_sets/latest \
  --static-map-source lidar2d
```

`--static-map-source` 只影响 move_base 使用的二维占据图；三维重定位始终加载同一
地图集的 `map_3d/map.pcd`。此模式不启动 AMCL，map_server 也不负责定位。

### 静态地图启动后的必做步骤：设置初始位姿

一键启动命令返回成功，只表示双机节点和传感器链已经就绪，不表示车辆已经完成
全局定位。此时定位器正常状态应为 `WAITING_INITIAL_POSE`，导航速度门保持关闭。

推荐在 Qt 内嵌 RViz 中操作：

1. 打开“综合”页；静态地图加载后，RViz 会自动缩放到完整二维地图。若视角被拖走，
   点击地图上方的“① 显示整张地图”。
2. 点击“② 设置初始位姿”（等价于 RViz 工具栏 `2D Pose Estimate`）。按钮只选择
   工具，不会自动发布位姿。
3. 在地图中车辆实际所在位置按下鼠标，并沿车头方向拖动后松开。这里指定的是
   `base_link` 在 `map` 中的二维位置和朝向，不是 MID360 的安装位置。
4. 等待 `/fast_lio/localization_status` 变为 `LOCALIZED`；Qt 随后自动进入二维跟车
   视角，也可点击“③ 跟随车辆”。该模式仍以 `map` 为 Fixed Frame，只把视角目标改为
   `base_link`，因此局部代价地图和实时点云会随车体居中更新。
5. 定位完成后再发送导航目标。

查看三维先验地图是可选操作：点击“④ 显示静态三维先验”后，界面按需订阅
`/fast_lio_localization/prior_map` 并切换为可旋转视角；再次点击恢复二维全图。
点击“① 显示整张地图”或“② 设置初始位姿”也会自动返回二维视角。三维显示默认关闭，
不会改变上述二维初始位姿和导航流程。该 PCD 是锁存的已知先验，本来不会更新；
实时匹配点云由 `/fast_lio_localization/aligned_scan` 显示。

综合页和清扫页使用亮绿色二维矩形显示 move_base 当前生效的车辆安全轮廓。矩形来自
`/move_base/local_costmap/footprint`，会按 `base_link` 位姿移动并自动跟随
导航 footprint 参数；当前基础车体为 `1.04 × 0.70 m`，加 `0.10 m` padding 后外框约为
`1.24 × 0.90 m`。静态地图冷启动时必须先完成初始位姿，并有新鲜里程计/TF 建立
`map -> base_link`，车框才会出现在地图中的真实位置；暂时没有数据流时不显示是正常的。
综合页右侧“FAST-LIO / map 全局定位”栏同时显示里程计局部坐标和只读的
`map -> base_link` 全局 `X/Y/Yaw`；全局定位未完成、状态过期或 TF 不可用时明确显示等待
原因，不会把局部里程计坐标冒充为 map 坐标。

初始位姿前 RViz 视角固定在 `map` 并显示全图，不跟随尚未接入全局坐标系的
`base_link`；因此不应再出现必须盲点位姿的黑色空视图。
`operator_gui.launch` 会在静态地图模式发布无害的
`map -> autolabor_map_display_anchor` 静态叶子帧，使 RViz 在定位前能识别并渲染
`/map`。该叶子不连接 `camera_init`、`base_link` 或任何车辆坐标系，不代表车辆初值；
真实的 `map -> camera_init` 仍只能由已知地图定位器在接受人工 `/initialpose` 后发布。
Qt 还会在收到 `/map` 后检查 RViz `MapDisplay` 自身加载的宽、高和分辨率；若内嵌
RViz 在初始化窗口时漏接了 `map_server` 的锁存消息，会自动重新订阅，最多重试 5 次。
只有 `/autolabor_operator_gui/map_display_status` 报告 `READY`，一键启动的运行态自检
才会把二维地图判为已渲染，避免仅凭 GUI 自己的地图订阅误报“完整显示”。
静态模式下 Qt 默认以 `0.55` 透明度显示
`/move_base/global_costmap/costmap`，并把 `0.90` 透明度的滚动局部代价图放在其上层；
综合页顶部“⑤ 显示/隐藏全局代价图”可直接切换，不再要求打开 RViz 调试面板。右侧栏
还显示全局代价图的尺寸、分辨率、消息年龄或缺流原因，从而区分“显示层关闭”和
“move_base 尚未发布 topic”。

地图上路线颜色固定为：青色是覆盖条带预览，深蓝色是从车辆实时位姿到首条清扫线入口的
Navfn 只读预览，橙色是当前直接 Hybrid A* 完整连接（包含全部前进、倒车和换档段），
浅蓝色是当前交给 move_base 的全局参考路线，红色是 TEB
当前优化的局部轨迹，绿色是覆盖任务实际执行记录。Hybrid 阶段的速度权威同样是 TEB；
安全 mux 只执行 fail-closed 检查，不计算路径跟踪速度。深蓝色预览由
`/move_base/CoverageGlobalPlanner/make_navfn_plan` 生成，不提交 action 目标；若批次在实际
执行前被运动门拒绝，它会保留
供操作员检查，开始新任务、地图变化或取消时清空。橙/浅蓝/红路线只在相应目标活动期间
显示，终止或取消后 Qt 会清空 RViz 缓存，避免旧路线残留。静态
模式的滚动局部代价地图同时加载二维静态层和实时 `/scan` 障碍层；TEB 最终可行性检查
扩展到局部时域最多前 51 个姿态，并将静态障碍和未知区 footprint 判为不可行。预测
足迹仅超出滚动窗口时不再误报碰撞，但当前姿态位于窗口外仍保持 fail-closed；静态模式
还在全部静态、实时障碍和膨胀层之后运行 `UnknownSpaceGuardLayer`，把原始地图 `-1` 格及
地图边界外重新写为 `NO_INFORMATION=255`；因此雷达清空射线不能把静态未知区变成自由区。
local costmap 为 `20 × 20 m`，障碍标记/射线清除距离为 `10/11 m`；TEB 普通导航、首线
入场和扫掠的全局计划前视为 `4 m`，Hybrid 转场后台诊断前视为 `2 m`。静态导航额外以
`control_look_ahead_poses=2` 跨两个优化轨迹间隔提取控制指令，减少单个 10 Hz 周期的
小幅左右反向修正，同时保留完整转向和避障能力。move_base仍以`1 Hz`重做全局路线、TEB
仍以`10 Hz`做局部优化；这两个频率是正常在线规划机制，不由前视距离触发。

静态层中的占用格始终比实时障碍层的清空射线更权威：`/scan` 可以清掉此前由实时传感器
标记的动态障碍，却不能把 `/map` 里已经建成障碍的格子改为空闲。否则同一逻辑也会把真实
墙体清掉。因此，建图时的临时物体需要在对应 map-set 中修订，不能靠局部代价图自动猜测。

也可以从命令行发布初值。以下示例仅适用于车辆回到该地图的建图起点、车头方向与
建图开始时一致的情况。`/initialpose` 表示 `base_link` 的位姿，定位器会根据
`MID360_SENSOR_X/Y` 自动换算到 FAST-LIO 的 `body`，因此不要手工减去雷达安装偏置。
当前地图集 `map_20260822_slice_zm040_hw020_final` 记录的首帧底盘位姿约为
`(-0.180, -0.047, 0.0015 rad)`；车辆确实位于建图起点附近且车头方向一致时，可以
发送近似初值 `(0, 0, 0)`：

```bash
rostopic pub -1 /initialpose geometry_msgs/PoseWithCovarianceStamped \
"header:
  frame_id: map
pose:
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"
```

其中四元数 `z=0,w=1` 表示 `yaw=0`；其他朝向应使用
`z=sin(yaw/2), w=cos(yaw/2)`。如果车辆不在建图起点，必须填写其在二维地图上的
实际近似位置，不能照抄示例。初值不需要厘米级精确，但位置和朝向必须落在 ICP
能够收敛的邻域内。

定位器收到初值后执行粗、精两级 scan-to-map ICP。观察定位状态和 TF：

```bash
rostopic echo /fast_lio/localization_status
rosrun tf tf_echo map camera_init
```

只有连续两次 ICP 质量检查通过、状态消息以 `state=LOCALIZED;` 开头时，导航速度门
才会放行 move_base 的速度。状态退化、丢失或超时会立即输出零速并取消当前
move_base 目标，重新定位后也不会自动恢复旧目标。
当前 `start_dual_host.sh` 没有 `--initial-pose` 参数，也不会复用上一次初值，这是为了
避免车辆被移动后仍套用旧位姿造成错误定位和危险导航。

### 覆盖清扫 V1

#### 可用条件与安全边界

覆盖清扫只在带 `--map-set` 的静态地图模式下启用。无图启动时，Qt“清扫”页的
框定、规划参数和开始按钮全部置灰；即使 ROS 图中偶然出现其他 `/map`，界面仍同时
检查一键启动传入的 `static_map_mode`，不会把无图建图模式误判为可清扫模式。

界面只有在以下地图身份链全部就绪后，才允许框定、保存、载入或管理区域：

- 本次一键启动显式加载了静态地图；
- Qt 已收到 `/map`，内嵌 RViz 的 MapDisplay 已核对宽、高和分辨率并报告 `READY`；
- J6M `/coverage/status` 新鲜，且其中的地图 SHA-256 与 Qt 当前区域库一致。

“开始覆盖清扫”和“开始队列清扫”还要求全局定位为 `LOCALIZED`、底盘反馈与急停状态
正常、`/scan` 新鲜、MID360 和前后 LD19 均参与融合，并且没有另一个覆盖任务占用
move_base。按钮置灰时先看右侧“全局地图、底盘执行门、障碍感知、详情”，不要绕过 Qt
直接调用服务。若任务已经活动后地图显示掉线，暂停、跳过和取消等安全出口会在后端状态
仍可确认时继续保留，不会因为普通编辑功能置灰而一起消失。V1 只执行覆盖导航，不控制
主刷、边刷、风机或喷淋。

#### 单区域：框定、规划和执行

推荐操作流程：

1. 按上一节发送车辆真实 `/initialpose`，等待定位状态为 `LOCALIZED`。
2. 打开 Qt“清扫”页，点击“框定覆盖清扫范围”。左侧专用 RViz 会自动切换到
   `Publish Point`，可在全局地图上连续点选 `3–4096` 个顶点。
3. 可使用“撤销一点”逐点修改，或随时“取消框定”。点击“确认区域并生成轨迹”后，
   首尾自动闭合；自交、重复边、面积过小和非有限坐标都会被拒绝。
4. 检查青色覆盖条带、可覆盖面积、不可覆盖估算和预计总时间。定位可用时，深蓝线显示
   Navfn 从车辆实时位姿到首条清扫线入口的只读预览；界面不再把条带之间的直线连接画成
   可执行路径。开始执行后，橙线显示当前直接 Hybrid A* 完整连接，浅蓝线显示 move_base
   的当前全局参考，红线显示 TEB 实时局部轨迹。每个区域第一条线和跨区后的新
   区域首线使用一个 Navfn + TEB 普通导航 action；只有同一区域换行使用直接 Hybrid A*，
   按 cusp 拆为固定档位 action 后仍由 TEB 闭环跟踪。默认有效
   宽度为 `1.00 m`、重叠率 `15%`，所以默认车道中心距为 `0.85 m`。规划参数还包括前进
   速度 `0.80 m/s`、倒车速度 `0.30 m/s`、最大转弯角速度 `0.60 rad/s`、最大线/角
   加速度 `1.00 m/s² / 0.50 rad/s²`、换向附加时间 `1.0 s` 和每段交接附加时间
   `0.5 s`。覆盖任务段失败后的固定重试等待默认为 `0.5 s`，可在 `0–10 s`
   内由 Qt 调节；`0 s` 表示旧 action 确认终态后立即重试。生产事件模式不会按该周期
   主动替换有效缓存。连续 `2.0 s` 移动不足 `0.10 m` 才判为无进展；清扫线间转场
   重试会从实时位姿重新执行 Hybrid A*。
   最高前进速度可在 `0.10–1.60 m/s` 内选择；NVIDIA 最终看门狗的
   `1.70 m/s` 是绝对软件边界；任务开始时还会读取 VCU 实际速度上限，不能把任一上限
   当作室内推荐巡航速度。此时可点击“取消已生成轨迹”丢弃区域和预览，再重新框定。
5. 点击“开始覆盖清扫”。后端会按车辆当前全局位置重新做已知自由空间连通域裁剪，
   再导航到兼顾距离、当前车头方向和最小转弯半径的合适轨迹端点并执行覆盖。侧栏会先
   显示“正在复核起点与安全门”，通过后才进入“前往起点”。

“规划参数”中的所有数值都会参与秒级时间代价和/或 TEB 执行约束。计划进入 `READY` 后
整组参数会锁定；若要修改，必须先“取消已生成轨迹”并重新生成，不能把新数值套在旧路线
上。每次在 Qt 修改参数都会立即通过 `QSettings` 写入 NVIDIA 当前用户配置；400 ms 内没有
继续修改后，Qt 调用 `/coverage/set_planning_defaults`，由 J6M 在同一事务内校验整组参数、
更新 TEB/覆盖管理器运行态，并原子改写当前 release 的 `coverage.yaml`。只有 J6M 回传的
生效值与文件写入都成功，清扫页才显示“已同步”，否则确认区域、单区启动和队列启动均保持
锁定并自动重试。Qt 重连或新 release 启动时以当前用户的 `QSettings` 为优先值重新下发，
避免部署后回到旧参数。其中前进/倒车速度、允许倒车、最大角速度、线/角加速度写入 TEB 的
普通导航基线，供普通点到点、首线/跨区入场和覆盖任务共同使用；宽度、重叠率、两个时间
附加项和覆盖异常重规划重试等待同步成为后续覆盖规划默认值。下一次 Qt 单区
规划或队列启动直接冻结当前界面的完整参数组；AI
清扫若没有显式指定某一参数，也会在提交任务时读取同一份最新 `QSettings`，不再使用一套
独立的 `0.8 m/s` 等固定默认值。显式 AI 参数只覆盖对应字段。该偏好不是地图区域记录的
一部分。点击“恢复默认参数”并二次确认后，J6M 从只读
`coverage_factory_defaults.yaml` 恢复 `1.00 m / 15% / 允许倒车 / 0.80 m/s` 等出厂基线；
服务成功后 Qt 才更新界面和 `QSettings`。队列模式没有预先生成整批轨迹，开始时会统一
冻结当时显示的全部参数。

取消按钮会随阶段改变文字和作用；除尚未点任何顶点的“取消框定”外，都要在弹框中再次
确认：

| 当前阶段 | 按钮/操作 | 结果 |
| --- | --- | --- |
| 正在点选顶点 | “取消框定” | 只清空尚未提交的顶点，不调用运动服务 |
| `PLANNING` | “取消轨迹生成” | 作废本次异步请求；迟到结果不能恢复旧草稿 |
| `READY` | “取消已生成轨迹” | 丢弃区域、计划 ID 和预览，不发送导航目标 |
| `PREPARING` | “取消覆盖启动” | 中止在线安全复核，保证不会再提交该任务目标 |
| 活动单区域任务 | “取消覆盖清扫” | 取消当前 move_base 目标并终止本次任务 |
| 活动队列 | “取消全部队列清扫” | 取消当前目标和整批，后续区域不再执行 |

单区域完成、部分完成、失败或取消后，后端会清空锁存的区域、青色预览和绿色实走记录，
Qt 同步清空草稿和计划。此后可直接再次点击“框定覆盖清扫范围”，不需要重启 Qt 或双机栈。

#### 保存和复用已知清扫区

当前多边形成功生成轨迹后，可点击“保存为已知清扫区”：

1. 在“区域命名为：”弹框中输入名称；支持汉字和字母，去除首尾空格后长度为
   `1–80` 个字符，不能包含控制符或换行。
2. 同一地图内名称按大小写不敏感方式保持唯一，例如 `Area-A` 与 `area-a` 视为同名。
3. 核对名称和顶点数，在第二个确认框中点击“是”后才真正写入。

保存内容只有 UUID、名称、地图身份、`map` 坐标顶点、版本和时间信息，不包含 `plan_id`、
生成轨迹、宽度、重叠率、速度、队列、清扫进度或自动恢复指令。再次载入记录时，它只
恢复成可编辑多边形草稿，仍需目视核对并点击“确认区域并生成轨迹”；载入或编辑不会自动
覆盖原记录。

J6M 对实际 `/map` 的 frame、尺寸、分辨率、完整 origin pose 和全部栅格计算稳定
SHA-256。NVIDIA 以当前规范化后的 map-set 目录作为第一层隔离边界，并在文件内复核该
摘要和 `source_mode`；`map_sets/latest` 会先解析到它实际指向的 map-set。即使地图 A 与
地图 B 的二维栅格摘要完全相同，只要位于不同 map-set 目录，也不会共用保存区域。地图
上下文变化时，Qt 会清空本地草稿、预览和当前会话队列。

区域库的唯一可写副本位于 NVIDIA：

```text
global_maps/map_sets/<map-set>/coverage_regions/<source_mode>/regions.json
```

它和该地图的 YAML/PGM/PCD 一起位于同一个 map-set 大目录，使用文件锁、写前文件指纹
复核和原子替换；损坏或地图身份不符的文件会拒绝加载且不会被覆盖，持有旧快照的进程
发现区域库已更新时会拒绝写入并重新加载。旧版集中目录
`global_maps/coverage_regions/v1/...` 仅作只读兼容来源：只有其 JSON 内记录的规范化
`map_source` 与当前 map-set 完全一致时才会自动复制到新位置；旧文件不会自动删除，来源
不一致时也绝不会按摘要猜测迁移。区域库属于地图运行数据，受 `global_maps/.gitignore`
保护，不随源码 Git 提交；备份源码仓库并不等于备份已知清扫区。

#### 已保存区域和多区域队列

点击“选择已保存区域 / 管理队列”后，左侧是当前地图的保存记录，右侧是本次会话队列：

- “载入为可编辑区域”：恢复到地图上，确认后可按单区域执行；不会立刻发车；
- “加入清扫队列”：加入队尾，同一 UUID 在一批中不能重复；
- “上移 / 下移”：改变区域执行顺序；
- “从队列移除”：只影响本次队列，不删除保存记录；
- “删除区域记录”：从区域库永久删除该记录，但不删除地图。正常同一 Qt 会话中，界面会
  阻止删除已排队或正在执行的区域，必须先从队列移除或取消任务；
- 上述载入、加入、调序、移除和删除操作均有确认弹框，选择“否”不会更改状态。

队列非空后，设置当前有效宽度、重叠率、前进/倒车速度、线/角加速度、最大转弯角速度、
换向/分段附加时间和“仅在转场允许 TEB 尝试低速倒车”，
再点击“开始队列清扫”。启动只确认一次；单批后端最多接受 `100` 个区域。J6M 收到后会
冻结区域多边形、顺序和整批参数，批次结束或取消前不能在 Qt 修改该队列。区域记录本身
不固化规划参数，所以同一保存区域在不同批次可以使用不同时间模型与运动约束。

队列由 J6M 覆盖管理器一次接收并逐区即时规划，不依赖 Qt 在区域间持续发服务。一个区域
`COMPLETED` 或 `COMPLETED_PARTIAL` 后自动进入下一区域，`SKIPPED` 计数后也继续；明确
`FAILED` 或整批 `CANCELED` 会停止余下区域。“跳过当前区域”只终止当前区，“取消全部队列
清扫”终止整批。`/coverage/active` 从批次接受到最终清理始终为 `true`，因此换区间隙普通
导航也不能抢占 move_base。跳过后继续的前提是规划器所有权和 TEB 参数已安全清理；若
清理失败，fail-closed 的 `FAILED` 优先并停止整批。

保存区域会跨 Qt 和完整双机栈重启加载。尚未下发的队列只在 Qt 内存中，重启 Qt 后丢失；
已接受的批次驻留 J6M 内存，仅关闭或重启 Qt 时仍可能继续执行，而重启 J6M 或完整双机栈
后不会自动恢复、更不会自动发车。已被后端接受的整批任务在完成或取消并收到终态后，Qt
会清空本次队列；若尚在提交阶段且后端未接受，队列可以保留供重新确认。

活动任务期间直接关闭 Qt 不会取消 J6M 后端任务；若希望车辆停止，必须先在清扫页完成
取消并确认终态，再关闭界面。当前“暂停”和“跳过”的按钮请求没有完全互锁，因此操作员
必须在点击开始、暂停、跳过或取消后等待上一条命令返回，并确认 `/coverage/status` 已更新，
再发下一条命令。若 Qt 在活动批次中异常重启，本地队列列表无法恢复，界面也无法识别后端
尚未执行的全部区域；此时先取消整批或等待终态，再删除区域记录或重组队列。

#### 启动事务与任务所有权

单区域 `/coverage/start` 采用两阶段事务：管理器先锁定计划 ID、地图摘要和区域快照，然后
在不占用状态锁的情况下执行 VCU/Hybrid A*/TEB 在线核对及连通域重规划，使 `/scan`、双 LD19、定位
和里程计回调能继续刷新；最后重新核对同一计划、同一地图和全部新鲜度安全门，才原子地
声明该区域活动。
因此耗时重规划不会再把仍在正常流动的 `/scan` 误判为过期并让任务刚接受就永久暂停。
准备期间若地图或计划变化，启动会明确失败且不会提交任何 move_base 目标。
轨迹生成、启动准备和活动任务都可从清扫页取消。规划与启动各自使用不可复用的请求代际
令牌，取消后的迟到回调不能恢复旧计划；活动任务完成、部分完成、失败或取消后，后端会
失效计划 ID，并把区域、青色条带和绿色实走记录的锁存消息清空。Qt 同步清除本地草稿，
随后可直接开始下一次框定，无需重启。

队列的 `/coverage/start_batch` 返回 `accepted=true` 只表示 J6M 已冻结队列快照并取得任务
所有权，不表示第一个区域已经规划成功或车辆必然发车。管理器随后按顺序对每个区域执行
即时规划和同类在线复核；第一个区域也可能在接受队列后以 `FAILED` 结束，因此必须继续观察
`/coverage/status`，不能只看启动服务返回值。

Qt 与 AI 在调用前都会生成 `coverage-batch-<32hex>` 请求 ID，J6M 原样用作 batch ID。
同 ID、同参数重试只回放原结果，不会生成第二个任务；同 ID、不同参数会拒绝。服务响应
丢失、取消先于启动线程完成或界面丢弃迟到响应时，客户端调用 `/coverage/cancel_batch`
精确建立 tombstone 或取消该 ID。旧 ID/foreign ID 不会取消当前其他批次；只有该批次已
证明从未启动，或已完成精确 goal 终结、规划器/TEB 恢复和 owner 释放后，界面才清空 ID。

覆盖状态的主要含义如下。队列换区时单区 `active` 可以短暂为 `false`，但
`batch_active` 和 `/coverage/active` 仍保持为 `true`，这不是任务已经结束：

| 原始状态 | Qt 显示 | 含义 |
| --- | --- | --- |
| `IDLE` | 等待框定 | 没有可执行计划 |
| `PLANNING` | 正在生成覆盖轨迹 | 对多边形做地图裁剪和条带生成，可取消 |
| `READY` | 轨迹已就绪 | 只有预览，尚未发送 move_base 目标 |
| `PREPARING` | 正在复核起点与安全门 | 按最新位姿重规划并在线核对底盘、Hybrid A*、TEB 和感知 |
| `GOING_TO_START` | 前往起点 | 每个区域首线使用一个 Navfn + TEB 普通导航 action，不计覆盖轨迹 |
| `TRANSITING` | 转场中 | 从实时位姿直接 Hybrid A* 到同一区域下一条清扫线入口 |
| `SWEEPING` | 覆盖路线执行中 | 使用固定清扫条带作为全局参考线 |
| `WAITING_OBSTACLE` | 等待动态障碍 | 清扫保留本线进度并等待续扫；入场和转场仍有限次重试 |
| `PAUSED` | 已暂停 | 任务保留，但当前 move_base 目标已取消或不再推进 |
| `COMPLETED` / `COMPLETED_PARTIAL` | 已完成 / 部分完成 | 全部可执行分段完成，或仍有有限次重试后阻塞的分段 |
| `CANCELED` / `FAILED` | 已取消 / 失败 | 任务终止；队列失败时不再执行余下区域 |

#### 路径生成、排序和执行架构

区域多边形表示“需要覆盖的面积”，不是车辆地理围栏。静态障碍、未知格和与车辆不连通
的地图岛会被裁掉并计入不可覆盖面积；转场可以离开区域，但只能经过地图中的已知自由空间。

当前正式架构不预先计算任务级可执行全局轨迹。规划器先按几何完整度选择清扫角度，再对
已选清扫线运行确定性有界 beam search。首线入口单独使用静态已知自由距离：先把候选限制
在最短入场距离 `+0.30 m`，再保留最佳估计 `+1.0 s` 的端点；后续边才使用无障碍 Dubins
曲率长度、速度/加速度、角速度以及换档和停车时间构造秒级代理。线序和每条线方向联合
优化并允许跨行，不再强制物理相邻。这个任务层不生成任何可执行条带连接路径。

每个区域首线直接发送一个 Navfn + TEB 普通导航 action。只有同一区域换行时，管理器才从
实时 `map -> base_link` 位姿直接 Hybrid A* 到最终下一入口。完整带符号连接按 cusp 拆为
固定档位 move_base action，每段由 TEB 闭环跟踪；管理器由新鲜 M2 `/odom` 确认线速度
不高于阈值后才提交下一档位。action 阻断、无进展、连续路径偏离或入口超差时，才精确取消
当前 generation 并从实时位姿到最终入口整段重算。

Hybrid TEB 安全 mux 不会仅因收到一条连接就转发非零速度。每条新路径先撤销旧许可，move_base
全局插件以 1 Hz 在最新 costmap 上校验当前位置偏离与未来 3.0 m footprint，发布的新鲜
许可为 true 后才执行；许可为 false 或超过 1.5 s 立即零速。mux 不计算任何路径跟踪速度，
实际控制仅来自 TEB。插件不另建只对 TEB 可见的
第二条路径，避免恢复双重重规划权威。

move_base 的全局周期仍为 `1 Hz`，但
`CoverageGlobalPlanner/hybrid_replan_every_cycle=false`；一个已经交接且仍有效的连接不会
只因时钟触发而无条件替换。相同参数下无条件 1 Hz 对照没有缩短 A 区转场，却产生约 6 倍
Hybrid 搜索并挤占控制/地图循环，因此没有作为默认值。

`CoverageGlobalPlanner` 的普通点到点和每区首线模式仍委托 Navfn。区内换行使用
`MODE_HYBRID_TRANSIT`，清扫线使用 `MODE_ENFORCED_SWEEP`；模式、任务 owner、plan ID、
segment generation 或端点不匹配时 fail-closed，不会静默退回 Navfn 捷径。每个分段先通过
同步服务完成这一交接，之后 topic 只能刷新同一代际。

Hybrid A* 以 `(x,y,yaw,档位,转向档)` 搜索，使用 Reeds–Shepp 解析候选、障碍启发式和
恒曲率格点运动，解析与格点部分都按 `0.10 m` 稠密输出并检查完整 footprint。覆盖管理器、
Hybrid、全局规划器和 TEB 统一使用 `0.65 m` 轴距与 `1.35 m` 最小转弯半径；对应前轮
转角约 `25.71°`，比 VCU 约 28° 的机械上限保留约 `2.29°` 裕量。TEB 的转弯半径是软
优化边，因此最终 Twist 另硬限制 `|omega| <= |v| / 1.35`，零线速度时也不会残留原地角速度。

Hybrid 路径连续 3 个样本横向偏离超过 `0.35 m`，或相对局部路径航向偏离超过
`0.55 rad` 时，只取消当前任务 generation 的 action；确认 terminal/零速后从实时位姿
重算。跟踪器保留路径档位和有序姿态，并在换挡前强制零速；TEB 在 Hybrid 阶段保留后台
诊断，但不能重新取得速度权威。失败范围由偏离、无进展、有限重试和安全暂停约束。

每条清扫线启动前有独立硬门：距入口、横向误差、航向误差必须分别不大于
`0.40 m / 0.40 m / 0.436332 rad（25°）`。任一超差就保持 `TRANSITING`，不会短暂进入
`SWEEPING`。入口恢复仍瞄准原清扫线起点，但规划代价采用前进/倒车等效速度
`0.20/0.80 m/s` 和 `0.15 s` 换档代价以优先短倒车修正；最终入口搜索区域为
`0.30 m / 0.349066 rad（20°）`，实际交接仍使用外层 0.40 m / 25° 合同，中间 cusp
保持 `0.25 m / 0.20 rad`。候选总长超过
`4.0 m` 会被拒绝；旧版累计前进 `1.20 m` 后置门已删除，避免有效直线或普通圆弧仅因
前进距离被误判。碰撞、未知区、最小半径和实际入口合同仍保持硬约束，失败不会跳过原线。
对恰好发生在 sweep 启动后的扰动，清扫线最初 `0.75 m` 仍有连续 3 样本的偏差检测；
超过获取范围后暂停等待人工检查。入口 Hybrid 恢复仅用于首次清扫目标提交前，已经开始
清扫的分段不会因中断自动倒回原入口。

清扫完成不是命中终点圆。补充门要求从本线入口建立连续历史、完成至少 `90%` 有向进度、
越过出口平面 `0.02 m`、满足 `0.30 m / 0.35 rad` 横向/航向限制，并连续两次确认实速
不高于 `0.08 m/s`；大于 `0.50 m` 的单次定位跳变会使完成历史失效。因此制动导致略微
冲线时先停车再完成，下一转场从实际停车位开始，不会倒回精确终点或绕圈压点。

隔离仿真保留在 [coverage_gz_sim_tree](coverage_gz_sim_tree/README.md)，包含预计算基线、
1 Hz 对照、历史滚动方案、最终分层方案，以及正/负入口偏差和冲线实验。当前 TEB 配置使用
1.35 m 半径、真值定位且无动态障碍；放宽最终入口后 A 区连续 3 轮的 9 次线间转场全部
完成，时长 12.996--14.506 s，且 0.220 m / 10.31° 入场扰动没有触发绕圈恢复。
较早 A、C、自定义 D 区共 39 次、最大 8.492 s 的数据使用已删除的自定义跟踪器，仅作
历史对照。仿真数值不能替代实车跟踪验收。生产实现和验证边界详见
[全覆盖导航当前架构](docs/COVERAGE_NAVIGATION_ARCHITECTURE_20260903.md)与
[转场重复实验](docs/COVERAGE_TRANSITION_EXPERIMENT_20260903.md)。
另有独立 [Navfn+TEB 转场对比树](coverage_gz_sim_navfn_teb_tree/README.md)：在同一路线和
初值下把所有区内换线改为 Navfn+TEB、前视 8 m，三次转场耗时 308.510 s并出现大量停车
与反号，结果不作为生产架构。
#### 障碍、暂停和失败恢复

分段 action 返回可信的 `ABORTED/REJECTED` 或执行超时并成功取消后，按阻塞处理；
`LOST` 或无法确认旧目标终态则失败并保留所有权保护，不作为可直接重发的阻塞。
已经开始的清扫线保留原始起终点、连续进度和已有面积记录：确认旧目标终态及新鲜底盘
`/odom` 连续两次不高于 `0.08 m/s` 后，只提交当前位置在原直线上的投影至原终点的
剩余路径。等待使用 Qt 的 `0–10 s` 参数，默认 `0.5 s`；`0 s` 仍须确认停稳。
持续阻挡时留在本线自动等待和重试，不耗尽转场重试次数、不跳到后续清扫线。
新目标仍须通过原全局路径和 TEB 碰撞检查，清障不会绕过未知区或传感器新鲜度检查。
中止后的制动和等待期间继续核对原有有向完成条件，已越过本线出口且停稳时可直接完成
该线；不能把“已走 90%”单独当作完成，也不以缩短后的路径重新生成入口历史。
位姿跳变、缺少可信入口历史、横向/航向超差或无法确认停稳时进入人工暂停。

首次入场和线间转场保留最多 `3` 次重试；Hybrid 连续 `2 s` 移动不足 `0.10 m` 仍会
触发转场事件恢复。超过次数后不跳过依赖的下一条清扫线，而是进入人工暂停，待路线恢复
后由操作员恢复或取消。FOD 进入视觉/安全暂停时，
覆盖管理器保留当前精确分段并在恢复后自行重发，暂停桥不会把覆盖端点当普通目标重发。
定位丢失会暂停且要求人工恢复。覆盖活动期间 `/move_base_simple/goal` 先经过 J6M 目标
入口仲裁器；Qt 相对目标和 RViz `SetGoal` 不得抢占覆盖分段，清扫页选择普通目标工具也会
自动退回地图浏览工具。

操作员点击“暂停覆盖清扫”时，管理器取消当前 move_base 目标但保留当前分段；排除问题并
确认定位、底盘和障碍融合重新就绪后，点击“恢复覆盖清扫”才会继续。感知缺流、底盘故障
或定位丢失同样要求人工恢复；外部 FOD 导航安全暂停则由仲裁器控制，安全暂停解除后管理器
会重发自己保留的分段。任何情况下都不会由 Qt 把旧端点当成普通导航目标重发。

覆盖启动和恢复还要求 `/scan` 的消息时间、`base_link` 帧和几何有效，并要求
`/avoidance/dual_lidar_active=true`，即 MID360 与前、后 LD19 都在参与实时融合。
单个异常 `/scan` 在最近有效样本仍处于 `0.5 s` 新鲜窗口内时不会永久锁停；异常持续到
窗口耗尽、扫描缺流或 LD19 融合失效时才会取消当前分段并进入人工暂停。暂停原因会保留
在 `/coverage/status.detail` 和日志中；持续缺流不会重复发送取消，感知恢复后也不会自行
继续。普通点到点导航仍可按现有策略在 LD19 缺失时退化为 MID360-only，
这一更严格条件只施加在覆盖任务层。

覆盖启动和恢复还要求 M2 的 `/odom` 反馈里程计新鲜，并要求
`/m2_driver/chassis_info` 在实际轮询周期内更新，且硬急停、软件急停、手柄/遥控器急停和
机器人急停全部解除。VCU 的 `ControllerMonitor` 在当前固件上是事件/故障帧，活动
故障会高频重复，健康时可能不发；管理器因此把最新 TCU、左 ECU、右 ECU 的 emergency、
通信超时、电流超限和制动故障锁存 `3 s`，而不把健康时的静默误判为离线。任务执行中
出现任一急停或控制器故障会取消当前 move_base 目标并进入人工暂停，状态恢复后也不会
自动继续旧目标。`/odom` 的 10 Hz 反馈门负责快速识别 VCU/CAN 数据中断。周期性状态查询
只允许 M2 驱动持有；它把平均尝试率限制为 `3.0 Hz`，以 ±20% 周期抖动避免与 VCU 广播
形成固定相位；硬急停、软急停、手柄急停和整车运行状态各自最多重试 4 次，再发送一项
轮换电池遥测。视觉控制器不再调用 `/canbus_server`，只监听 `/canbus_msg`，从而进入视觉
模式不会叠加查询流。组合状态继续使用 `3 s` 新鲜门，视觉原始四项使用 `8 s` 新鲜门；
该窗口覆盖一次全字段均漏回的有界公平轮询，任何明确不安全回包仍会立即中止。Qt“底盘
执行门”显示具体原因，并在未就绪时禁用开始按钮。

#### Qt 显示与只读诊断

每次任务开始时，覆盖管理器会把 Qt 选择的前进速度写入 TEB，并核对该值不超过 NVIDIA
看门狗和 VCU 实时上限；精确扫掠时还应用上面的直线跟踪配置，任务结束后恢复原 TEB
配置。清扫地图同时显示当前车辆模型和
最近 `120` 个有效 `/Odometry` 位姿采样，便于观察最近一段行驶轨迹；白色清扫侧栏还显示
当前 `map -> base_link` 位姿（未完成全局定位时明确标注并回退到里程计坐标系），以及最近
`10 s` 的里程计样本数、累计距离和消息年龄。Qt 明确区分“覆盖
导航状态”和“清扫机构”；面积进度按实际覆盖航段的栅格扫掠并集估算，重复、重试不再
重复累计，但它仍不是刷盘或清洁效果传感器的实测结果。白色/浅色侧栏、输入框和弹窗均
使用黑色或深色文字；深色地图和有色安全告警仍使用各自的高对比前景色。

清扫地图的固定颜色含义为：青色是覆盖条带预览，橙色是当前直接 Hybrid A* 完整连接，
蓝色是 move_base 当前接收的全局参考路线，红色是 TEB 当前局部优化轨迹，绿色是覆盖扫掠
段的实际执行记录。橙线可直接看出连接是否包含倒车、换向以及本次是否已到最终入口；
入场和换道转场的橙/蓝/红路线不累计到绿色覆盖记录，任务终止后都会被清空。

需要排查而不发送运动命令时，可在 NVIDIA 终端查看：

```bash
source /home/slam/robot_j6m_ws/scripts/load_config.sh
source /home/slam/robot_j6m_ws/scripts/setup_env.sh
rostopic echo -n 1 /coverage/status
rostopic echo -n 1 /coverage/active
rostopic info /coverage/planned_path
rostopic echo -n 1 /coverage/first_entry_path
rostopic echo -n 1 /coverage/hybrid_transition_path
rostopic info /coverage/executed_path
```

`/coverage/status` 中单区域看 `state/plan_id/current_segment/total_segments/detail`；队列另看
`batch_id/batch_active/batch_current_index/batch_total_regions`、完成/部分完成/跳过计数和
`current_region_name`。正常操作仍以 Qt 为唯一入口，不建议手工调用 `/coverage/plan`、
`/coverage/start`、`/coverage/start_batch`、`/coverage/set_paused`、
`/coverage/skip_current` 或 `/coverage/cancel`。

`/coverage/cancel` 和 `/coverage/skip_current` 是请求型 Trigger；服务返回成功只代表后端已
记录请求，不代表目标已经停止或状态已经提交。整批取消或终结应等待
`/coverage/status` 进入批次终态且 `/coverage/active=false`；跳过当前区后批次仍保持
active，应等待 `last_region_id/last_region_state=SKIPPED` 或当前区域索引前进，不能等待
`/coverage/active=false`。正常操作使用 Qt 跟踪这些变化。

#### 当前 V1 约束和判读注意

- 当前 GridMap 的世界坐标换算按轴对齐二维占据栅格实现。使用的 `/map` 必须是 `map`
  frame、平面地图且 origin yaw 为 `0`；当前 `latest` 地图满足这一条件。不要直接换成带
  旋转 origin 或非平面 origin 的外部 OccupancyGrid 后执行覆盖。
- 人工“恢复覆盖清扫”会重新检查定位、障碍融合和底盘状态，但当前不会完整重跑最初的
  watchdog、FOD 放行、任务速度上限和全部启动代际事务。短暂停顿且配置未变化时才使用
  恢复；长时间中断、节点重启或配置/授权变化后应取消旧任务并重新开始。
- 批次两个区域之间的即时规划阶段若恰逢定位、感知或底盘状态失鲜，当前策略是 fail-closed
  结束整批为 `FAILED`，不是无限等待后自动恢复。
- `COMPLETED_PARTIAL` 只表示执行器完成了所有仍可执行的段并保留阻塞段记录，当前没有设置
  “最低覆盖率”门槛，不能仅凭“部分完成”就认定清扫合格。若需要按覆盖率验收，必须在
  任务终态清理前由外部程序持续记录 `coverage_ratio`、阻塞段数和不可覆盖面积。
- 终态清理会清空计划和实时覆盖栅格；当前状态消息不保存整批累计面积，也不作为历史报表。
  未提前留档时，终态只能依据保留下来的阻塞计数和区域结果等有限信息，无法还原最终
  覆盖率；需要完整报告时应另接任务日志系统。

V1 只完成导航覆盖，不控制主刷、边刷、风机或喷淋。点击开始前仍必须满足现场运动
安全条件；后端还会复核全局定位、NVIDIA 主运动门、FOD 目标放行、里程计新鲜度、
车辆静止、VCU 急停/控制器状态、完整障碍融合、静态/未知区碰撞策略和 move_base action
server，任何一项失败都不会发车。

如果当前正在静态地图模式运行，要返回无图增量模式：

```bash
./scripts/start_dual_host.sh --restart
```

### 启停和状态管理

一键启动器会先按硬件身份找回可能改名的 USB 网卡，恢复 NetworkManager 托管、修正并
激活两个静态地址 profile，等待载波和双向网络检查通过；这些操作发生在首次远程停机
之前，避免断网导致冷启动提前退出。随后才回收能由运行令牌或工作区来源严格确认的旧
进程，完成 J6M 时间同步、双端冷启动和运行态健康检查。
启动时暂时缺少传感器消息会显示降级 `WARN`，不会拆掉已经正确建立的 ROS 图；节点
缺失、主机归属错误、参数或 topic 所有权错误仍是启动硬失败。启动成功后栈由用户级
`autolabor-dual-host.service` 托管，终端可以直接关闭。

常用管理入口：

```bash
./scripts/start_dual_host.sh --status   # 查看服务与完整运行态
./scripts/start_dual_host.sh --restart  # 清理后以无图 FAST-LIO 模式冷启动
./scripts/start_dual_host.sh --stop     # 同步停止并验证无残留
./scripts/start_dual_host.sh --foreground  # 前台诊断，不交给用户服务托管
```

`--status` 会读取当前运行实例保存的地图模式和地图集，并在静态地图模式下同时显示
`/fast_lio/localization_status`。脚本不会为了抢占 CAN 串口而杀死无法证明属于本项目
的程序。完整现场交接见 [终端交接文档](/home/slam/robot_j6m_ws/docs/HANDOFF.md)。

只有在分端诊断时才使用下面的手工顺序；它不能替代带 `--map-set` 的一键地图同步
和模式管理。

先在 J6M 的 VS Code 终端或 SSH 终端执行：

```bash
/map/autolabor_runtime/dual_host/bin/start.sh
```

它先启动 J6M `roscore`，然后等待 NVIDIA 的 Livox、看门狗和 CAN，不满足条件时不会启动导航。

再在 NVIDIA 执行：

```bash
cd /home/slam/robot_j6m_ws
./scripts/start_nvidia.sh
```

该命令依次建立 NVIDIA 硬件网关，等待 J6M FAST-LIO/move_base 就绪，再启动 ZED、YOLO 和 Qt/RViz。

当前室内版本已移除 GPS/WGS84 目标发送、GNSS 状态页和 RabbitMQ 模块。Qt 使用
`/Odometry`、注册点云和 IMU 判断 FAST-LIO 健康度，人工目标统一使用
`camera_init` 局部坐标或相对车体坐标。

停止 NVIDIA 端但保留 J6M：

```bash
./scripts/start_nvidia.sh --stop
```

停止两端：

```bash
./scripts/stop_dual_host.sh
```

该命令是同步关停：先停 NVIDIA 上的 Qt/视觉，再停 Livox/CAN 网关，自动回收具有本项目严格来源证据的遗留进程，确认 ROS 注册和 CAN 串口都已释放后，最后停 J6M。脚本正常返回即可立即重新启动；若仍有无法证明归属的占用者，会返回非零状态并列出具体 PID，避免误杀主机上的其他程序。

## 静态地图建图与录包

静态地图建图必须先使用无图模式启动完整双机栈，并确保 MID360、IMU、前后两只
固定物理口 LD19 都在线：

```bash
./scripts/start_dual_host.sh --restart
```

随后在 Qt 中执行：

1. 点击“录入静态地图”。后台同时启动 MID360 三维体素累积和双 LD19 二维占据建图。
2. 如需观察累计结果，在综合页点击“显示历史点云图”；它按需显示已经达到持久观测门槛的
   三维体素地图，约 `1 Hz` 更新，再次点击即停止预览传输，不影响最终地图内容。
3. 在符合运动安全条件的情况下覆盖需要建图的区域；建图过程中不要切换静态地图模式。
4. 点击“结束静态地图录入”，等待界面提示“三类静态地图均已保存，latest 已更新”。
5. 使用上面的 `--restart --map-set global_maps/map_sets/latest` 加载新地图。

每次成功建图会生成自包含目录：

```text
global_maps/map_sets/map_<时间>/
├── manifest.yaml
├── map_3d/       # MID360 /cloud_registered 跨帧体素 PCD，供三维重定位
├── map_2d/       # 前后 LD19 跨帧确认后的 PGM/YAML
└── map_fused_2d/ # LD19 占据图与 MID360 持久高度切片的占据并集
```

只有三类地图全部保存并且 `manifest.yaml` 标记为 `complete` 后，
`global_maps/map_sets/latest` 才会原子切换到新地图集。

Qt 的“开始录包”与“录入静态地图”是两个独立功能：“开始录包”只运行 rosbag 记录，
不会自动启动或保存地图。已有 bag 必须包含 `/cloud_registered`、
`/dual_lidar/scan` 和 `/Odometry`，才能离线生成同样的三地图地图集：

```bash
./scripts/build_static_map_from_bag.sh \
  rosbags/example.bag example_map
```

二维原始图严格只使用 `/dual_lidar/scan`；FAST-LIO `/Odometry` 只负责放置扫描。
历史虚拟 360° scan 会再次按前向/后向各 `120°` 截取，并删除车体矩形内的自反射。
某个 LD19 栅格至少需要在 5 个不同的已积分扫描帧中被命中，才会保存为静态障碍。

MID360 数据进入三维 PCD 前会按 FAST-LIO `/Odometry` 限制为车体周围 `20 m`，三维
体素至少需要在 3 个不同点云帧中出现。融合二维图不是直接投影整张 PCD，而是在
FAST-LIO 的 `camera_init`/地图坐标中截取 `Z=-0.4±0.2 m`，即闭区间
`[-0.6,-0.2] m`、总厚度 `0.4 m`。按当前
`base_link -> body ≈ (0.211, 0.02329, 0.95588) m` 和水平建图起点换算，该带约对应
离地 `0.356–0.756 m`，中心约为 `0.556 m`，用于补充 LD19 平面之上的中高度障碍。
该二维栅格还必须在至少 20 个不同 MID360 点云帧中出现才参与并集，因此跟车行人、
飞点和单帧远点不会直接固化为全局地图。若雷达高度、FAST-LIO 内部激光到 IMU 外参
或建图初始姿态发生变化，必须同步重算 `MAPPING_SLICE_CENTER_Z`；建图起点应位于水平
地面并保持车体姿态正常。

为避免上述中高度切片把车体反射或沿建图轨迹拖出的残影固化为静态障碍，生成器只对
二维切片启用两级随姿态裁剪，三维定位使用的 PCD 保持完整不变：每个点云必须与同时间戳
的 FAST-LIO `/Odometry` 精确配对，先逆变换到当时的 `base_link`，删除
`X=[-0.75,+0.75] m、Y=[-0.50,+0.50] m` 内的点；保存前再用导航实际含 padding 的
`1.24×0.90 m` footprint 沿完整轨迹做保守栅格扫掠，删除与扫掠区域相交的 MID360
切片格。轨迹按不超过 `0.05 m / 2°` 插值，`slice_observations.yaml` 会记录裁剪范围、
扫掠格和过滤计数；缺少这些 schema-2 证据的旧切片会被融合器拒绝，不能切换为新地图。

## 关键退化行为

- 前后 LD19 未连接：MID360 仍独立生成 `/scan`，FAST-LIO 与避障不受影响。
- 任一 LD19 数据超过 0.35 秒未更新：`/scan` 自动退回纯 MID360。
- MID360 或 IMU 缺失：J6M 主链不应进入可导航状态。
- 静态地图模式未发送 `/initialpose`、ICP 质量不合格或定位数据超时：状态不会保持
  `LOCALIZED`，导航速度门持续输出零速度。
- 建图时任一固定物理口 LD19 不在线：三地图建图拒绝启动，不会用 MID360 `/scan`
  冒充双 LD19 二维建图数据。
- CAN 未确认且 `REQUIRE_CAN=true`：J6M 一直等待，不会启动运动链。
- J6M 指令超过 0.25 秒未更新、节点所有权异常或 NVIDIA 视觉端退出：NVIDIA 看门狗持续输出零速度。

## 如何判断 FAST-LIO 与全局定位质量

Qt 的“FAST-LIO”页主要判断局部 FAST-LIO 里程计是否连续可靠，而不是只看 RViz
轨迹是否在动：

- `/Odometry` 与注册点云应稳定在约 `10 Hz`，IMU 应约 `200 Hz`；
- 三路数据年龄应分别小于约 `0.30 s / 0.30 s / 0.10 s`；
- `camera_init -> base_link` TF 必须连通；
- 近 2 秒不应出现大于 `0.15 m` 或 `5°` 的单帧跳变；
- 车辆静止满 5 秒后，窗口漂移小于 `0.05 m` 为正常，超过 `0.15 m` 判为异常；
- FAST-LIO 内部协方差只能反映估计器自信程度，不能替代外部真值测量。

界面综合为 `0–100` 分：`≥85` 且无关键故障为“健康”，`65–84` 为“注意”，
其余或任一关键流中断为“异常”。只有“健康”时 Qt 相对目标按钮才会放行。

静态地图模式还必须单独检查全局定位状态：

```bash
rostopic echo -n 1 /fast_lio/localization_status
```

- `WAITING_INITIAL_POSE`：尚未在 RViz 中设置初始位姿；
- `ALIGNING`：已经收到初值，正在进行粗、精两级 ICP；
- `LOCALIZED`：重叠率、RMSE 和内点数满足阈值，速度门可以放行；
- `DEGRADED` 或 `LOST`：匹配失败、成功结果过期或传感器数据过期，速度立即受阻。

状态消息同时包含 `overlap`、`rmse` 和 `inliers`。调试时可查看
`/fast_lio_localization/aligned_scan` 与 `/fast_lio_localization/prior_map` 是否重合，
以及 `/localization` 是否持续输出 `map -> body` 位姿。Qt 的 FAST-LIO 健康分正常
并不等价于全局地图定位已经达到 `LOCALIZED`。

## 安全启用运动

当前正常交付配置为：

```text
MOTION_ENABLED=true
FOD_MOTION_ENABLED=false
```

`MOTION_ENABLED=true` 只表示主控制链功能已启用，不等于允许任意实车测试。
`runtime/motion_authorized.ok` 是独立现场授权门；首次授权或标记缺失时，只有车辆架空或位于
封闭净空区、人员远离车轮、实体急停可用且 CAN 端口已逐个确认后，才执行：

```bash
./scripts/authorize_motion.sh --confirm-elevated-estop
```

未经当前任务明确授权，不发送导航目标或非零速度。获准做首轮运动验证时先限制在
`0.3 m/s` 以内，并保留全部定位、感知、急停、FOD 仲裁和跨机看门狗；不得为验证清扫逻辑
绕过这些 fail-closed 安全门。只有操作员明确要求撤销运动授权时才执行：

```bash
./scripts/authorize_motion.sh --revoke
```

## 构建、部署和检查

均在 NVIDIA 执行。包含 `fast_lio_localization` 的代码更新需要先停止双机栈，再重新
构建并部署到 J6M：

```bash
./scripts/start_dual_host.sh --stop
./scripts/build_workspace.sh
./scripts/health_check.sh --static
./scripts/deploy_j6m.sh
./scripts/sync_j6m_time.sh
```

部署完成后，可按需要使用无图或静态地图的一键启动命令。网络切换后可运行
`./scripts/health_check.sh --network`，实际主链启动后运行
`./scripts/health_check.sh --runtime` 做严格数据流验收；它发现缺流时返回非零但不会
停止服务。J6M 自身检查命令是：

```bash
/map/autolabor_runtime/dual_host/bin/health_check.sh
```

详细 topic 链和回滚说明见 [架构说明](/home/slam/robot_j6m_ws/docs/ARCHITECTURE.md)；当前未完成事项见 [工作交接](/home/slam/robot_j6m_ws/docs/HANDOFF.md)。

</details>
