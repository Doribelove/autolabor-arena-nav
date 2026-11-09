# MID360 → J6M 激光导航：文章配套 Demo

解压后先看 `figures/data_chain.png`，再对照 `project_extract/` 中的工程源码。
本包是文章所用代码、配置和运行检查的轻量摘录，包含一个可以直接运行的高度筛选示例。
源码保留原目录关系。完整工程中的 FAST-LIO、Livox 驱动、ROS 依赖、地图和构建产物由原工程提供。

## 1. 直接运行的小例子（Windows / Linux）

需要 Python 3，无额外 Python 依赖。

```text
python scripts/height_demo.py
python scripts/check_bundle.py
```

第一个例子展示同一地面点在 lidar、base_link 和地面高度之间的关系，及当前 Z 范围如何筛点。
第二个命令核对包内摘录源码的 SHA-256。

## 2. 文章与文件的对应关系

| 文章内容 | 包内文件（project_extract/ 下） |
| --- | --- |
| 两路数据的连接和外参传递 | j6m_fastlio_navigation.session.launch |
| MID360 点云转 base_link、车体裁剪、保留时间戳 | src/scripts/robot_bringup/src/livox_custom_to_pointcloud.cpp |
| 高度筛选与 LaserScan 投影 | src/scripts/robot_bringup/launch/scan_mid360_avoidance.launch |
| 扫描转发 | src/scripts/robot_bringup/scripts/mid360_scan_guard.py |
| FAST-LIO 输入与 IMU 外参 | src/localization_fastlio/FAST_LIO/config/mid360.yaml |
| camera_init → body → base_link | src/scripts/robot_bringup/launch/fast_lio.launch |
| 先验 PCD、粗精 ICP、map → camera_init | src/localization_fastlio/fast_lio_localization/src/fast_lio_map_localizer.cpp |
| 定位参数 | src/localization_fastlio/fast_lio_localization/config/mid360.yaml |
| 局部规划插件名称和参数 | src/navigation_arena/igo_local_planner/igo_plugin.xml、config/igo.yaml |
| CDLL、plugin XML、IGOConfig、launch 参数检查 | scripts/conbine_live/run_inner.sh 的 check 分支 |

`j6m_fastlio_navigation.session.launch` 取自 2026-11-07 实际部署会话；它传递的外参优先于各子 launch 中的默认值。
`run_inner.sh` 是部署源码摘录，运行时使用完整工程生成的 /tmp/overlay、/tmp/persistent 和 ROS 环境。

## 3. 这辆车的坐标与数值

```text
map → camera_init → body → base_link
T_map_base = T_map_camera_init × T_camera_init_body × T_body_base
```

- MID360 离地 0.90 m，base_link 离地约 0.25 m。
- 雷达相对 base_link：平移 (0, 0, 0.65) m；这份配置的安装旋转为零。
- body → base_link：(-0.011, -0.02329, -0.60588) m；body 为 FAST-LIO IMU 坐标系。
- 避障点云高度范围：base_link Z = [0.40, 0.80] m。
- 在平地上，对应离地约 [0.65, 1.05] m。
- 裁剪矩形：base_link X = [-0.75, 1.22] m，Y = [-0.50, 0.50] m。
- 扫描范围 0.5～12 m，角分辨率 0.25°；先验二维地图为 1311×670 格、0.1 m/格。

### 与文章一句话的对应修正

当前实时避障支路用配置中的固定安装外参，把 CustomMsg 点变换到 base_link；它保留输入 header.stamp。
接下来的 LaserScan 投影也以 base_link 为参考，因此这一路不需要每帧查询动态 TF。
文章中“扫描投影先查询采集时刻的坐标变换”建议改为：

> 扫描支路先按安装外参将点云变换到 base_link，裁掉车体自身点、筛选高度，再生成 LaserScan，并保留原始观测时间戳。

地图定位和代价地图仍通过 TF 对齐到地图坐标系。底层 J6M 系统与其中的 Ubuntu ROS 运行环境是两层；文中的 Ubuntu 指 ROS 运行环境。

## 4. 已运行 ROS 环境中的检查

在加载了完整工程环境的 J6M ROS 终端运行：

```bash
bash scripts/check_chain.sh
```

脚本依次读取系统时间、话题帧率、消息头、地图元数据、TF、定位状态及局部规划器名称。
每项带时间上限，日志按终端原样输出。
单独排查插件时：

```bash
rospack find igo_local_planner
rosparam get /move_base/base_local_planner
python3 -c 'from igo_local_planner.cfg import IGOConfig; print("IGOConfig OK")'
```

在原完整工程生成的板端会话内，`run_inner.sh check` 会检查共享库加载、插件资源、生成接口和 launch 展开。
文章中的约 10 Hz 是当时运行记录；本附件的小例子使用明确标注的演示点。

## 5. 文件与来源

- `figures/navigation_view.png`：2026-11-07 导航地图与代价地图记录。
- `figures/data_chain.png`：文章数据链图。
- `SOURCE_MANIFEST.json`：摘录路径、大小和哈希。
- FAST-LIO：https://github.com/hku-mars/FAST_LIO
- ROS REP-105：https://www.ros.org/reps/rep-0105.html

摘录文件保留原包许可声明；FAST-LIO 配置和 launch 随附原 GPL-2.0 许可。
附件不包含 rosbag、完整地图、SDK、模型或二进制文件，因此适合直接作为文章源码附件上传。
