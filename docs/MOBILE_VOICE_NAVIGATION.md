# 安卓手机语音导航网页 App

手机与机器人处于同一个局域网时，可用手机录音发送导航指令，也可输入文字。
手机页面显示识别文字、Qwen 分解后的步骤和实际任务结果，并提供取消本次 AI 任务的按钮。

链路为：手机 MediaRecorder 录音 → 本机 HTTPS 接口 → FFmpeg 解码 → 本地 Whisper medium →
已有 `/sweeper_ai/submit_text` → Qwen 固定工具计划 → 导航、覆盖或 BEV 清扫模块。
语音在机器人计算机上识别，不使用手机厂商的云端语音服务，也不要求机器人接 USB 麦克风。

## 第一次连接

电脑桌面 `/home/slam/Desktop/手机语音导航/` 已放置：

- `连接说明.txt`：当前地址、操作步骤和专用连接链接。
- `连接二维码.png`：供手机扫码连接，不要公开分享。
- `phone-ca.crt`：本机 HTTPS 的 CA 证书；私钥只在项目运行目录。

当前 Wi-Fi 地址为 `192.168.1.117`，初次在手机 Chrome 打开
`http://192.168.1.117:18889`，按页面下载并安装证书。安卓设置中可搜索“安装证书”，选择
“CA 证书”，安装 `phone-ca.crt`；不同品牌的菜单名称可能略有差异。证书名称是
`Autolabor Phone Local CA`，页面和桌面说明同时给出 SHA-256 指纹。

安装证书后，扫描桌面的连接二维码，用 Chrome 打开。浏览器菜单选择“添加到主屏幕”
或“安装应用”，就可以从手机桌面的图标进入。当前应用地址是
`https://192.168.1.117:18888/`；直接输入地址时，需要在“连接与安装”中填写桌面说明里的连接码。

手机浏览器的麦克风接口要求可信的 HTTPS；仅跳过证书错误页面不等于完成信任配置。
参见 [MDN：getUserMedia](https://developer.mozilla.org/en-US/docs/Web/API/MediaDevices/getUserMedia)。
本项目提供 manifest、独立窗口样式和 service worker；安装入口由浏览器提供，参见
[MDN：安装 PWA](https://developer.mozilla.org/en-US/docs/Web/Progressive_web_apps/Guides/Making_PWAs_installable)。

## 发送指令

1. 页面显示“已连接机器人”后，点击麦克风开始录音。
2. 说完后再次点击“结束并发送”。最长 30 秒，到时会结束并发送；点击“放弃本次录音”则不上传。
3. 等待本地语音识别和 Qwen 解析，页面会显示原文、任务步骤及结果。
4. 需要修改时，点击“编辑识别文字”，修改后发送新指令。

示例：“查看当前导航状态”“向前走两米，然后清扫周围垃圾”。区域覆盖只能使用当前地图
实际保存的区域；未给出距离、坐标或缺少可用区域时，系统会要求补充。

语义解析和 AI 控制权限沿用 Qt；手机的“开启语义解析”只调用已有 parse 开关，
不会开启 AI 控制或底盘。Qt 的 AI 控制关闭时，移动/清扫指令返回步骤预览；开启后按原接口执行。
本次会话继续 `--no-chassis`、AI 控制关闭。手机没有直接发送车速的接口。
手机录音不改变 Qt 的本机麦克风授权，二者是独立的音频输入来源。

手机关闭页面、锁屏、断开 Wi-Fi 不会自动取消已提交的导航任务；需要取消时使用“取消本次 AI 任务”。
该按钮只取消本页提交的 AI 请求，不替代实体急停，也不会取消其他操作者的任务。
断网不会自动缓存并重发指令。上传具有唯一请求 ID，相同 ID 和内容重复提交只处理一次。

## 启停与地址变化

新的完整导航会话会自动启动手机接口，作为可选进程；接口失败不影响原导航。
当前已启动的导航可以单独添加手机接口，不必重启 Qt、雷达和相机：

```bash
cd /home/slam/robot_j6m_ws_conbine
python3 scripts/mobile_voice.py start
python3 scripts/mobile_voice.py status
```

停止或重启手机接口：

```bash
python3 scripts/mobile_voice.py stop
python3 scripts/mobile_voice.py restart
```

换 Wi-Fi 或本机 IP 改变后，执行 `restart` 更新服务器证书的 IP、连接说明及二维码；CA 不变，
已安装过 CA 的手机无需重新安装证书，但需要用新地址连接。固定路由器 DHCP 地址可以避免地址经常变化。
完整导航停止时，手机接口及其 Whisper 进程一起退出；已存地图和录包不变。

配置位于 `config/mobile_voice.json`。HTTPS 使用 18888 端口，18889 仅提供首次连接说明和公开证书，
不提供控制 API。独立启动日志为 `runtime/mobile_voice/server.log`；随完整导航启动时在
`runtime/conbine_live/session-*/mobile_voice.log`。

证书、连接码位于 `runtime/mobile_voice/`，不进入 Git。连接码只用于这一个手机接口；
Qt 的原会话令牌保留在服务端，不发送到手机。所有 API 都验证连接码，不开放跨站访问。
上传音频解码后删除临时文件，不自动开始 rosbag、录屏或长期音频录制。

## 同一 Wi-Fi 下连接超时的排查记录

2026-11-07 检查发现，本机 `wlan0=192.168.1.117/24` 与雷达侧
`eth1=192.168.1.50/24` 使用同一网段。主路由表中 eth1 优先，导致网页从 Wi-Fi
地址返回给同网客户端的数据也选择 eth1。已为 Wi-Fi 连接 `SR800D-64DDAC-5G`
加入独立路由表 117 和优先级 11117 的规则：只将源地址 `192.168.1.117`、目标
`192.168.1.0/24` 的数据送回 wlan0。规则已在线应用并保存到该 Wi-Fi 配置，
没有重连网络；原 J6M 的临时主机路由、雷达路由和默认路由保持原样。

可以检查当前选择的返回网口（把目标换成手机的实际 IP）：

```bash
ip route get 192.168.1.235 from 192.168.1.117
ip rule show
ip route show table 117
```

第一条应显示 `dev wlan0 table 117`。这条规则对应当前电脑 IP；同一 Wi-Fi 下
DHCP 地址改变时，需要同步更新规则的源地址，并重启手机接口更新证书和二维码。
其他 Wi-Fi 配置不会继承此规则。此次本机 HTTP/HTTPS 均返回 200，J6M 从局域网
访问说明页也返回 200。用户首次重试反馈仍超时；随后 21:26 日志记录 Wi-Fi 客户端
`192.168.1.235` 成功打开说明页，并两次下载 CA（均返回 200）。该 IP 尚待用户确认，
手机安装 CA、进入 HTTPS App 和录音仍待实机验证。记录位于
`validation/mobile_voice_connectivity_20261107/`。

## 文件与部署

- `scripts/mobile_voice.py`：独立启停，附着到当前完整导航会话。
- `scripts/mobile_voice_setup.py`：生成本地证书、连接码、地址和桌面说明。
- `scripts/mobile_voice_server.py`：HTTPS、异步录音任务和 ROS 接口适配。
- `src/sweeper_mcp/scripts/mobile_asr_worker.py`：上传音频的独立 Whisper 进程。
- `src/sweeper_mcp/mobile/`：手机页面、录音、安装清单、静态缓存和图标。
- `scripts/test_mobile_voice.py`：无 ROS 运动调用的接口测试。

本机复用已安装的 Whisper Python 环境和 medium 权重；换电脑时修改配置中的路径。
服务器需要系统 Python 的 `cryptography`、`requests` 和系统 `ffmpeg`。二维码生成使用本地依赖目录：

```bash
python3 -m pip install --target runtime/mobile_voice/python qrcode==7.4.2
python3 scripts/mobile_voice_setup.py
```

二维码依赖缺失时仍会生成文字连接说明，语音接口不依赖二维码库。

## 已验证结果

2026-11-07，使用已有中文合成录音“检查机器人状态和定位状态”，转为手机常用的 WebM/Opus，
通过实际局域网 IP 的 HTTPS 上传，并用本地 CA 校验服务器证书。Whisper 识别内容正确，
Qwen 生成查询工具并获得真实 ROS 查询结果，最终 `SUCCEEDED`。
加入模型启动预热后的实测 ASR 为约 3.08 秒，整条链路约 18.28 秒；控制授权保持关闭。
首次未预热时出现过空转录，失败回执保留；之后沿用现有 Whisper 的静音预热方式。

6 项传输/调度测试通过，覆盖未连接请求、跨站请求、重复提交、转录中取消、转录转发和错误音频。
桌面 Firefox 136 的 450 像素窄窗口检查通过：无水平溢出、HTTPS 上下文、service worker
注册成功、模拟麦克风可启动并放弃且不上传。界面截图为 `validation/mobile_voice_20261107/phone_ui.png`。
这是电脑侧浏览器验证；安卓实机的证书安装、桌面入口和真实手机麦克风尚待手机同网后验证。

```bash
python3 scripts/test_mobile_voice.py -v
node --check src/sweeper_mcp/mobile/app.js
```

测试记录、真实语音链路及浏览器检查保存在 `validation/mobile_voice_20261107/`。
