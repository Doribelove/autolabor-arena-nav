当前采用：六类 FCOS / 1280 / epoch02 / J6M nash-m BPU
仅前视ZED左目RGB识别，另外三路仅BEV和Qt预览。行人不作为垃圾。
用户确认效果足够，已停止继续训练优化。
fcos_vehicle_epoch02.pt：训练权重
fcos_vehicle_float.onnx：浮点导出
fcos_vehicle_e2_nash_m.hbm：板端模型
deployment_profile.json：当前模型位置、运行库及六类阈值
bev_detector.json：当前后端及前视选择
manifest.json：SHA-256、验证指标及报告路径
旧配置备份见manifest。迁移板卡时按新板卡路径调整deployment_profile。
