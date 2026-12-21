# Rover-01 差速底盘标定

驱动轴中心在地面的投影为 base_footprint 原点。车体前向为 x，左向为 y，上向为 z。两轮半径 60 mm，轮距 300 mm，轮胎可见宽度 40 mm，支撑轮采用球形接头。导航使用 0.26 m 包络半径。每次生成时同时导出实体、坐标变换和 calibration.json。

## 本地验证

在已加载 ROS 2 Jazzy 环境的仓库根目录执行。下列输出目录必须尚不存在。

```bash
python3 -B rover/check.py
bash probe.sh /tmp/rv-planar planar M01
bash probe.sh /tmp/rv-hit planar M01 --contact-test
bash probe.sh /tmp/rv-cloud cloud M02
bash probe.sh /tmp/rv-rgbd rgbd M03
python3 check_probe.py /tmp/rv-planar /tmp/rv-hit /tmp/rv-cloud /tmp/rv-rgbd
```

测试只在仿真中运行。正常组先静止，随后以 0.30 m/s 直行 3 秒，停下后以 0.65 rad/s 转向 2 秒。利用独立的世界坐标真值检查位移和转角。允许偏差分别为 0.05 m 与 0.10 rad。挡板组人为阻断前进，用于核验接触传感器。接触样本按物理步记录，不能直接视为碰撞次数。

## 轮胎接触误差

初版圆柱轮胎按完整胎宽接触地面，M03 同一角速度指令下测得转角 1.478 rad，超过 1.30 rad 目标的容差。保持外观、质量、惯量与轴距不变，将接地部分近似为胎面中间 4 mm 宽的窄带后，开发测试得到以下结果。

|场景|传感器配置|前向位移（米）|转角（弧度）|
|---|---|---:|---:|
|M01|二维激光、惯导、轮速|0.906|1.297|
|M02|增加 16 线激光|0.908|1.295|
|M03|增加 RGB-D|0.907|1.297|

这些是单次标定观测。窄带近似改变了轮缘碰撞几何，不足以证明真实轮胎摩擦、侧滑或越障性能。底盘接触传感器只覆盖 deck_collision。即使记录为空，也需要另查车轮、上层结构与障碍物的距离。动态障碍采用圆柱代理。三维扫描和深度图是否能完成定位建图需另行评估。
