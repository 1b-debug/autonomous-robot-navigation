# 固定折线上，调节车速能否减小路径偏差？

## 复现附录 D10　替代验证

Macenski 等人的 [Regulated Pure Pursuit for Robot Path Tracking 第 5.3 节表 2](https://arxiv.org/pdf/2305.20026#page=8) 在 1.5 m 宽的走廊里布置约 0.7 m 的交错障碍，使用实体 Tiago 和 AMCL。PP、APP、RPP 各跑 5 次，原表时间依次为 13.0、12.7、13.3 s，平均路径距离为 0.100、0.059、0.052 m，三组均无碰撞。用表中四舍五入后的数值计算，RPP 相对 APP 减少约 11.9%，正文给出 14%，这里只检验方向。

本试验只复核连续改变方向时的跟踪机制。沿用现有 M02 走廊与门洞，净宽 1.38 m，不新增障碍。固定折线由左至右穿过通道，横向极值 ±0.32 m。Rover-01 轮半径 0.06 m、轮距 0.30 m，圆形保护半径 0.26 m。三法使用同一组初始里程计误差、同一路线和同一 20 Hz 时钟，禁止重规划。左右轮角速度分别为 (v ∓ 0.15ω)/0.06，按恒定转速圆弧积分。控制器仅使用独立积分的里程计，评测程序读取世界位姿。没有打滑、传感器更新或地图估计，五次只反映小幅初始偏差的敏感性。

## 结果与判定

冻结方案摘要为 `06a6ca356576cadbe4459b30b5b1f2e8f6c5d97ca378c41c2e45de844a8adc26`。判据要求 RPP 对 PP 和 APP 的平均改善分别至少 10 mm，同时无接触到达率不下降，平均增时不超过 20%。**联合判据未达到**。RPP 相比 PP 少偏离 24.979 mm，耗时增加 0.80%。相比 APP 仅少偏离 0.0145 mm，耗时相同。这里的微小差别只表征数值模拟，不能视作实车可测收益。

|方法|到达|接触|耗时含停车 / s|路程 / m|均速 / (m/s)|平均中心距 / m|各次最小净空的均值 / m|平均偏差 / mm|
|---|---|---|---|---|---|---|---|---|
|PP|5/5|0|12.55|6.575|0.524|0.674|0.370|74.845|
|APP|5/5|0|12.65|6.675|0.528|0.653|0.313|49.880|
|RPP|5/5|0|12.65|6.674|0.528|0.653|0.313|49.866|

五个种子按 101、103、107、109、113 排列，RPP 减 PP 的平均路径距离差分别为 −25.251、−24.989、−25.028、−24.983、−24.646 mm，每次增时 0.10 s。RPP 减 APP 的差分别为 −0.0118、−0.0079、−0.0162、−0.0160、−0.0208 mm，每次增时 0 s。没有保护停车或超时，惩罚均值等于实际耗时。

APP 与 RPP 在五组中的最大逐时速度差仅为 0.0104～0.0121 m/s。两者前视规律相同，额外调速在这条路线上的影响很小。PP 切弯后反而更远离墙面。这里没有论文中的交错障碍，无法检验其避障收益，三组零接触也不足以推断安全性排序。

### 三种控制器

- PP 使用 1.2 m 固定前视距离。APP 和 RPP 将上一周期实际线速度乘以 1 s，截断至 0.25～1.2 m。三法均取投影点前方首个出圆交点，剩余路径在圆内时取终点。曲率为车体系目标横向位移的两倍除以目标距离平方，横向以左为正。
- RPP 用期望速度分别计算曲率和障碍限速，取较小值并设 0.25 m/s 下限。半径小于 0.90 m 时乘以半径与 0.90 m 的比值。到障碍边界的中心距小于 0.60 m 时乘以距离与 0.60 m 的比值。直接对 M02 矩形边界求距离，免去代价地图反算。角速度用限速后的速度与曲率相乘。
- 共同限制为 0.8 m/s、行驶中加减速 0.2 m/s²、角速度 3.2 rad/s。原文把角速度上界单位写成 rad/s²，此处按角速度解释。共同使用剩余直线距离制动包络、末端原地对准与紧急停车，后两者允许直接归零。每 0.05 s 预测圆弧至 1 s 或前视距离，预测接触立即停车。
- 已核对 Nav2 Jazzy 的[前视距离与约束顺序](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)、[调速函数](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_regulated_pure_pursuit_controller/include/nav2_regulated_pure_pursuit_controller/regulation_functions.hpp)和[参数默认值](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_regulated_pure_pursuit_controller/src/parameter_handler.cpp)。本地安装包为 1.3.14，查阅的是 Jazzy 分支，未断言两者源码完全相同。试验采用独立 Python 实现，未调用 Nav2 插件。调速参数采用分支默认值，未假定与论文实机相同。

### 如何复算

在导航仓根目录执行。使用 Python 3.14.3 标准库。输出目录使用新的空路径，禁止复用已有实验目录。

```sh
python -B replication/pursuit/test_study.py
python -B replication/pursuit/study.py plan ../pursuit-local
python -B replication/pursuit/study.py formal ../pursuit-local 上一步输出的摘要
python -B replication/pursuit/verify.py ../pursuit-local/formal
```

首条命令验证转弯、直行、墙距、参考路径、前视、限速和停车。方案绑定源码字节与 Python 环境，换系统或换行符会改变本地摘要。程序逐步输出轨迹到各次 CSV，结果逐次更新至 results.json。复算程序检查 15 项输入、逐文件摘要、独立运动学积分、点到线段距离和所有统计。异常时非零退出，保留原目录。不要使用 Python 的 -O 选项。

时间含停稳 0.50 s。世界位置误差不超过 0.10 m，航向误差不超过 0.10 rad，且 30 s 内无采样接触才算成功。每 0.05 s 记录中心至最近障碍边界的距离，减去 0.26 m 得净空。采样无法排除间隔内接触。平均路径距离按每次的时间样本取算术平均，再对共同成功的种子等权平均。失败记 30 s，保留在通过率分母中。单图单线只给描述性比较。
