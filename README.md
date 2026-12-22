# 室内差速机器人自主导航

机器人报告「已到达」时，离目标还有多远？一次四点巡航中，定位器给出的距离是 4.6 厘米，仿真真值却是 63.9 厘米。这里用两套独立记录追踪差异。导航栈依靠激光、地图和轮速行驶，评测端在运行结束后核对目标、真值、接触与停稳。

[观看 45 秒演示](media/demo.mp4) · [视频数据与计时说明](media/README.md) · [中文技术报告](docs/report.md) · [运行手册](docs/reproduce.md) · [版本与下载校验](CHANGELOG.md)

![三个仿真场景和目标路线](docs/scenes.svg)

## 先看结果

|问题|观测|证据|
|---|---|---|
|规划器和控制器怎样影响到达？|正式 58 次尝试中 35 次通过。启动、超时、接触与停车证据均纳入判定|[逐次结果与配对差](docs/tables.md)|
|联合限速与调整膨胀半径能降低风险吗？|联合与固定在可比的五组中均为 2/5。动态留出 18 次有 16 次记录接触|[研究论文初稿](docs/paper.md)|
|三类传感器如何改变轨迹漂移？|原批次 8/9 完成。中断的一次补测单列|[三路建图](docs/mapping.md)|
|哪些结果可以推广？|三项论文尝试均为替代验证，结论限于受测配置|[文献综述](docs/literature/README.md) · [复现附录](docs/replication.md)|

## 离线复核

从仓库根目录执行，使用 Python 3.12。已有对应 NumPy 时可略过安装。离线脚本读取仓库内的派生数据，无需仿真器。

```bash
python -m pip install -r requirements.txt
python -B replay_navigation.py
python -B replay_maps.py
python -B -m unittest test_policy test_comparison
```

核对 58 条导航记录、建图配对和策略单元测试。完整记录包含未达到目标的任务。缺少原始观测时，离线回放无法独立发现未被仿真器记录的碰撞。

## 运行闭环仿真

按[环境清单](docs/versions.tsv)和[构建步骤](docs/reproduce.md)准备 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。Waffle 用于最小验证，[Rover-01](rover/README.md) 用于导航和建图。以下示例在已加载环境的独立终端运行。

```bash
D=$(mktemp -d)
python3 -B run_rover.py "$D/basic" --scene M01 --seed 101 --strategy fixed --fault clean --recover
python3 -B audit_route.py "$D/basic"
```

检查输出中的 `verified`、终点误差与接触采样数。退出码 0 只说明导航客户端结束，仍需核查审计结果。仿真期间请勿接入真实底盘。动态交会的失败限制了这套策略的适用范围。

[使用范围和第三方来源](LICENSE.md) · [插件许可](planners/LICENSE) · [全部测试入口](.github/workflows/replay.yml)
