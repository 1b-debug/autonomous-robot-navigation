# 运行、验证与停止

## 第一次复核

从仓库根目录执行。离线复核只需 Python 3.12 和 NumPy 1.26.4。下列命令以 Linux 为例，输出的六组建图误差和 58 次任务判定应与[建图报告](mapping.md)和[逐项结果](tables.md)一致。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -B replay_maps.py
.venv/bin/python -B replay_navigation.py
.venv/bin/python -B -m unittest test_policy test_comparison
.venv/bin/python -B build_tables.py --check
.venv/bin/python -B check_links.py
```

回放以公开的派生数值为起点。导航的 records.json 保留条件、收据摘要、终点真值、末段速度、审计统计和异常。脚本重新计算位置与角度、停车、成败、惩罚和配对。未公开全部传感器流、进程日志或机器路径，离线命令无法重新认定每次原始接触消息的完整性。建图使用已插值轨迹，原始观测到共同网格的步骤见 [paired_map.py](../paired_map.py)。

## 仿真环境

基准为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic，使用系统 Python 和本机 ROS 发行包。必须在隔离仿真环境中运行。使用前退出自建 Python 虚拟环境，检查 ROS 安装目录和系统 Python 的导入路径。[版本清单](versions.tsv)记录此次使用的关键二进制包版本。其用途是比对环境，不能保证旧版软件包一直可下载。

在已配置对应 ROS 软件源的 Ubuntu 环境中，按需安装以下组件。完整闭环需要 Navigation2、示例差速仿真、Gazebo 桥接、激光建图和图优化组件。三维传感器需要可用的无界面渲染。

```bash
sudo apt install build-essential cmake python3-numpy python3-yaml \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-robot-state-publisher \
  ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim ros-jazzy-slam-toolbox \
  ros-jazzy-rtabmap-slam ros-jazzy-rtabmap-msgs
source /opt/ros/jazzy/setup.bash
python3 -c 'import rclpy, gz.transport13, gz.msgs10, numpy, yaml, nav2_simple_commander'
python3 -B rover/check.py
bash planners/build.sh
source "$HOME/robotics-autonomy/planners/install/setup.bash"
```

构建脚本串行编译，安装到用户目录并运行 CTest，其中包括插件加载测试。使用自定义构建目录时将其作为 build.sh 第一个参数，同时修改上述 setup.bash 路径。标准 Waffle 和 Rover 默认共用实验锁，同一时间运行一项。以下每段命令使用新的目录。

## 平台和功能

```bash
D=$(mktemp -d)
bash trial.sh "$D/waffle"
bash probe.sh "$D/bench" planar M01
python3 -B check_probe.py "$D/bench"
python3 -B run_rover.py "$D/basic" --scene M01 --seed 101 --strategy fixed --fault clean --recover
python3 -B audit_route.py "$D/basic"
python3 -B audit_scans.py "$D/basic"
python3 -B audit_timing.py "$D/basic"
python3 -B audit_gate.py "$D/basic"
```

标准平台取自 Nav2 的 TurtleBot3 Waffle 示例。两台机器人在 M01 共用平面激光、里程计、同一地图及首末位姿。模型、控制器参数和采样率仍有差异，不能作为同一机械系统的性能排名。Rover 的驱动与传感器实测见[标定说明](../rover/README.md)。

|要复测的行为|run_rover.py 的参数，另给独立输出目录|
|---|---|
|四目标巡航|`--scene M02 --strategy fixed --fault clean --recover`|
|较大定位步长的四目标巡航|`--scene M02 --seed 47 --motion stride --strategy fixed --fault clean --recover`，使用 bench 可复核转向噪声组|
|临时占道后重获路径|`--scene M02 --mission closure --strategy fixed --fault clean --recover`|
|人工注入横向先验偏移|`--scene M01 --mission relocalize --strategy fixed --fault clean --recover`|
|短暂激光断流|`--scene M01 --strategy adaptive --fault outage --recover`|
|阻断上游控制指令|`--scene M01 --strategy fixed --fault clean --command-loss --recover`|
|动态交会开发例|`--scene M03 --strategy adaptive --fault clean --recover`|
|采样规划和局部控制替换|`--planner rrt --controller mppi` 或 `--planner navfn --controller dwb`|

失联专项预期无法到达，使用 audit_gate.py 核对置零和停稳。导航失败、碰撞或停稳证据不足时 audit_route.py 返回非零。导航程序本身退出 0 只说明客户端完成，仍需独立审计。每次保存 task.json、世界文件、参数、目标、驱动、轨迹、真值、接触及退出记录。运行时勿向控制器提供评测文件。

## 建图

```bash
python3 -B run_rover.py "$D/map" --mapping --profile planar --seed 71
python3 -B audit_map.py "$D/map"
python3 -B backend.py "$D/map"
```

换用新的输出目录，把 profile 改为 cloud 或 rgbd 可采集点云或彩色深度组合。只切换传感器而不设置 mapping 时仍为已有地图导航。图优化配置可用 graph_check.py 核查数据库。三路同种子完整目录传给 paired_map.py，可复算共同网格上的误差。audit_map.py 会另存预览，已封存的批次只能在副本上运行该命令。

## 预注册与本地再执行

|批次|源提交|计划|
|---|---|---|
|原始与补充建图|fcb8bfb|[原计划](../results/maps/map-v1.json)、[同一槽位的补测](../results/maps/map-supplement.json)|
|正式导航|b10bee0|[58 次闭环](../results/navigation/plan.json)|
|启动回归|f1646b8|[10 次功能检查](../results/startup/plan.json)|
|转向噪声探索 turn|cd9b190|[6 次巡航](../results/turn/plan.json)|
|更新步长探索 stride|ed17248|[3 次巡航](../results/stride/plan.json)|

重跑原版时，在独立 Git 工作树检出相应提交，确保源码字节与计划 inputs 一致。与原始计划不同的包版本、磁盘门槛和参数必须另存新计划。车载计算使用仿真时钟，墙钟、渲染、消息调度与行人交会会波动。固定种子不能保证逐帧一致。

[prepare_batch.py](../prepare_batch.py) 为新机器生成本地副本，检查源版本、生成实际依赖摘要，并按本地可用磁盘设置保护条件。原计划中的通用挂载点只对应原实验磁盘布局。新运行会生成独立计划摘要。完整导航需要预留约 3 小时和 30 GiB 的批次空间，另留系统余量。

```bash
git worktree add --detach "$D/original" b10bee0
python3 -B prepare_batch.py navigation "$D/original" "$D/rerun"
python3 -Bu "$D/rerun/source/batch.py" "$D/rerun"
python3 -B nav_report.py "$D/rerun" > "$D/metrics.json"
python3 -B compare_navigation.py "$D/metrics.json"
```

建图用 maps，回归用 startup，分别检出对应提交。完整三路建图用 map_report.py 代替 nav_report.py。请不要将新跑出的指标混入原始成绩。批次中任一进程失败都会导致最终非零退出，先看 index.json 的条数和逐次回执。单次运行按 Ctrl+C 请求退出，批量停止可在另一终端于批次目录创建名为 stop 的空文件。确认相关进程都已退出后再处理停止标志。已结算记录按摘要核对后跳过，缺回执的目录需单独保存和排查。仅清理自己本次创建的输出，工作树使用 Git 的 worktree remove 命令按目录解除。
