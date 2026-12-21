# 室内差速机器人自主导航

机器人在办公室里遇到移动障碍物时，导航栈报告到达是否意味着全程安全？这个仓库把两件事分开检查。一条链路用激光、里程计和地图完成定位与导航，另一条链路从 Gazebo 读取位置真值与底盘接触记录，离线复核实际发生的事情。

## 在本地复测

开发环境为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Sim 8.15。需要 Nav2、Nav2 Simple Commander、示例 Waffle 仿真包、ros_gz、SLAM Toolbox，以及系统 Python 环境中的 NumPy、PyYAML、Gazebo Transport 13 和 Messages 10。先加载 ROS 环境，所有命令从仓库根目录执行，使用未占用的输出目录。请勿连接真实底盘。

```bash
source /opt/ros/jazzy/setup.bash
python3 -B rover/check.py
python3 -B run_rover.py /tmp/office-01 --scene M01
python3 -B audit_route.py /tmp/office-01
```

- M01 是标准办公室，沿中央通道前进约 4.9 米。
- M02 包含四间办公室和一条走廊。机器人穿过窄门，再依次前往走廊和另一房间。
- M03 包含横穿通道的圆柱形行人代理。加入 `--guarded` 可启用前方停车区和 0.35 m/s 速度上限。
- `--profile cloud` 或 `--profile rgbd` 为传感器配置。仅设置该参数，导航定位仍使用二维激光。详见[底盘与传感器标定](rover/README.md)。

运行器使用独立 ROS 域、Gazebo 分区和本地锁，仿真期间不要修改源码。按 Ctrl+C 请求停止。每次输出保留世界、机器人模型、标定、控制参数、启动命令和停止记录。任务失败时请同时查看 navigate.log、nav2.log、contacts.csv 和 exit。检查程序会在未达到判据时返回非零退出码。

## 二维激光建图

```bash
python3 -B run_rover.py /tmp/office-map --mapping
python3 -B audit_map.py /tmp/office-map
```

使用 SLAM Toolbox 在线异步建图，机器人按仿真时钟直行、转向并返回。已知地图由场景生成器同步导出，建图时没有启动地图服务器或 AMCL。控制脚本不访问真值。输出 grid.bin 为有符号 8 位占据栅格，grid.json 存放尺寸、分辨率和原点，mapped.csv 保存估计轨迹。复核脚本另存 mapped.pgm 供浏览。

每隔 0.1 秒对齐真值与估计，时间间隙超过 0.25 秒的区间不插值。坐标仅平移已知出生点，不拟合尺度或最优刚体变换。相对位移误差按一秒间隔、世界坐标下的位置增量计算。占据单元到场景表面的距离是单向量，不能衡量未建出的墙体。

## 结果边界

这是纯仿真开发平台。原始时序受启动与渲染影响，固定随机种子不能保证两次行人交会相位相同。到点判据包括每个目标的真值位置与角度、静止采样以及底盘接触。接触传感器覆盖有限，不能据此宣称整机无碰撞。开发试验与冻结后的正式对照分别报告。

## 依赖与来源

系统使用 [Nav2](https://github.com/ros-navigation/navigation2) 的导航插件、启动程序及运行时读取的示例参数，使用 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) 建图，通过 [ros_gz](https://github.com/gazebosim/ros_gz) 连接 Gazebo。上游软件按各自许可证使用。Rover-01、场景生成器、实验调度和离线评价在本仓实现。
