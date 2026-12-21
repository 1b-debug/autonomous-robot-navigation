# 室内采样规划器

在 Ubuntu 24.04 上使用 ROS 2 Jazzy、Nav2、ament_cmake、CMake、Make 和支持 C++17 的 g++。从导航仓库根目录运行以下命令，构建产物默认写入家目录，源码留在仓库。独立测试无需启动 Gazebo。

```bash
bash planners/build.sh
source ~/robotics-autonomy/planners/install/setup.bash
ctest --test-dir ~/robotics-autonomy/planners/build -V
```

预期几何与搜索测试通过，pluginlib 能按类名实例化已安装的共享库。失败退出码非零，检查构建终端及 build/Testing/Temporary/LastTest.log。可用 Ctrl+C 中断构建。每个新终端启动导航前都要加载上述 setup.bash。

仅替换 planner_server 对应字段，保持其他节点、代价地图、行为树及局部规划器配置相同。

```yaml
planner_server:
  ros__parameters:
    planner_plugins: [GridBased]
    GridBased:
      plugin: "indoor_planners::RRTStar"
      seed: 17
      max_iterations: 2000
      timeout_ms: 300
      robot_radius: 0.26
      step_m: 0.45
      cost_weight: 2.0
```

## 实现和边界

每次请求复制加锁的全局代价地图，重新初始化伪随机数。每十次采样有一次直接朝目标扩展。步长限制最近点的扩展距离，邻域择父与重连允许最长两倍步长。重连同步更新后代累计代价。代价沿边按四分之一格或更细的步距作梯形积分，单位长度开销为 1 加权重乘以格值除以 252。预算内在目标邻域比较完整路径，再按地图分辨率加密，保留起终点姿态。参考 [Karaman 和 Frazzoli 的采样规划研究](https://doi.org/10.1177/0278364911406761)。这是有限迭代的工程变体，不据此断言理论最优或复现论文数值。

未知格和致命障碍格均视为障碍，253 格禁止中心进入。碰撞半径取参数、地图半径和实际足迹外接半径最大值，再为栅格化与采样增加保守余量。窄门、贴墙起点、未知区可能比其他规划器更易被拒绝。报告差异时应包含该工程因素。仅处理平面几何可行性，实际动态障碍由后续重规划与局部控制处理。

超时使用单调墙钟，从接收请求计时，在迭代边界及返回前检查。取锁、地图预处理和一次扩展不可抢占，超时可能略晚返回，超预算路径丢弃。结果依赖地图快照、种子、构建环境及调度，同种子并不保证不同闭环轨迹相同。
