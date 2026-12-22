# 使用范围与来源

本项目公开展示室内差速机器人仿真、实验记录和研究稿。除已有明确许可的部分外，仓库未额外授予通用再分发或商业使用许可。历史版本中已有明确许可声明的文件保留其原有声明。本文不改变第三方材料的授权条件。

|内容|来源和边界|
|---|---|
|机器人、场景与图表|Rover-01、室内几何、轨迹图与视频由本项目的模型和仿真记录生成。画面中的行人以圆柱体近似。|
|标准平台|运行时调用 [Nav2 的示例启动包](https://github.com/ros-navigation/navigation2) 和所安装的 TurtleBot3 仿真资源，仓库不包含其网格和发行包。|
|导航与建图|运行环境提供 [ROS 2](https://github.com/ros2/ros2)、[Gazebo](https://github.com/gazebosim/gz-sim)、[ros_gz](https://github.com/gazebosim/ros_gz)、[Nav2](https://github.com/ros-navigation/navigation2)、[SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)、[RTAB-Map](https://github.com/introlab/rtabmap) 及其依赖。程序在本机读取已安装的参数和接口。各自的源代码、模型和二进制文件按各上游项目的条款使用。|
|规划插件|[indoor_planners](planners/package.xml) 按包内已有的 Apache-2.0 声明单独标记，参见[许可原文](planners/LICENSE)。包版本 0.1.0 独立于整仓的实验发布版本。|
|文献与复现|[对照矩阵](docs/literature/matrix.md) 和[替代验证](docs/replication.md)列出论文、原文链接与实现差异。仅提供题录和分析，未打包论文全文、第三方数据集或其他项目的模型权重。|

本仓数据来自软件仿真。研究稿未发表，演示和评测不提供实体机器人安全保证。
