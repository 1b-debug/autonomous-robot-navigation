# 版本记录

## v1.0.0 · 室内差速机器人自主导航

首次发布，开发基线为 `d38bc03`。提供 Waffle 和 Rover-01 的仿真入口、三张地图、三类建图系统、规划插件、退化与失联试验、中文报告和配对数据。

### 复核方法

按[运行手册](docs/reproduce.md)配置 Python 3.12 与 NumPy 1.26.4，从仓库根目录执行。

```bash
python -B -m unittest test_policy test_comparison
python -B replay_maps.py
python -B replay_navigation.py
python -B build_tables.py --check
python -B check_links.py
```

正式导航通过 35/58，动态留出中 16/18 记录接触。启动修复、建图补测和多点巡航探索均单独报告。多点更新步长方案通过 3/3，定位输出低于 10 Hz。视频使用原始客户端时间，详见[计时说明](media/README.md)。本版仅用于仿真研究。

### 附件

按仓库中的原始字节计算，文本使用 LF 换行。

| 文件 | SHA-256 |
|---|---|
| [docs/report.md](docs/report.md) | `f4bb677499b362f09f2ecc3646256848d05f1161dca3e0ab33db1f6cfad31e84` |
| [docs/paper.md](docs/paper.md) | `92f5ef4406f47378bb8f353aba7ac6bb2c931cad6139f94130d7c3a1665af0a3` |
| [media/demo.mp4](media/demo.mp4) | `f9541b2ebf1f6bb2b876ec4ae3180fb958b7ab93555b5a2aa618efd47cc013af` |
