# Smart Pharmacy Navigation System

基于 ROS 的智慧药房比赛小车项目，完成了导航、二维码/视觉联动、任务状态切换以及地图部署等核心功能。

这个仓库整理的是我实际比赛中使用和修改的主程序，重点保留了：

- 导航主控逻辑
- 摄像头识别与启停控制
- TEB 局部规划参数
- 比赛地图
- 启动顺序说明

## Project Overview

系统主要由三部分组成：

1. `nav_pharmacy.py`
   负责任务流程控制、导航点切换、视觉开关控制、TCP 状态通信等。
2. `detect_abc.py`
   负责摄像头图像读取、二维码识别，并通过 ROS 话题把识别结果回传给导航节点。
3. `teb_local_planner.yaml`
   负责局部规划器参数配置，包括速度、加速度、车体尺寸和目标容差等。

## Repository Structure

```text
smart-pharmacy-navigation-system/
├─ docs/
│  └─ ROS机器人启动顺序指南.pdf
├─ maps/
│  ├─ f1_map.pgm
│  └─ f1_map.yaml
├─ scripts/
│  ├─ detect_abc.py
│  ├─ nav_pharmacy.py
│  └─ teb_local_planner.yaml
└─ README.md
```

## Environment

- Ubuntu + ROS
- Python
- `move_base`
- `dynamic_reconfigure`
- OpenCV
- `pyzbar`

从代码内容看，这套程序使用的是 `rospy` / `move_base` 体系，属于 ROS1 项目。

## Key Features

- 比赛任务流程控制与状态切换
- 固定点导航与到点动作触发
- 视觉识别按需启停，减少无效计算
- 二维码识别结果回传导航节点
- TEB 局部规划参数专项调优
- 比赛地图文件整理归档

## Important Configuration Points

第一次复现时，建议先检查下面几个位置：

### 1. 摄像头地址

文件：`scripts/detect_abc.py`

```python
CAMERA_URL = "http://127.0.0.1:8080/stream?topic=/camera/rgb/image_raw"
```

如果你的图像来源不是这个地址，需要改成自己设备上的视频流地址。

### 2. 语音文件路径

文件：`scripts/nav_pharmacy.py`

```python
self.voice_path = "/home/EPRobot/robot_ws/src/pharmacy_pkg/yuyingwenjian/"
```

部署到新机器时，需要改成你本机实际语音文件目录。

### 3. TCP 通信地址

文件：`scripts/nav_pharmacy.py`

```python
self.tcp_ip = "192.168.1.102"
self.tcp_port = 8888
```

如果上位机或裁判系统地址不同，也需要同步修改。

## Map Files

地图文件位于 `maps/`：

- `f1_map.pgm`
- `f1_map.yaml`

其中 `f1_map.yaml` 已经整理为直接引用当前仓库内的 `f1_map.pgm`。

## Startup Notes

启动顺序说明文档位于：

- `docs/ROS机器人启动顺序指南.pdf`

如果需要完整复现实验环境，建议结合这份文档一起查看。

## Notes

- 这个仓库是比赛工程整理版，保留的是核心可展示内容，而不是所有历史备份文件。
- 部分参数和路径来自实机环境，迁移到新平台时需要按自己的设备重新配置。

