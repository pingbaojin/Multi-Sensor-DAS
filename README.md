"""
多传感器数据采集系统 (MS-DAS)
描述：用于异构传感器同步与记录的统一数据采集程序
支持传感器：
  - 光纤陀螺IMU：高精度角速度与加速度测量
  - 微机电IMU：商用级惯性测量单元
  - 激光雷达：三维点云数据采集
  - 视觉传感器：单目/立体相机图像流时间戳对齐
核心特性：
  - 采用PTP或外部触发器的硬件级同步
  - 原生传感器频率实时数据流（IMU: 100Hz, LiDAR: 10Hz, 相机: 30Hz）
  - 多线程架构实现并行数据采集
  - ROS包格式记录，保持元数据
"""

使用命令
1.进入主目录
```
cd /docker_ws/ubuntu20_04/Multi-Sensor-DAS
```

2.配置项目的 ROS 运行环境
```
source das_ws/scripts/setup.bash
```

3.启动系统
```
roslaunch das_gui das_gui.launch
```