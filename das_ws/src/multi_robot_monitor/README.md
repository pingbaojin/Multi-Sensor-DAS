# multi_robot_monitor

`multi_robot_monitor` 是一个独立的 ROS Noetic Python3 节点，用于在不修改已有传感器驱动和数据采集逻辑的前提下，监控无人车的传感器、系统资源、rosbag 和网络状态。

## 功能

- 监控 FOG IMU、MEMS IMU、LiDAR、Camera、GNSS、UWB topic。
- 统计消息频率、消息延迟、最近更新时间。
- 根据期望频率和超时阈值生成 `OK`、`WARNING`、`ERROR` 状态。
- 发布 `diagnostic_msgs/DiagnosticArray`。
- 读取 CPU、内存、磁盘使用率。
- 检测 `rosbag record` 进程、bag 路径、文件大小和增长速度。
- 在 remote 模式下通过 MQTT 上传 JSON。
- 将异常写入 `~/monitor_logs/YYYY-MM-DD.log`。

## 安装依赖

ROS 依赖应已安装在 Noetic 环境中；Python 依赖执行：

```bash
pip3 install paho-mqtt psutil
```

如果只使用 local 模式，`paho-mqtt` 可以不安装；`psutil` 缺失时资源和 rosbag 检测会报告错误，但节点仍会继续发布诊断。

## 编译

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

在当前工程中，对应目录为：

```bash
cd /docker_ws/ubuntu20_04/Multi-Sensor-DAS/das_ws
catkin_make
source devel/setup.bash
```

## 运行

remote 模式：

```bash
roslaunch multi_robot_monitor monitor.launch robot_id:=robot01 mode:=remote
```

local 模式只发布 ROS 诊断，不连接 MQTT：

```bash
roslaunch multi_robot_monitor monitor.launch robot_id:=robot01 mode:=local
```

发布的诊断 topic：

```text
/<robot_id>/system_status
```

例如：

```bash
rostopic echo /robot01/system_status
```

## 配置方法

默认配置位于 `config/monitor.yaml`。每台机器人可以复制一份配置，修改 topic、频率、超时和 MQTT 参数，然后通过 launch 参数传入：

```bash
roslaunch multi_robot_monitor monitor.launch \
  robot_id:=robot02 \
  config:=/path/to/robot02_monitor.yaml
```

topic 使用以下字段配置：

```yaml
fog_imu_topic: /FOGimuRad
mems_imu_topic: /MEMSimuRad
lidar_topic: /lidar/points
camera_topic: /camera/image_raw
gnss_topic: /gps/fix
uwb_topic: /uwb/range
```

UWB 默认使用 ROS master 查询到的消息类型，找不到类型时回退到 `rospy.AnyMsg`。如果自定义 UWB 消息包含时间戳并且需要精确延迟，可以填写：

```yaml
uwb_msg_type: my_uwb_msgs/Range
```

期望频率和超时单位分别是 Hz 和秒：

```yaml
expected_frequency:
  fog_imu: 100
  mems_imu: 100
timeout:
  fog_imu: 1
  mems_imu: 1
```

MQTT 配置：

```yaml
mqtt:
  host: 192.168.1.100
  port: 1883
  topic: robot/status/{robot_id}
```

也支持使用全局参数名 `mqtt_host`、`mqtt_port`、`mqtt_topic`，便于由 Docker 或 launch 覆盖。

## 多机器人部署

每个机器人使用自己的 ROS Master、容器和 `robot_id`，并使用不同的 topic 配置：

```bash
roslaunch multi_robot_monitor monitor.launch robot_id:=robot01 config:=/config/robot01.yaml
roslaunch multi_robot_monitor monitor.launch robot_id:=robot02 config:=/config/robot02.yaml
roslaunch multi_robot_monitor monitor.launch robot_id:=robot03 config:=/config/robot03.yaml
```

每个容器只需要能够访问 MQTT 中心服务器。ROS 诊断 topic 保持在本机器人独立的 ROS Master 内，不要求多个 ROS Master 互联。

## MQTT 数据格式

默认发布到 `robot/status/<robot_id>`，例如 `robot/status/robot01`：

```json
{
  "robot_id": "robot01",
  "time": "2026-09-15 10:00:00",
  "sensors": {
    "fog_imu": {
      "freq": 100.0,
      "delay": 2.5,
      "status": "OK",
      "last_update_time": "2026-09-15 10:00:00",
      "topic": "/FOGimuRad"
    },
    "mems_imu": {
      "freq": 100.0,
      "delay": 2.5,
      "status": "OK",
      "last_update_time": "2026-09-15 10:00:00",
      "topic": "/MEMSimuRad"
    }
  },
  "system": {
    "cpu": 35.0,
    "memory": 40.0,
    "disk": 70.0
  },
  "rosbag": {
    "recording": true,
    "bag_path": "/data/bag/robot01_2026-09-15.bag.active",
    "size": "20.00GB",
    "size_bytes": 21474836480,
    "growth_rate_bytes_per_sec": 1048576.0
  },
  "network": {
    "mqtt_connected": true,
    "ping_delay_ms": 20.0,
    "upload_success_rate": 100.0
  }
}
```

## 状态规则

- `OK`：最近没有超时，且频率不低于期望频率的 80%。
- `WARNING`：最近仍有数据，但频率低于期望频率的 80%。
- `ERROR`：超过对应 `timeout` 没有收到消息。

传感器的每个 `DiagnosticStatus` 都包含 `robot_id`、`sensor_name`、`frequency`、`delay_ms`、`status` 和 `last_update_time` 字段，字段通过 `KeyValue` 保存。

## 测试方法

先启动节点：

```bash
roslaunch multi_robot_monitor monitor.launch robot_id:=robot01 mode:=local
```

检查节点和诊断：

```bash
rosnode list | grep monitor
rostopic echo /robot01/system_status
```

发布测试 IMU：

```bash
rostopic pub -r 100 /FOGimuRad sensor_msgs/Imu '{}'
rostopic pub -r 100 /MEMSimuRad sensor_msgs/Imu '{}'
```

停止发布超过对应 `timeout.fog_imu` 或 `timeout.mems_imu` 后，应看到对应 IMU 状态变为 `ERROR`，并在 `~/monitor_logs/YYYY-MM-DD.log` 中记录 `sensor timeout`。将 topic 改为不存在的 topic 可以验证超时和日志逻辑。

remote 模式下，可以使用 MQTT 客户端检查：

```bash
mosquitto_sub -h <mqtt_host> -t 'robot/status/robot01' -v
```

## 后续 Grafana / Web 扩展

MQTT 中心服务可以增加一个消费者，将每条 JSON 写入 InfluxDB 或时序数据库：

1. 以 `robot_id`、`sensor_name` 作为标签。
2. 以 `freq`、`delay`、资源百分比、`ping_delay_ms` 作为数值字段。
3. 以 `time` 作为时间戳。
4. Grafana 使用 `robot_id`、传感器名称和状态字段制作多机器人筛选、频率曲线、延迟曲线和离线告警。
5. Web Dashboard 可以直接订阅 MQTT WebSocket，或读取后端缓存的最新状态；节点本身不需要增加 UI 逻辑。
