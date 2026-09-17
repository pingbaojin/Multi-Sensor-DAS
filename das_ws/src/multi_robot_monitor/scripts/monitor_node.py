#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多机器人多传感器远程状态监控节点。"""

from __future__ import print_function

import json
import logging
import os
import re
import subprocess
import threading
import time
from datetime import datetime, timezone

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2

try:
    import psutil
except ImportError:
    psutil = None

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

try:
    import roslib.message
except ImportError:
    roslib = None


def _iso_time(timestamp=None):
    """将 Unix 时间转换为便于日志和 Web 使用的 UTC 时间字符串。"""
    if timestamp is None:
        timestamp = time.time()
    return datetime.fromtimestamp(timestamp, timezone.utc).strftime(
        "%Y-%m-%d %H:%M:%S"
    )


def _json_number(value, digits=3):
    if value is None:
        return None
    return round(float(value), digits)


def _as_bool(value, default=False):
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _format_size(size_bytes):
    if size_bytes is None:
        return "0B"
    size = float(size_bytes)
    for unit in ("B", "KB", "MB", "GB", "TB"):
        if abs(size) < 1024.0 or unit == "TB":
            return "{:.2f}{}".format(size, unit)
        size /= 1024.0
    return "{:.2f}TB".format(size)


class DateFileHandler(logging.Handler):
    """按 UTC 日期将日志写入 ~/monitor_logs/YYYY-MM-DD.log。"""

    def __init__(self, log_dir):
        super(DateFileHandler, self).__init__()
        self.log_dir = os.path.expanduser(log_dir)
        self._day = None
        self._stream = None
        self._lock = threading.Lock()
        os.makedirs(self.log_dir, exist_ok=True)
        with self._lock:
            self._open_for_today()

    def _open_for_today(self):
        day = datetime.now(timezone.utc).strftime("%Y-%m-%d")
        if day == self._day and self._stream is not None:
            return
        if self._stream is not None:
            self._stream.close()
        self._day = day
        path = os.path.join(self.log_dir, "{}.log".format(day))
        self._stream = open(path, "a", encoding="utf-8")

    def emit(self, record):
        try:
            message = self.format(record)
            with self._lock:
                self._open_for_today()
                self._stream.write(message + "\n")
                self._stream.flush()
        except Exception:
            self.handleError(record)

    def close(self):
        with self._lock:
            if self._stream is not None:
                self._stream.close()
                self._stream = None
        super(DateFileHandler, self).close()


def create_logger(log_dir="~/monitor_logs"):
    logger = logging.getLogger("multi_robot_monitor")
    if logger.handlers:
        return logger

    logger.setLevel(logging.INFO)
    formatter = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )

    try:
        file_handler = DateFileHandler(log_dir)
        file_handler.setFormatter(formatter)
        logger.addHandler(file_handler)
    except (OSError, IOError) as exc:
        # 容器中的 HOME 可能是只读目录，回退到 /tmp，避免监控节点启动失败。
        fallback_handler = DateFileHandler("/tmp/monitor_logs")
        fallback_handler.setFormatter(formatter)
        logger.addHandler(fallback_handler)
        logger.warning("日志目录不可写，使用 /tmp/monitor_logs: %s", exc)

    console_handler = logging.StreamHandler()
    console_handler.setFormatter(formatter)
    logger.addHandler(console_handler)
    return logger


def _extract_stamp(message):
    """从标准消息或常见自定义消息字段中提取 ROS 时间戳。"""
    candidates = []
    header = getattr(message, "header", None)
    if header is not None:
        candidates.append(getattr(header, "stamp", None))
    candidates.extend(
        [
            getattr(message, "stamp", None),
            getattr(message, "timestamp", None),
        ]
    )

    for candidate in candidates:
        if candidate is None:
            continue
        try:
            if hasattr(candidate, "to_sec"):
                value = candidate.to_sec()
            else:
                value = float(candidate)
            if value > 0:
                return candidate
        except (TypeError, ValueError, AttributeError):
            continue
    return None


class SensorState(object):
    """维护单个传感器的频率、延迟和最近更新时间。"""

    def __init__(self, name, topic, expected_frequency, timeout):
        self.name = name
        self.topic = topic
        self.expected_frequency = float(expected_frequency)
        self.timeout = float(timeout)
        self._lock = threading.Lock()
        self._window_start = time.monotonic()
        self._window_count = 0
        self.last_receive_time = None
        self.last_delay_ms = None
        self.last_header_time = None
        self.last_status = None
        self.last_snapshot = {}

    def callback(self, message):
        try:
            receive_wall = time.time()
            now_ros = rospy.Time.now()
            stamp = _extract_stamp(message)
            delay_ms = None
            if stamp is not None and now_ros.to_sec() > 0:
                if hasattr(stamp, "to_sec"):
                    stamp_seconds = stamp.to_sec()
                else:
                    stamp_seconds = float(stamp)
                delay_ms = max(
                    0.0, (now_ros.to_sec() - stamp_seconds) * 1000.0
                )

            with self._lock:
                self._window_count += 1
                self.last_receive_time = receive_wall
                self.last_delay_ms = delay_ms
                self.last_header_time = stamp.to_sec() if stamp is not None else None
        except Exception:
            # 回调异常不能影响 rospy 主线程和其他传感器。
            pass

    def snapshot(self, now_monotonic):
        with self._lock:
            elapsed = max(now_monotonic - self._window_start, 1e-6)
            frequency = self._window_count / elapsed
            self._window_start = now_monotonic
            self._window_count = 0
            last_receive_time = self.last_receive_time
            last_delay_ms = self.last_delay_ms

        age = None
        if last_receive_time is not None:
            age = max(0.0, time.time() - last_receive_time)

        if last_receive_time is None or age > self.timeout:
            status = "ERROR"
        elif self.expected_frequency <= 0:
            status = "WARNING"
        elif frequency >= 0.8 * self.expected_frequency:
            status = "OK"
        else:
            # 低于期望频率但还未超时，标记为 WARNING，避免短时抖动直接触发 ERROR。
            status = "WARNING"

        result = {
            "sensor_name": self.name,
            "topic": self.topic,
            "frequency": frequency,
            "expected_frequency": self.expected_frequency,
            "delay_ms": last_delay_ms,
            "age_s": age,
            "last_update_time": _iso_time(last_receive_time)
            if last_receive_time is not None
            else None,
            "status": status,
        }
        self.last_snapshot = result
        return result


class ResourceMonitor(object):
    """读取 CPU、内存和磁盘使用率。"""

    def __init__(self, disk_path="/"):
        self.disk_path = disk_path
        self._last_snapshot = {
            "cpu": None,
            "memory": None,
            "disk": None,
            "status": "ERROR",
        }
        if psutil is not None:
            try:
                psutil.cpu_percent(interval=None)
            except Exception:
                pass

    def snapshot(self):
        if psutil is None:
            return dict(self._last_snapshot)
        try:
            cpu = psutil.cpu_percent(interval=None)
            memory = psutil.virtual_memory().percent
            disk = psutil.disk_usage(self.disk_path).percent
            self._last_snapshot = {
                "cpu": float(cpu),
                "memory": float(memory),
                "disk": float(disk),
                "status": "OK",
            }
        except Exception as exc:
            self._last_snapshot = {
                "cpu": None,
                "memory": None,
                "disk": None,
                "status": "ERROR",
                "error": str(exc),
            }
        return dict(self._last_snapshot)


class RosbagMonitor(object):
    """检测 rosbag record 进程，并统计 bag 文件大小和增长速度。"""

    def __init__(self):
        self._last_size = 0
        self._last_time = time.monotonic()

    @staticmethod
    def _is_record_process(cmdline):
        command = " ".join(cmdline).lower()
        return "rosbag" in command and "record" in command

    @staticmethod
    def _paths_from_command(cmdline, cwd):
        paths = []
        output_options = ("-O", "--output-name", "--output", "-o")
        for index, argument in enumerate(cmdline):
            if argument in output_options and index + 1 < len(cmdline):
                value = os.path.expanduser(cmdline[index + 1])
                if not os.path.isabs(value):
                    value = os.path.join(cwd or os.getcwd(), value)
                paths.append(value)
            elif argument.startswith("--output-name="):
                paths.append(
                    os.path.expanduser(argument.split("=", 1)[1])
                )
        return paths

    @staticmethod
    def _file_candidates(path):
        candidates = [path]
        if not path.endswith(".active"):
            candidates.append(path + ".active")
        return candidates

    def snapshot(self):
        result = {
            "recording": False,
            "bag_path": None,
            "size_bytes": 0,
            "size": "0B",
            "growth_rate_bytes_per_sec": 0.0,
        }
        if psutil is None:
            result["status"] = "ERROR"
            result["error"] = "psutil unavailable"
            return result

        paths = []
        try:
            for process in psutil.process_iter(
                ["pid", "cmdline", "cwd", "open_files"]
            ):
                try:
                    cmdline = process.info.get("cmdline") or []
                    if not self._is_record_process(cmdline):
                        continue
                    result["recording"] = True
                    cwd = process.info.get("cwd")
                    paths.extend(self._paths_from_command(cmdline, cwd))
                    for opened in process.info.get("open_files") or []:
                        if opened.path.endswith((".bag", ".bag.active")):
                            paths.append(opened.path)
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
        except Exception as exc:
            result["status"] = "ERROR"
            result["error"] = str(exc)
            return result

        unique_paths = []
        for path in paths:
            for candidate in self._file_candidates(path):
                if candidate not in unique_paths and os.path.isfile(candidate):
                    unique_paths.append(candidate)

        total_size = 0
        for path in unique_paths:
            try:
                total_size += os.path.getsize(path)
            except OSError:
                continue

        now = time.monotonic()
        elapsed = max(now - self._last_time, 1e-6)
        growth_rate = max(0.0, (total_size - self._last_size) / elapsed)
        self._last_size = total_size
        self._last_time = now

        result.update(
            {
                "bag_path": unique_paths[0] if unique_paths else None,
                "size_bytes": total_size,
                "size": _format_size(total_size),
                "growth_rate_bytes_per_sec": growth_rate,
                "status": "OK",
            }
        )
        return result


class MqttPublisher(object):
    """封装 MQTT 连接、发布和上传成功率统计。"""

    def __init__(self, config, robot_id, logger):
        self.logger = logger
        self.robot_id = robot_id
        self.host = str(config.get("host") or "")
        self.port = int(config.get("port", 1883))
        self.topic_template = str(
            config.get("topic") or "robot/status/{robot_id}"
        )
        self.username = str(config.get("username") or "")
        self.password = str(config.get("password") or "")
        self.qos = int(config.get("qos", 0))
        self.keepalive = int(config.get("keepalive", 30))
        self.connected = False
        self._client = None
        self._lock = threading.Lock()
        self._upload_success = 0
        self._upload_failed = 0
        self._last_disconnect_state = False

        if mqtt is None:
            self.logger.error("paho-mqtt 未安装，MQTT 远程上传不可用")
            return
        if not self.host:
            self.logger.error("MQTT host 为空，MQTT 远程上传不可用")
            return

        try:
            self._client = self._create_client()
            self._client.on_connect = self._on_connect
            self._client.on_disconnect = self._on_disconnect
            self._client.on_publish = self._on_publish
            if self.username:
                self._client.username_pw_set(self.username, self.password)
            self._client.connect(self.host, self.port, self.keepalive)
            self._client.loop_start()
        except Exception as exc:
            self._client = None
            self.logger.error("MQTT 连接失败: %s", exc)

    def _create_client(self):
        # paho-mqtt 1.x 和 2.x 的构造函数签名不同。
        try:
            callback_api = mqtt.CallbackAPIVersion.VERSION1
            return mqtt.Client(
                callback_api_version=callback_api,
                client_id="monitor_{}".format(self.robot_id),
            )
        except (AttributeError, TypeError):
            return mqtt.Client(client_id="monitor_{}".format(self.robot_id))

    def _on_connect(self, client, userdata, flags, rc, properties=None):
        connected = False
        try:
            connected = int(rc) == 0
        except (TypeError, ValueError):
            connected = str(rc).lower() in ("0", "success")
        with self._lock:
            self.connected = connected
        if connected:
            self.logger.info("MQTT 已连接: %s:%s", self.host, self.port)
        else:
            self.logger.error("MQTT 连接返回错误码: %s", rc)

    def _on_disconnect(self, client, userdata, rc=None, properties=None):
        with self._lock:
            was_connected = self.connected
            self.connected = False
        if was_connected or not self._last_disconnect_state:
            self.logger.error("mqtt disconnect，返回码: %s", rc)
        self._last_disconnect_state = True

    def _on_publish(self, client, userdata, mid, *args):
        with self._lock:
            self._upload_success += 1

    def publish(self, payload):
        if self._client is None:
            return False
        topic = self.topic_template.format(robot_id=self.robot_id)
        try:
            result = self._client.publish(
                topic, payload=json.dumps(payload, ensure_ascii=False), qos=self.qos
            )
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                return True
            with self._lock:
                self._upload_failed += 1
            self.logger.error("MQTT 发布失败，返回码: %s", result.rc)
        except Exception as exc:
            with self._lock:
                self._upload_failed += 1
            self.logger.error("MQTT 发布异常: %s", exc)
        return False

    def snapshot(self):
        with self._lock:
            success = self._upload_success
            failed = self._upload_failed
            connected = self.connected
        total = success + failed
        upload_rate = (100.0 * success / total) if total else 0.0
        return {
            "mqtt_connected": connected,
            "upload_success_rate": upload_rate,
            "upload_success": success,
            "upload_failed": failed,
        }

    def close(self):
        if self._client is None:
            return
        try:
            self._client.loop_stop()
            self._client.disconnect()
        except Exception:
            pass


class MonitorNode(object):
    """监控节点主逻辑。"""

    SENSOR_DEFINITIONS = (
        ("fog_imu", "fog_imu_topic", Imu),
        ("mems_imu", "mems_imu_topic", Imu),
        ("lidar", "lidar_topic", PointCloud2),
        ("camera", "camera_topic", Image),
        ("gnss", "gnss_topic", NavSatFix),
        ("uwb", "uwb_topic", None),
    )

    def __init__(self):
        log_dir = str(self._get_param("log_dir", "~/monitor_logs") or "~/monitor_logs")
        self.logger = create_logger(log_dir)
        self.robot_id = str(self._get_param("robot_id", "robot01")).strip("/")
        if not self.robot_id:
            self.robot_id = "robot01"
        self.mode = str(self._get_param("mode", "remote")).lower()
        if self.mode not in ("local", "remote"):
            self.logger.warning("未知 mode=%s，使用 local", self.mode)
            self.mode = "local"

        self.monitor_rate = float(self._get_param("monitor_rate", 1.0))
        self.monitor_rate = max(self.monitor_rate, 0.1)
        self.disk_warning_percent = float(
            self._get_param("disk_warning_percent", 85.0)
        )
        self.disk_path = str(self._get_param("disk_path", "/"))
        self.ping_interval = float(self._get_param("ping_interval", 10.0))
        self.rosbag_interval = float(
            self._get_param("rosbag_check_interval", 2.0)
        )

        expected = self._get_param("expected_frequency", {}) or {}
        timeout = self._get_param("timeout", {}) or {}
        self.sensor_states = {}
        self.subscribers = []
        for name, topic_param, _ in self.SENSOR_DEFINITIONS:
            topic = str(self._get_param(topic_param, "") or "")
            expected_value = float(expected.get(name, 1.0))
            timeout_value = float(timeout.get(name, 5.0))
            self.sensor_states[name] = SensorState(
                name, topic, expected_value, timeout_value
            )

        self.resource_monitor = ResourceMonitor(self.disk_path)
        self.rosbag_monitor = RosbagMonitor()
        self._last_rosbag_snapshot = {
            "recording": False,
            "bag_path": None,
            "size_bytes": 0,
            "size": "0B",
            "growth_rate_bytes_per_sec": 0.0,
        }
        self._last_rosbag_check = 0.0
        self._last_ping_check = 0.0
        self._ping_delay_ms = None
        self._last_sensor_status = {}
        self._disk_warning_active = False

        mqtt_dict = self._get_param("mqtt", {}) or {}
        if not isinstance(mqtt_dict, dict):
            mqtt_dict = {}
        mqtt_config = {
            "host": mqtt_dict.get(
                "host", self._get_param("mqtt_host", "127.0.0.1")
            ),
            "port": mqtt_dict.get(
                "port", self._get_param("mqtt_port", 1883)
            ),
            "topic": mqtt_dict.get(
                "topic",
                self._get_param(
                    "mqtt_topic", "robot/status/{robot_id}"
                ),
            ),
            "username": mqtt_dict.get("username", self._get_param("mqtt_username", "")),
            "password": mqtt_dict.get("password", self._get_param("mqtt_password", "")),
            "qos": mqtt_dict.get("qos", self._get_param("mqtt_qos", 0)),
            "keepalive": mqtt_dict.get(
                "keepalive", self._get_param("mqtt_keepalive", 30)
            ),
        }
        self.mqtt_publisher = (
            MqttPublisher(mqtt_config, self.robot_id, self.logger)
            if self.mode == "remote"
            else None
        )

        topic_name = "/{}/system_status".format(self.robot_id)
        self.status_publisher = rospy.Publisher(
            topic_name, DiagnosticArray, queue_size=10
        )
        self._setup_subscribers()
        self.logger.info(
            "monitor_node 启动，robot_id=%s mode=%s status_topic=%s",
            self.robot_id,
            self.mode,
            topic_name,
        )

    @staticmethod
    def _get_param(name, default):
        private_name = "~{}".format(name)
        global_name = "/{}".format(name)
        if rospy.has_param(private_name):
            return rospy.get_param(private_name)
        if rospy.has_param(global_name):
            return rospy.get_param(global_name)
        if rospy.has_param(name):
            return rospy.get_param(name)
        return default

    def _resolve_uwb_class(self, topic):
        configured = str(self._get_param("uwb_msg_type", "") or "").strip()
        if configured and configured != "rospy.AnyMsg" and roslib is not None:
            try:
                message_class = roslib.message.get_message_class(configured)
                if message_class is not None:
                    return message_class
                self.logger.warning("无法加载 uwb_msg_type=%s，使用 AnyMsg", configured)
            except Exception as exc:
                self.logger.warning("加载 UWB 自定义消息失败: %s", exc)

        # 尝试从 ROS master 查询 UWB topic 的实际消息类型。
        if roslib is not None:
            try:
                for published_topic, topic_type in rospy.get_published_topics():
                    if published_topic == topic:
                        message_class = roslib.message.get_message_class(topic_type)
                        if message_class is not None:
                            return message_class
            except Exception:
                pass
        return rospy.AnyMsg

    def _setup_subscribers(self):
        for name, topic_param, known_class in self.SENSOR_DEFINITIONS:
            state = self.sensor_states[name]
            if not state.topic:
                self.logger.warning("%s topic 为空，跳过订阅", name)
                continue
            message_class = known_class
            if name == "uwb":
                message_class = self._resolve_uwb_class(state.topic)
            try:
                subscriber = rospy.Subscriber(
                    state.topic,
                    message_class,
                    state.callback,
                    queue_size=100,
                )
                self.subscribers.append(subscriber)
                self.logger.info(
                    "订阅 %s: %s (%s)",
                    name,
                    state.topic,
                    getattr(message_class, "__name__", str(message_class)),
                )
            except Exception as exc:
                self.logger.error("订阅 %s 失败: %s", name, exc)

    def _measure_ping(self, host):
        if not host:
            return None
        start = time.monotonic()
        try:
            completed = subprocess.run(
                ["ping", "-c", "1", "-W", "1", host],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
                timeout=2.0,
                check=False,
            )
            if completed.returncode != 0:
                return None
            match = re.search(r"time[=<]([0-9.]+)\s*ms", completed.stdout)
            if match:
                return float(match.group(1))
            return (time.monotonic() - start) * 1000.0
        except (OSError, subprocess.SubprocessError, ValueError):
            return None

    def _sensor_snapshots(self):
        snapshots = {}
        for name, state in self.sensor_states.items():
            snapshot = state.snapshot(time.monotonic())
            snapshots[name] = snapshot
            previous = self._last_sensor_status.get(name)
            current = snapshot["status"]
            if previous != current:
                if current == "ERROR":
                    self.logger.error(
                        "sensor timeout: %s topic=%s", name, state.topic
                    )
                elif current == "WARNING":
                    self.logger.warning(
                        "frequency abnormal: %s freq=%.3f expected=%.3f",
                        name,
                        snapshot["frequency"],
                        snapshot["expected_frequency"],
                    )
                elif previous is not None:
                    self.logger.info("sensor recovered: %s", name)
            self._last_sensor_status[name] = current
        return snapshots

    def _system_snapshot(self):
        snapshot = self.resource_monitor.snapshot()
        disk = snapshot.get("disk")
        disk_warning = disk is not None and disk >= self.disk_warning_percent
        if disk_warning and not self._disk_warning_active:
            self.logger.warning(
                "disk warning: path=%s usage=%.1f%%",
                self.disk_path,
                disk,
            )
        self._disk_warning_active = disk_warning
        return snapshot

    def _rosbag_snapshot(self, now):
        if now - self._last_rosbag_check >= self.rosbag_interval:
            self._last_rosbag_snapshot = self.rosbag_monitor.snapshot()
            self._last_rosbag_check = now
        return dict(self._last_rosbag_snapshot)

    def _network_snapshot(self, now):
        mqtt_snapshot = (
            self.mqtt_publisher.snapshot()
            if self.mqtt_publisher is not None
            else {
                "mqtt_connected": False,
                "upload_success_rate": 0.0,
                "upload_success": 0,
                "upload_failed": 0,
            }
        )
        if (
            self.mqtt_publisher is not None
            and now - self._last_ping_check >= self.ping_interval
        ):
            self._ping_delay_ms = self._measure_ping(self.mqtt_publisher.host)
            self._last_ping_check = now
        mqtt_snapshot["ping_delay_ms"] = self._ping_delay_ms
        return mqtt_snapshot

    @staticmethod
    def _key_values(values):
        return [
            KeyValue(key=str(key), value="N/A" if value is None else str(value))
            for key, value in values.items()
        ]

    def _diagnostics(self, sensors, system, rosbag, network):
        message = DiagnosticArray()
        message.header.stamp = rospy.Time.now()

        for name, snapshot in sensors.items():
            diagnostic = DiagnosticStatus()
            diagnostic.level = {
                "OK": DiagnosticStatus.OK,
                "WARNING": DiagnosticStatus.WARN,
                "ERROR": DiagnosticStatus.ERROR,
            }.get(snapshot["status"], DiagnosticStatus.ERROR)
            diagnostic.name = "{} sensor".format(name)
            diagnostic.message = snapshot["status"]
            diagnostic.hardware_id = self.robot_id
            diagnostic.values = self._key_values(
                {
                    "robot_id": self.robot_id,
                    "sensor_name": name,
                    "frequency": _json_number(snapshot["frequency"]),
                    "expected_frequency": _json_number(
                        snapshot["expected_frequency"]
                    ),
                    "delay_ms": _json_number(snapshot["delay_ms"]),
                    "status": snapshot["status"],
                    "last_update_time": snapshot["last_update_time"],
                    "topic": snapshot["topic"],
                    "age_s": _json_number(snapshot["age_s"]),
                }
            )
            message.status.append(diagnostic)

        system_status = DiagnosticStatus()
        system_status.level = (
            DiagnosticStatus.OK
            if system.get("status") == "OK"
            else DiagnosticStatus.ERROR
        )
        system_status.name = "system resources"
        system_status.message = system.get("status", "ERROR")
        system_status.hardware_id = self.robot_id
        system_status.values = self._key_values(
            {
                "robot_id": self.robot_id,
                "cpu": _json_number(system.get("cpu"), 1),
                "memory": _json_number(system.get("memory"), 1),
                "disk": _json_number(system.get("disk"), 1),
            }
        )
        message.status.append(system_status)

        bag_status = DiagnosticStatus()
        bag_status.level = DiagnosticStatus.OK
        bag_status.name = "rosbag"
        bag_status.message = (
            "recording" if rosbag.get("recording") else "not_recording"
        )
        bag_status.hardware_id = self.robot_id
        bag_status.values = self._key_values(
            {
                "robot_id": self.robot_id,
                "recording": rosbag.get("recording"),
                "bag_path": rosbag.get("bag_path"),
                "size": rosbag.get("size"),
                "size_bytes": rosbag.get("size_bytes"),
                "growth_rate_bytes_per_sec": _json_number(
                    rosbag.get("growth_rate_bytes_per_sec")
                ),
            }
        )
        message.status.append(bag_status)

        network_status = DiagnosticStatus()
        network_ok = (
            self.mode == "local"
            or network.get("mqtt_connected", False)
        )
        network_status.level = (
            DiagnosticStatus.OK if network_ok else DiagnosticStatus.ERROR
        )
        network_status.name = "network"
        network_status.message = (
            "connected" if network_ok else "mqtt_disconnected"
        )
        network_status.hardware_id = self.robot_id
        network_status.values = self._key_values(
            {
                "robot_id": self.robot_id,
                "mqtt_connected": network.get("mqtt_connected"),
                "ping_delay_ms": _json_number(network.get("ping_delay_ms")),
                "upload_success_rate": _json_number(
                    network.get("upload_success_rate"), 1
                ),
            }
        )
        message.status.append(network_status)
        return message

    def _payload(self, sensors, system, rosbag, network):
        return {
            "robot_id": self.robot_id,
            "time": _iso_time(),
            "sensors": {
                name: {
                    "freq": _json_number(snapshot["frequency"]),
                    "delay": _json_number(snapshot["delay_ms"]),
                    "status": snapshot["status"],
                    "last_update_time": snapshot["last_update_time"],
                    "topic": snapshot["topic"],
                }
                for name, snapshot in sensors.items()
            },
            "system": {
                "cpu": _json_number(system.get("cpu"), 1),
                "memory": _json_number(system.get("memory"), 1),
                "disk": _json_number(system.get("disk"), 1),
            },
            "rosbag": {
                "recording": bool(rosbag.get("recording")),
                "bag_path": rosbag.get("bag_path"),
                "size": rosbag.get("size"),
                "size_bytes": rosbag.get("size_bytes"),
                "growth_rate_bytes_per_sec": _json_number(
                    rosbag.get("growth_rate_bytes_per_sec")
                ),
            },
            "network": {
                "mqtt_connected": bool(network.get("mqtt_connected")),
                "ping_delay_ms": _json_number(network.get("ping_delay_ms")),
                "upload_success_rate": _json_number(
                    network.get("upload_success_rate"), 1
                ),
            },
        }

    def run(self):
        rate = rospy.Rate(self.monitor_rate)
        while not rospy.is_shutdown():
            try:
                now = time.monotonic()
                sensors = self._sensor_snapshots()
                system = self._system_snapshot()
                rosbag = self._rosbag_snapshot(now)
                network = self._network_snapshot(now)
                self.status_publisher.publish(
                    self._diagnostics(sensors, system, rosbag, network)
                )
                if self.mode == "remote" and self.mqtt_publisher is not None:
                    self.mqtt_publisher.publish(
                        self._payload(sensors, system, rosbag, network)
                    )
            except rospy.ROSInterruptException:
                break
            except Exception:
                # 单次采集或发布失败只影响当前周期，节点继续服务后续周期。
                self.logger.exception("monitor_node 当前周期异常")
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

        if self.mqtt_publisher is not None:
            self.mqtt_publisher.close()


def main():
    rospy.init_node("monitor_node", anonymous=False)
    MonitorNode().run()


if __name__ == "__main__":
    main()
