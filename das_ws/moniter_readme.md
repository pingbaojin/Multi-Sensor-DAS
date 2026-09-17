# 终端1 启动Broker
 mosquitto -c /tmp/mosquitto_lan.conf -v

# 终端2 启动消息发布
ip route del 192.168.1.0/24 dev enp4s0
roslaunch multi_robot_monitor monitor.launch     robot_id:=robot01     mode:=remote
 
# html进行显示（其他平台）

# 备注(需要在同一个局域网下)
客户端地址（broker） 192.169.1.128
订阅端地址 192.169.1.129

# /tmp/mosquitto_lan.conf配置文件
listener 1883 0.0.0.0
allow_anonymous true

listener 9001 0.0.0.0
protocol websockets
allow_anonymous true

persistence true



  1. 启动 Broker

  mosquitto -v -c /etc/mosquitto/mosquitto.conf

  如果是 systemd 服务：

  sudo systemctl start mosquitto
  sudo systemctl status mosquitto
  journalctl -u mosquitto -f

  2. 订阅消息

  订阅单个 topic：

  mosquitto_sub -h 127.0.0.1 -p 1883 -t "test/topic" -v

  订阅所有 topic：

  mosquitto_sub -h 127.0.0.1 -p 1883 -t "#" -v

  订阅某一类 topic：

  mosquitto_sub -h 127.0.0.1 -p 1883 -t "sensor/#" -v

  监控 Broker 内部状态：

  mosquitto_sub -h 127.0.0.1 -p 1883 -t '$SYS/#' -v

  3. 发布消息

  发布普通字符串：

  mosquitto_pub -h 127.0.0.1 -p 1883 -t "test/topic" -m "hello mqtt"

  发布 JSON：

  mosquitto_pub -h 127.0.0.1 -p 1883 -t "sensor/data" -m
  '{"temp":25.6,"humidity":60}'

  指定 QoS：

  mosquitto_pub -h 127.0.0.1 -p 1883 -t "test/topic" -m "qos test" -q 1

  保留消息 retained：

  mosquitto_pub -h 127.0.0.1 -p 1883 -t "test/topic" -m "retained msg" -r

  4. 带用户名密码

  订阅：

  mosquitto_sub -h 127.0.0.1 -p 1883 -u username -P password -t "#" -v

  发布：

  mosquitto_pub -h 127.0.0.1 -p 1883 -u username -P password -t "test/topic" -m
  "hello"

  5. 最常用监控组合

  开一个终端启动 broker：

  mosquitto -v

  开第二个终端订阅全部消息：

  mosquitto_sub -h 127.0.0.1 -p 1883 -t "#" -v

  开第三个终端发布测试消息：

  mosquitto_pub -h 127.0.0.1 -p 1883 -t "test/topic" -m "hello mqtt"
