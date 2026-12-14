# unistackbot_hardware

三个主站共用 [MasterBase](bus/README.md) 抽象。protocol 负责报文编解码，statemachine 管理设备状态。驱动源码保持零 ROS 依赖，工作区通过 ament 构建六个包。RobotSystem 在 [UniStackBot](https://github.com/UniStackBot/UniStackBot) 中完成 ros2_control 集成。

| 目录 | 包 | 用途 |
|---|---|---|
| bus | unistackbot_bus | 总线抽象与工厂 |
| protocol | unistackbot_protocol | 编解码、协议注册及测试板 |
| statemachine | unistackbot_statemachine | 安全状态机 |
| serial_master | unistackbot_serial | 串口主站 |
| canfd_master | unistackbot_canfd | SocketCAN 主站 |
| udp_board_master | unistackbot_udp_board | UDP 板卡主站 |

## 构建与验证

将本仓和 [unistackbot_common](https://github.com/UniStackBot/unistackbot_common) 并列放在工作区 src 下。工作区根目录执行构建，离线测试直接从本仓运行。非标准布局可将 UNISTACKBOT_COMMON_DIR 指向 common 仓库根目录。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to unistackbot_serial unistackbot_canfd unistackbot_udp_board
cd src/unistackbot_hardware
g++ -std=c++17 -O2 -Iprotocol/include protocol/test/test_board_protocol_v2.cpp protocol/src/board_protocol.cpp -o /tmp/usb_protocol_v2
/tmp/usb_protocol_v2
bash udp_board_master/test/run_test_udp_v2.sh
# 仅在已启用虚拟 vcan0 的隔离环境内运行
bash canfd_master/test/run_canfd_test.sh vcan0 vcan0
```

UDP 测试使用本机回环和 TSan，需要 yaml-cpp、可用的本机端口及 setarch 权限。

## 总线设计

[串口](docs/bus/rs485_master_design.md) · [SocketCAN](docs/bus/socketcan_master_design.md) · [UDP](docs/bus/udp_internal_bus_argument.md) · [时间同步](docs/bus/timesync_design.md) · [EtherCAT 设计预研](docs/bus/ethercat_master_design.md)
