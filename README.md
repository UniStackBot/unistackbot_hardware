# unistackbot_hardware

[UniStackBot](https://github.com/UniStackBot/UniStackBot) 以机器人模型和统一控制契约为基础，以纯 C++ 实时控制为核心。本仓负责独立硬件总线与设备协议。详见 [发布记录](CHANGELOG.md)。

**UniStackBot 生态的零 ROS 通用硬件驱动与总线主站仓库**：采用“**协议核心（Protocol） × 安全状态机（StateMachine） × 总线主站（Bus Master）**”三轴正交解耦设计，覆盖电机报文编解码、设备安全状态迁移与实时通信循环。

[纯 CMake 独立构建](scripts/build_standalone.sh) 和 [安装后离线验证](scripts/test_offline.sh) 的命令见下方构建与验证章节。独立调用见[最小 CAN 示例](examples/minimal_can_motor/main.cpp)和[编译说明](examples/README.md)。

本仓库全部 6 个包保持 **100% 零 ROS 运行期源码依赖** 与 **0 编译告警**（`-Wall -Wextra -Wpedantic`）：
- **既可脱离 ROS 独立调用与台架测试**（纯 C++17 硬件程序、板端固件对拍、离线协议与并发压测）；
- **也可直接并入 [UniStackBot](https://github.com/UniStackBot/UniStackBot) 工作区**，由协议中立的 `RobotSystem` 通过 `BusConfigurator` 工厂自动装配进 `ros2_control`，支持 `position` / `velocity` / `effort` / `stiffness` / `damping` 五通道命令与非关节传感器（IMU / 六维力等）观测导出。

```mermaid
flowchart TB
  RS["RobotSystem (位于 UniStackBot 主仓)<br/>ros2_control 硬件适配壳 · 协议中立"]
  BUS["unistackbot_bus<br/>MasterBase / MasterFactory / BusConfigurator"]
  PROTO["unistackbot_protocol<br/>BoardV1/V2 · DM Motor · Unitree IM"]
  SM["unistackbot_statemachine<br/>CiA402 · DM · Unitree · BoardSafety"]
  M1["unistackbot_serial<br/>RS-485 / 串口主站"]
  M2["unistackbot_canfd<br/>SocketCAN / CAN-FD 主站"]
  M3["unistackbot_udp_board<br/>UDP 集中式板卡主站"]

  RS --> BUS
  BUS --> PROTO
  BUS --> SM
  M1 --> BUS
  M2 --> BUS
  M3 --> BUS
```

---

## 一、6 个核心包清单

| 目录 | 包名 | 职责与关键实现 |
|---|---|---|
| [bus/](bus/README.md) | `unistackbot_bus` | `MasterBase` 抽象基类（支持关节与可选 `takeSensors()` 传感器快照）、主站注册工厂 `MasterFactory`、协议无关拓扑装配钩子 `BusConfigurator` |
| `protocol/` | `unistackbot_protocol` | `ProtocolCore` 统一编解码接口与工厂，内置达妙电机（`dm_motor_core`）、宇树电机（`unitree_im_core`）、板卡二进制协议 V1/V2（`board_protocol`）及离线回环假板 `fake_board` |
| `statemachine/` | `unistackbot_statemachine` | 中立设备状态枚举 `NeutralState`（`0=Unknown, 1=Ready, 2=Enabled, 3=QuickStop, 4=Fault`），内置 `CiA402Safety`、`DmSafety`、`UnitreeImSafety`、`BoardSafety`、`BoardChassisSafety` 及工厂 |
| `serial_master/` | `unistackbot_serial` | RS-485 / 串口轮询主站（工厂键 `serial`），含帧同步 `Framer` 与完整离线仿真单测 |
| `canfd_master/` | `unistackbot_canfd` | Linux SocketCAN / CAN-FD 主站（工厂键 `canfd`），支持双总线与 `vcan` 虚拟环回验证 |
| `udp_board_master/` | `unistackbot_udp_board` | 双向 UDP 实时板卡主站（工厂键 `udp`），内聚板卡库存/槽位对账解析器（纯 C++ `yaml-cpp`），支持本机回环与 TSan 并发验证 |

> **扩展新总线 / 新电机协议原则**：只需实现新的 `ProtocolCore`、`NodeSafety` 或 `MasterBase` 子类并注册到对应工厂（及可选 `registerBusConfigurator()`），**无需修改 `RobotSystem` 或任何上层控制核心代码**。

---

## 二、构建与验证

前置依赖：C++17 编译器、`yaml-cpp`；内部仅依赖 [unistackbot_common](https://github.com/UniStackBot/unistackbot_common)。

### 1. 纯 CMake 独立安装（无需 ROS）

需要 CMake 3.16 以上版本、G++ 和 libyaml-cpp-dev。在本仓根目录执行，假设同级目录有 common 仓。

```bash
prefix=$(mktemp -d)
cmake -S ../unistackbot_common/unistackbot_common -B "$prefix/build-common" -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build "$prefix/build-common" -j4
cmake --install "$prefix/build-common"
scripts/build_standalone.sh --common-prefix "$prefix" --prefix "$prefix"
scripts/test_offline.sh "$prefix"
```

串口测试在 250 Hz 双节点配置下每个时隙为 2 ms。共享核过载可能导致累计跳槽超出测试上限。验收前用 `cat /sys/devices/system/cpu/isolated` 核对隔离核；如 CPU 1 已隔离且空闲，可运行 `taskset -c 1 scripts/test_offline.sh "$prefix"`。保持调度策略和跳槽阈值不变，记录后台负载、绑核和测试结果。运行期诊断与测试输出一同记录，编译器诊断使用标准错误流。

已有 common 安装时，可直接调用 [build_standalone.sh](scripts/build_standalone.sh)。两个前缀可以不同，此时 [test_offline.sh](scripts/test_offline.sh) 的两个参数依次为硬件和 common 安装目录。消费方将两者加入 CMAKE_PREFIX_PATH，使用 `find_package(unistackbot_serial CONFIG REQUIRED)` 和 `target_link_libraries(app PRIVATE unistackbot_serial::unistackbot_serial)`。其他包沿用相同命名规则。硬件包通过 CMake 查找，默认不会出现在 `ros2 pkg prefix` 中。请从安装前缀直接启动虚拟板程序，路径为 `lib/unistackbot_udp_board/fake_board_daemon`。

### 2. 并入 ROS 2 Humble 工作区构建（全 6 包零告警）

将 `unistackbot_common` 与本仓并列放在工作区 `src/` 下，在工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to unistackbot_serial unistackbot_canfd unistackbot_udp_board
```

### 3. 脱离 ROS 的离线核心单测与回环验证

在工作区根目录运行（非标准工作区布局可通过 `UNISTACKBOT_COMMON_DIR=/path/to/unistackbot_common` 指定路径）：

```bash
cd src/unistackbot_hardware

# 板卡 V2 协议编解码单测
g++ -std=c++17 -O2 -Iprotocol/include \
  protocol/test/test_board_protocol_v2.cpp protocol/src/board_protocol.cpp \
  -o /tmp/usb_protocol_v2 && /tmp/usb_protocol_v2

# UDP 主站 V1/V2 回环、BoardSafety 与 TSan 并发测试
bash udp_board_master/test/run_test_udp_v2.sh

# SocketCAN / CAN-FD 测试（仅在已创建隔离 vcan0 的环境内运行）
bash canfd_master/test/run_canfd_test.sh vcan0 vcan0
```

> 说明：UDP 测试包含本机回环 RTT 统计与 ThreadSanitizer（TSan）检查，需要本机已安装 `libyaml-cpp-dev` 且具备可用本地端口。

---

## 三、总线与协议设计文档

仓库内自带完整硬件总线设计说明：

- [RS-485 / 串口主站设计](docs/bus/rs485_master_design.md)
- [SocketCAN / CAN-FD 主站设计](docs/bus/socketcan_master_design.md)
- [总线健康与外设契约](docs/bus/bus_health_and_peripherals.md)
- [UDP 内部总线协议与架构论证](docs/bus/udp_internal_bus_argument.md)
- [时钟同步与时间戳设计](docs/bus/timesync_design.md)
- [EtherCAT 主站预研设计](docs/bus/ethercat_master_design.md)（当前工厂键占位预留）

---

## 四、目录结构

```text
unistackbot_hardware/
├── LICENSE
├── README.md
├── scripts/                  # 独立构建和安装后测试
├── docs/bus/                 # 总线架构与协议设计文档
├── bus/                      # MasterBase / 工厂 / BusConfigurator
├── protocol/                 # 协议编解码（DM / Unitree / Board V1&V2 / FakeBoard）
├── statemachine/             # 安全状态机（CiA402 / DM / Unitree / BoardSafety）
├── serial_master/            # 串口 / RS-485 主站
├── canfd_master/             # SocketCAN / CAN-FD 主站
└── udp_board_master/         # UDP 板卡主站与槽位装配器
```

---

## 五、UniStackBot 生态仓库导航

| 仓库 | 定位 |
|---|---|
| [unistackbot_common](https://github.com/UniStackBot/unistackbot_common) | 零 ROS 实时基础组件与 ABI v6 控制算法契约 |
| [unistackbot_interfaces](https://github.com/UniStackBot/unistackbot_interfaces) | ROS 2 消息与服务定义 |
| [unistackbot_hardware](https://github.com/UniStackBot/unistackbot_hardware)（本仓） | 零 ROS 硬件总线、电机协议与安全状态机 |
| [unistackbot_robots](https://github.com/UniStackBot/unistackbot_robots) | 开源多形态机器人 URDF / MuJoCo 模型资产 |
| [UniStackBot](https://github.com/UniStackBot/UniStackBot) | 控制框架主仓（UnifiedController、仿真、统一启动与全栈验收） |
| [unistackbot_algorithms](https://github.com/UniStackBot/unistackbot_algorithms) | 官方通用运动学与参考求解器 |

## 许可证

本仓库代码采用 [Apache-2.0](LICENSE) 许可证。

## 按机型选择硬件预设

`bus/config/robots/<robot>/<profile>.yaml` 将总线、RobotSystem 参数与软限位放在同一文件里，安装到 `share/unistackbot_bus/config/robots/`。默认配置见 [Piper](bus/config/robots/piper/default.yaml)、[xarm7](bus/config/robots/xarm7/default.yaml)、[xarm7_dual](bus/config/robots/xarm7_dual/default.yaml)、[R1 Pro](bus/config/robots/r1_pro/default.yaml) 和 [G1](bus/config/robots/g1/default.yaml)。

五份 `unistackbot.hardware/2` 配置是接线示例。Piper 和 xarm7 各使用一条 CAN，xarm7_dual 两条，R1 Pro 四条，G1 按腿部与上身分两条。xArm 的达妙混型配置仅演示映射，不能直接用于原厂设备。端口、协议、物理地址、增益和调度必须在接入现场前复核。`limits` 对所有后端生效，真实总线装配只用于 real 或独立硬件程序。

### 无 ROS 加载

链接 `unistackbot_bus::unistackbot_bus` 以及实际使用的主站库，包含 [hardware_config.hpp](bus/include/unistackbot_bus/hardware_config.hpp)、[master_factory.hpp](bus/include/unistackbot_bus/master_factory.hpp) 和对应主站头。下面示例面向已确认接线的 CAN 配置，外层函数传入 path 并持有 `std::vector<std::unique_ptr<unistackbot_bus::MasterBase>> masters`。仅在启动阶段注册一次工厂。

```cpp
using namespace unistackbot_bus;
HardwareConfigDocument doc;
std::string error;
if (!loadHardwareConfigFile(path, doc, error)) throw std::runtime_error(error);
if (!unistackbot_canfd::registerToMasterFactory()) throw std::runtime_error("CAN registration failed");
for (const auto & entry : doc.buses) {
    ResolvedBusTopology topology;
    auto configure = findBusConfigurator(entry.raw.bus);
    if (!(configure ? configure : defaultConfigureBus)(entry.raw, topology, error))
        throw std::runtime_error(error);
    auto master = createMaster(entry.raw.bus);
    if (!master || !master->start(topology.config)) throw std::runtime_error(entry.name);
    masters.push_back(std::move(master));
}
```

切换驱动时注册相应工厂和装配器，UDP 使用 configureUdpBoard。实际应用须在异常和退出时停止已启动主站。加载器只构造 RawBusSpec，不启动总线。独立应用需自行执行运动权限、禁动保持和命令限幅，保留装配产生的映射及 disabled_policy。URDF 对账与 ROS 命令门控由主框架完成。

应用可在主站装配前调用 `registerProtocolCore()` 和 `registerNodeSafety()` 扩展协议及状态机。注册集中在单线程启动阶段，内置键与已注册键保持原有绑定。自定义总线装配器可把只读后端数据放入 `MasterConfig::backend_config`，并通过 `feedback_timeout_s` 向上层提供通用反馈超时窗口。直接构造 UDP 配置的 C++ 调用方使用 `UdpBoardConfig`。正常配置加载仍由 `configureUdpBoard()` 生成该对象，hardware/2 文件无需迁移。

加载器读取 hardware/2，支持同版本相对路径继承。`package://` 引用按 COLCON_PREFIX_PATH、CMAKE_PREFIX_PATH 和 AMENT_PREFIX_PATH 查找安装目录。独立安装时把安装根加入 CMAKE_PREFIX_PATH。详见[配置手册](https://github.com/UniStackBot/UniStackBot/blob/unistackbot_22.04/docs/guides/controller_config_guide.md)和[离线测试](bus/test/test_hardware_config.cpp)。
