# 总线健康与外设契约

## 总线与节点错误

`MasterBase::busHealth()` 返回总线健康快照，可供多个诊断线程同时读取。节点故障仍由 `NodeSafety` 处理，通过 `NodeSnapshot.state` 和 `NodeSnapshot.feedback.error_raw` 暴露。总线健康数据用于观测，无自动重连或自动处置。

- `severity` 和 `category` 表示当前活跃异常。后续低级别事件不会冲掉较高级别的活跃故障。
- `raw_code`、`error_count` 和 `last_error_ns` 记录最近事件、累计次数和单调时钟时间。原生码保留 CAN 错误掩码或 Linux `errno`；没有原生码时为 0。它可能来自级别低于当前活跃故障的较新事件。计数与事件详情是独立的原子观测，读操作与新事件交错时，详情可能率先反映新事件。
- CAN 链路恢复或 UDP 反馈转为新鲜可刷新对应的活跃故障，历史证据保留至下一次启动。CAN BUSOFF 后的 `stop_latched` 独立于链路状态。恢复发帧后仍需显式清故障和新命令。
- 串口句柄错误（`ENODEV`、`EIO`、`EBADF`）暴露为 `kFatal`。串口无数据是普通空读。UDP 已接收过整板反馈后发生断流，暴露为 `kTimeout`。

## 资源、通信与部署

| 资源 | 对应 ros2_control | 周期数据（PDO） |
|---|---|---|
| `kActuator` | `<joint>` | `publishCommand()` / `takeState()`；执行器配 `NodeSafety` |
| `kSensor` | `<sensor>` | `takeSensors()`；只读命名通道 |
| `kGpio` | `<gpio>` | `publishGpio()` / `takeGpio()`；按声明顺序读写命名通道 |

三类资源的非周期问答事务（SDO）都使用 `readParameter()` / `writeParameter()`。GPIO 当前只预留契约，默认写入无动作，读取返回 false 并保留调用方缓冲。CAN 与串口遇到尚未支持的传感器或 GPIO 协议时在启动期拒绝。

低频外设可配置为独立低频总线实例，高带宽相机、LiDAR 等感知数据应由独立感知进程处理。物理急停使用独立硬件安全回路或 STO。软件读取急停 DI 作镜像、告警和停机请求。抱闸时序由驱动器或底层安全逻辑管理，上电时先使能建力矩再松闸，断电时先抱闸再解除使能。
