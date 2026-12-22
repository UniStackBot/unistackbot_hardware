# 变更记录

## v0.0.2

CAN-FD / Serial 发布有效位和单调时间戳并修正串口 TCSETS2。加入三主站时序遥测、Deadline Guard、MasterTimingCapabilities 和动态 kp/kd 安全限幅。统一 C++ 及 ulog，提供最小 CAN 示例，修正 RTT 同步和空样本处理。

## v0.0.1 · 独立硬件总线与设备协议

六个纯 CMake 包提供总线装配、协议与设备状态机。移除私有参考摘录和重复入口，保留板卡 V1/V2 帧验证。串口时隙测试对非实时主机的调度延迟敏感，应在目标机验证 CPU 分配与负载。
