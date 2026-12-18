# unistackbot_hardware 最小示例

本目录包含 `COLCON_IGNORE`，不计入工作区正式包数量，按独立纯 CMake 工程构建（零 ROS 依赖）。

## minimal_can_motor

通过 `MasterBase` 控制 1 个达妙 CAN 电机（默认接口 `can0`，可通过命令行参数覆盖，如 `vcan0`）。

### 构建

假设已完成独立安装（安装前缀为 `$PREFIX`）或已在 ROS 2 工作区构建安装（`source install/setup.bash`）：

```bash
# 方式 1：独立零 ROS 前缀
cmake -S examples/minimal_can_motor -B /tmp/build_minimal_can_motor \
  -DCMAKE_PREFIX_PATH="$PREFIX"
cmake --build /tmp/build_minimal_can_motor

# 方式 2：已加载 colcon 工作区环境（CMAKE_PREFIX_PATH 已自动设置）
cmake -S examples/minimal_can_motor -B /tmp/build_minimal_can_motor
cmake --build /tmp/build_minimal_can_motor
```

### 运行

```bash
/tmp/build_minimal_can_motor/minimal_can_motor can0
```

> 运行前请先确认 CAN 接口已配置并处于 UP 状态，且总线上的电机 ID 与 `can_send_id` / `can_recv_id` 与示例一致。
