#ifndef UNISTACKBOT_PROTOCOL__PROTOCOL_FACTORY_HPP_
#define UNISTACKBOT_PROTOCOL__PROTOCOL_FACTORY_HPP_

#include "unistackbot_protocol/protocol_core.hpp"

#include <memory>
#include <string>
#include <vector>

namespace unistackbot_protocol
{

// Register before any factory lookup can run concurrently. Existing keys are never overwritten.
[[nodiscard]] bool registerProtocolCore(const std::string & name, std::unique_ptr<ProtocolCore> (*maker)());

// 按协议名创建内芯; 未知名字返回 nullptr (调用方应打印可选项并拒绝启动)。
[[nodiscard]] std::unique_ptr<ProtocolCore> createProtocolCore(const std::string & name);

// 已注册的协议名列表 (fail-fast 提示用)。
[[nodiscard]] std::vector<std::string> availableProtocolCores();

} // namespace unistackbot_protocol

#endif
