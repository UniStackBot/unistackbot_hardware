#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_statemachine/board_chassis_safety.hpp"

namespace unistackbot_statemachine
{

void BoardChassisSafety::update(const unistackbot_protocol::NodeFeedback & fb)
{
	last_feedback_ = fb;
	if ((fb.state_raw & 0xFFu) == unistackbot_protocol::kCtrlWordCatastrophe || fb.error_raw != 0u)
	{
		state_ = NeutralState::kFault;
		return;
	}
	if (state_ == NeutralState::kFault)
	{
		return; // FAULT 粘性: 唯一出口 = 复位事务后的 confirmFaultCleared (住总线层)
	}
	if (fb.timeout_triggered)
	{
		state_ = NeutralState::kUnknown;
		return;
	}
	// 无使能反馈位: 干净帧 → kReady, 永不 kEnabled (使能语义 = 总线层模式确认证据)。
	// enable 意图在干净帧消费 (best-available 确认: 无回显位可等)。
	enable_requested_ = false;
	disable_requested_ = false;
	state_ = NeutralState::kReady;
}

unistackbot_protocol::NodeCommand BoardChassisSafety::enableCommand() const
{
	unistackbot_protocol::NodeCommand cmd;
	cmd.mode = unistackbot_protocol::NodeMode::kRun;
	cmd.watchdog_enable = true;
	cmd.position = last_feedback_.position; // 锚定实测位 (使能不产生运动)
	return cmd;
}

unistackbot_protocol::NodeCommand BoardChassisSafety::disableCommand() const
{
	unistackbot_protocol::NodeCommand cmd;
	cmd.mode = unistackbot_protocol::NodeMode::kStop; // bus4 无位置保持证据: 零占位 (板侧行为待现场)
	return cmd;
}

unistackbot_protocol::NodeCommand BoardChassisSafety::safetyStopCommand() const
{
	return disableCommand();
}

unistackbot_protocol::NodeCommand BoardChassisSafety::idleCommand() const
{
	return disableCommand();
}

} // namespace unistackbot_statemachine
