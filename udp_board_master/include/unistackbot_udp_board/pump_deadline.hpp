#ifndef UNISTACKBOT_UDP_BOARD__PUMP_DEADLINE_HPP_
#define UNISTACKBOT_UDP_BOARD__PUMP_DEADLINE_HPP_

#include <cstdint>

namespace unistackbot_udp_board
{

// 错过整拍时从当前单调时间重新起算，不把错过的拍发回总线。
[[nodiscard]] inline bool reanchorPumpDeadline(std::uint64_t now, std::uint64_t period, std::uint64_t & deadline)
{
	if (now > deadline && now - deadline > period)
	{
		deadline = now;
		return true;
	}
	return false;
}

} // namespace unistackbot_udp_board

#endif
