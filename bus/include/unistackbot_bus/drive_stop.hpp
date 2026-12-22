#ifndef UNISTACKBOT_BUS__DRIVE_STOP_HPP_
#define UNISTACKBOT_BUS__DRIVE_STOP_HPP_

#include <atomic>
#include <cstdint>
#include <limits>

namespace unistackbot_bus
{

// 停机代次独立于清故障请求；旧请求不能解除更新一次的停机。
class DriveStop
{
public:
	static constexpr std::uint64_t kNoRequest = std::numeric_limits<std::uint64_t>::max();
	static constexpr std::uint64_t kIntentBits = 2;

	void reset()
	{
		requested_epoch_.store(0);
		recovered_epoch_.store(0);
		clear_epoch_.store(kNoRequest);
	}
	void latch()
	{
		requested_epoch_.fetch_add(1);
	}
	void requestClear()
	{
		clear_epoch_.store(epoch());
	}
	[[nodiscard]] std::uint64_t takeClear()
	{
		return clear_epoch_.exchange(kNoRequest);
	}
	[[nodiscard]] std::uint64_t epoch() const
	{
		return requested_epoch_.load();
	}
	[[nodiscard]] bool isLatched() const
	{
		return recovered_epoch_.load() != epoch();
	}
	void recover(std::uint64_t epoch)
	{
		recovered_epoch_.store(epoch);
	}
	void postIntent(std::atomic<std::uint64_t> & mailbox, std::uint64_t intent) const
	{
		const std::uint64_t generation = epoch();
		auto previous = mailbox.load();
		while (recovered_epoch_.load() == generation && epoch() == generation)
		{
			if (mailbox.compare_exchange_strong(previous, (generation << kIntentBits) | intent))
			{
				return;
			}
		}
	}
	[[nodiscard]] static std::uint64_t intentValue(std::uint64_t encoded, std::uint64_t epoch)
	{
		if ((encoded >> kIntentBits) != epoch)
		{
			return 0;
		}
		return encoded & ((1u << kIntentBits) - 1);
	}

private:
	std::atomic<std::uint64_t> requested_epoch_{0};
	std::atomic<std::uint64_t> recovered_epoch_{0};
	std::atomic<std::uint64_t> clear_epoch_{kNoRequest};
};

} // namespace unistackbot_bus

#endif
