#ifndef UNISTACKBOT_BUS__BUS_HEALTH_HPP_
#define UNISTACKBOT_BUS__BUS_HEALTH_HPP_

#include "unistackbot_bus/master_base.hpp"

#include <atomic>
#include <cstdint>

namespace unistackbot_bus
{

// One lifecycle/pump writer for error history and active state, any number of readers.
class BusHealthTracker
{
public:
	void reset()
	{
		status_.store(0, std::memory_order_relaxed);
		last_error_ns_.store(0, std::memory_order_relaxed);
		stop_latched_.store(false, std::memory_order_relaxed);
		error_count_.store(0, std::memory_order_release);
	}

	void recordError(BusFaultSeverity severity, BusErrorCategory category, std::uint32_t raw_code, std::uint64_t timestamp_ns)
	{
		const auto active = status_.load(std::memory_order_relaxed);
		const auto active_severity = static_cast<BusFaultSeverity>((active >> kSeverityShift) & kByteMask);
		auto next_status = (active & ~kRawMask) | raw_code;
		if (severity >= active_severity)
		{
			next_status = (static_cast<std::uint64_t>(severity) << kSeverityShift) | (static_cast<std::uint64_t>(category) << kCategoryShift) | raw_code;
		}
		status_.store(next_status, std::memory_order_relaxed);
		last_error_ns_.store(timestamp_ns, std::memory_order_relaxed);
		error_count_.fetch_add(1, std::memory_order_release);
	}

	void clearActiveFault()
	{
		status_.store(status_.load(std::memory_order_relaxed) & kRawMask, std::memory_order_relaxed);
	}

	void setStopLatched(bool latched)
	{
		stop_latched_.store(latched, std::memory_order_relaxed);
	}

	[[nodiscard]] BusHealthSnapshot snapshot() const
	{
		BusHealthSnapshot result;
		// Read before the detail fields. They may already include a newer event.
		result.error_count = error_count_.load(std::memory_order_acquire);
		const auto status = status_.load(std::memory_order_relaxed);
		result.severity = static_cast<BusFaultSeverity>((status >> kSeverityShift) & kByteMask);
		result.category = static_cast<BusErrorCategory>((status >> kCategoryShift) & kByteMask);
		result.raw_code = static_cast<std::uint32_t>(status & kRawMask);
		result.last_error_ns = last_error_ns_.load(std::memory_order_relaxed);
		result.stop_latched = stop_latched_.load(std::memory_order_relaxed);
		return result;
	}

private:
	static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
	static_assert(std::atomic<bool>::is_always_lock_free);
	static constexpr std::uint64_t kRawMask = 0xFFFFFFFFu;
	static constexpr unsigned int kCategoryShift = 32;
	static constexpr unsigned int kSeverityShift = 40;
	static constexpr std::uint64_t kByteMask = 0xFFu;

	std::atomic<std::uint64_t> status_{0};
	std::atomic<std::uint64_t> last_error_ns_{0};
	std::atomic<std::uint64_t> error_count_{0};
	std::atomic<bool> stop_latched_{false};
};

} // namespace unistackbot_bus

#endif
