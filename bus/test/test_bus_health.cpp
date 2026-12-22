#include "unistackbot_bus/bus_health.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_bus::BusHealthTracker;

int main()
{
	BusHealthTracker health;
	if (health.snapshot().severity != BusFaultSeverity::kOk || health.snapshot().error_count != 0)
	{
		return 1;
	}
	health.recordError(BusFaultSeverity::kFault, BusErrorCategory::kLinkDown, 0x40, 1);
	health.setStopLatched(true);
	health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, 2);
	const auto active = health.snapshot();
	if (active.severity != BusFaultSeverity::kFault || active.category != BusErrorCategory::kLinkDown || active.error_count != 2 || active.last_error_ns != 2 || !active.stop_latched)
	{
		return 2;
	}
	health.recordError(BusFaultSeverity::kFatal, BusErrorCategory::kLinkDown, 5, 3);
	health.clearActiveFault();
	const auto cleared = health.snapshot();
	if (cleared.severity != BusFaultSeverity::kOk || cleared.category != BusErrorCategory::kNone || cleared.error_count != 3 || cleared.last_error_ns != 3 || cleared.raw_code != 5 ||
		!cleared.stop_latched)
	{
		return 3;
	}
	health.reset();
	std::atomic<unsigned int> ready{0};
	std::atomic<bool> done{false};
	std::atomic<bool> failed{false};
	std::array<std::thread, 4> readers;
	for (auto & reader : readers)
	{
		reader = std::thread(
			[&]
			{
				ready.fetch_add(1);
				std::uint64_t last_count = 0;
				std::uint64_t last_timestamp = 0;
				do
				{
					const auto snapshot = health.snapshot();
					const bool active_error = snapshot.severity == BusFaultSeverity::kDegraded && snapshot.category == BusErrorCategory::kOverrun;
					const bool inactive = snapshot.severity == BusFaultSeverity::kOk && snapshot.category == BusErrorCategory::kNone;
					if ((!active_error && !inactive) || snapshot.error_count < last_count || snapshot.last_error_ns < last_timestamp || snapshot.last_error_ns < snapshot.error_count)
					{
						failed.store(true);
					}
					last_count = snapshot.error_count;
					last_timestamp = snapshot.last_error_ns;
				} while (!done.load());
			});
	}
	while (ready.load() != readers.size())
	{
		std::this_thread::yield();
	}
	constexpr std::uint64_t kEvents = 100000;
	for (std::uint64_t event = 1; event <= kEvents; ++event)
	{
		health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, event);
		health.setStopLatched(event % 2 != 0);
		health.clearActiveFault();
	}
	done.store(true);
	for (auto & reader : readers)
	{
		reader.join();
	}
	const auto final = health.snapshot();
	if (failed.load() || final.error_count != kEvents || final.last_error_ns != kEvents || final.stop_latched)
	{
		return 4;
	}
	std::puts("PASS priority, preserved history and four readers across 100000 events");
	return 0;
}
