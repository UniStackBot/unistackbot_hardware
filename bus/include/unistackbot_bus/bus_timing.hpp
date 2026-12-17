#pragma once
#include "unistackbot_bus/master_base.hpp"
#include "rt_stats/rt_stats.hpp"
#include "sp_latest/spsc_slot_exchange.hpp"

namespace unistackbot_bus
{
// Pump-owned counters. Only the published copy crosses the thread boundary.
class BusTiming
{
	unistackbot_common::RtStats periods_{0}, waits_{0};
	BusTimingStats stats_{};
	std::uint64_t previous_tx_ = 0, last_sequence_ = 0;
	bool sent_ = false, live_ = false, changed_ = false;
	mutable unistackbot_common::SpscSlotExchange<BusTimingStats> channel_;
	mutable BusTimingStats cached_{};

public:
	void reset(std::uint64_t period) noexcept {
		stats_ = {};
		stats_.period_target_ns = period;
		periods_ = unistackbot_common::RtStats(period);
		waits_ = unistackbot_common::RtStats(0);
		previous_tx_ = last_sequence_ = 0;
		sent_ = live_ = changed_ = false;
		channel_.writeSlot() = stats_;
		channel_.publishSlot();
	}
	// One period per bus sweep, even when a later axis consumes a newer command.
	void tx(std::uint64_t now, std::uint64_t sequence, std::uint64_t published) noexcept {
		if (!sent_) {
			if (previous_tx_) periods_.record(now - previous_tx_);
			previous_tx_ = now;
			++stats_.tx_cycles;
			sent_ = true;
		}
		if (!sequence) return;
		live_ = true;
		if (sequence == last_sequence_) return;
		changed_ = true;
		last_sequence_ = sequence;
		if (published && now >= published) waits_.record(now - published);
	}
	void skip(std::uint64_t count) noexcept { stats_.skipped_cycles += count; }
	void finish() noexcept {
		if (live_ && !changed_) ++stats_.repeated_cmd_cycles;
		sent_ = live_ = changed_ = false;
		const auto p = periods_.snapshot(), w = waits_.snapshot();
		stats_.period_min_ns = p.min_ns;
		stats_.period_max_ns = p.max_ns;
		stats_.period_p99_ns = p.p99_ns;
		stats_.period_mean_ns = p.mean_ns;
		stats_.jitter_max_ns = p.jitter_max_ns;
		stats_.period_overruns = p.overrun_count;
		stats_.cmd_wait_count = w.count;
		stats_.cmd_wait_min_ns = w.min_ns;
		stats_.cmd_wait_max_ns = w.max_ns;
		stats_.cmd_wait_p99_ns = w.p99_ns;
		stats_.cmd_wait_mean_ns = w.mean_ns;
		channel_.writeSlot() = stats_;
		channel_.publishSlot();
	}
	BusTimingStats snapshot() const noexcept {
		if (auto * current = channel_.takeSlot()) cached_ = *current;
		return cached_;
	}
};
}
