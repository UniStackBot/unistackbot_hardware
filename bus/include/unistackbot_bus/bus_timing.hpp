#pragma once
#include "rt_stats/rt_stats.hpp"
#include "sp_latest/spsc_slot_exchange.hpp"
#include "ulog/ulog.hpp"
#include "unistackbot_bus/master_base.hpp"

#include <algorithm>
#include <cmath>

namespace unistackbot_bus
{
// Pump-owned counters. Only the published copy crosses the thread boundary.
class BusTiming
{
	unistackbot_common::RtStats periods_{0};
	unistackbot_common::RtStats waits_{0};
	BusTimingStats stats_{};
	std::uint64_t previous_tx_ = 0;
	std::uint64_t last_sequence_ = 0;
	bool sent_ = false;
	bool live_ = false;
	bool changed_ = false;
	mutable unistackbot_common::SpscSlotExchange<BusTimingStats> channel_;
	mutable BusTimingStats cached_{};

	std::uint64_t timeout_ns_ = 0;
	bool missed_ = false;

public:
	// Called before opening a transport. No floating point conversions in the pump.
	bool configure(const MasterConfig & cfg, MasterTimingCapabilities caps)
	{
		if (!caps.supportsExecution(cfg.execution_mode))
		{
			ULOG_ERROR("unsupported master execution_mode=%u", static_cast<unsigned>(cfg.execution_mode));
			return false;
		}
		if (cfg.execution_mode == MasterExecutionMode::kExternalDriven && cfg.timing_mode != TimingMode::kDetached)
		{
			ULOG_ERROR("external_driven requires detached timing");
			return false;
		}
		if (cfg.execution_mode == MasterExecutionMode::kThreaded && cfg.io_budget_ns != 0)
		{
			ULOG_ERROR("io_budget_us requires external_driven");
			return false;
		}
		if (!caps.supports(cfg.timing_mode))
		{
			ULOG_ERROR("unsupported timing_mode=%u (requires detached)", static_cast<unsigned>(cfg.timing_mode));
			return false;
		}
		if (!std::isfinite(cfg.rate_hz) || cfg.rate_hz <= 0 || !std::isfinite(cfg.command_timeout_s))
		{
			return false;
		}
		const double seconds = cfg.command_timeout_s == 0 ? std::max(0.2, 10.0 / cfg.rate_hz) : cfg.command_timeout_s;
		if (seconds * 1e9 >= static_cast<double>(UINT64_MAX))
		{
			return false;
		}
		timeout_ns_ = seconds < 0 ? 0 : static_cast<std::uint64_t>(std::ceil(seconds * 1e9));
		return true;
	}

	bool expired(std::uint64_t now, std::uint64_t published) noexcept
	{
		if (!timeout_ns_ || now <= published || now - published < timeout_ns_)
		{
			return false;
		}
		if (!missed_)
		{
			++stats_.deadline_misses; // count once per sweep
		}
		missed_ = true;
		return true;
	}

	void reset(std::uint64_t period) noexcept
	{
		stats_ = {};
		stats_.period_target_ns = period;
		periods_ = unistackbot_common::RtStats(period);
		waits_ = unistackbot_common::RtStats(0);
		previous_tx_ = last_sequence_ = 0;
		missed_ = sent_ = live_ = changed_ = false;
		channel_.writeSlot() = stats_;
		channel_.publishSlot();
	}
	// One period per bus sweep, even when a later axis consumes a newer command.
	void tx(std::uint64_t now, std::uint64_t sequence, std::uint64_t published) noexcept
	{
		if (!sent_)
		{
			if (previous_tx_)
			{
				periods_.record(now - previous_tx_);
			}
			previous_tx_ = now;
			++stats_.tx_cycles;
			sent_ = true;
		}
		if (!sequence)
		{
			return;
		}
		live_ = true;
		if (sequence == last_sequence_)
		{
			return;
		}
		changed_ = true;
		last_sequence_ = sequence;
		if (published && now >= published)
		{
			waits_.record(now - published);
		}
	}
	void skip(std::uint64_t count) noexcept
	{
		stats_.skipped_cycles += count;
	}
	void finish() noexcept
	{
		if (live_ && !changed_)
		{
			++stats_.repeated_cmd_cycles;
		}
		missed_ = sent_ = live_ = changed_ = false;
		const auto p = periods_.snapshot();
		const auto w = waits_.snapshot();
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
	BusTimingStats snapshot() const noexcept
	{
		if (auto * current = channel_.takeSlot())
		{
			cached_ = *current;
		}
		return cached_;
	}
};
}
