#include "ulog/ulog.hpp"
#include "unistackbot_bus/bus_thread.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_udp_board/pump_deadline.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstring>
#include <string_view>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace unistackbot_udp_board
{
using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_bus::BusHealthSnapshot;
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using unistackbot_protocol::NodeFeedback;
using NeutralState = unistackbot_statemachine::NeutralState;

namespace
{
constexpr std::uint64_t kNanosecondsPerSecond = 1'000'000'000;
inline std::uint64_t nowNs()
{
	timespec stamp{};
	clock_gettime(CLOCK_MONOTONIC, &stamp);
	return static_cast<std::uint64_t>(stamp.tv_sec) * kNanosecondsPerSecond + stamp.tv_nsec;
}

inline std::uint8_t bitsOf(const bool (&v)[4])
{
	std::uint8_t bits = 0;
	for (std::size_t b = 0; b < 4; ++b)
	{
		bits = static_cast<std::uint8_t>(bits | (v[b] ? (1u << b) : 0u));
	}
	return bits;
}
} // namespace

UdpMaster::~UdpMaster()
{
	stop();
}

bool UdpMaster::openSocket(const std::string & endpoint)
{
	const std::string_view address(endpoint);
	const auto ip_end = address.find(':');
	if (ip_end == std::string_view::npos || ip_end == 0)
	{
		ULOG_ERROR("UdpMaster: expected IPv4:port[:bind_port], got '%s'", endpoint.c_str());
		return false;
	}
	const auto peer_ip = endpoint.substr(0, ip_end);
	const auto ports = address.substr(ip_end + 1);
	const auto separator = ports.find(':');
	const auto peer_text = ports.substr(0, separator);
	const auto bind_text = separator == std::string_view::npos ? peer_text : ports.substr(separator + 1);
	const auto parse_port = [](std::string_view text, std::uint16_t & result)
	{
		unsigned port = 0;
		const auto parsed = std::from_chars(text.data(), text.data() + text.size(), port);
		if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || port == 0 || port > UINT16_MAX)
		{
			return false;
		}
		result = static_cast<std::uint16_t>(port);
		return true;
	};
	std::uint16_t peer_port = 0;
	if (!parse_port(peer_text, peer_port) || !parse_port(bind_text, bind_port_))
	{
		ULOG_ERROR("UdpMaster: invalid UDP port in '%s'", endpoint.c_str());
		return false;
	}
	board_addr_ = {};
	board_addr_.sin_family = AF_INET;
	board_addr_.sin_port = htons(peer_port);
	if (inet_pton(AF_INET, peer_ip.c_str(), &board_addr_.sin_addr) != 1 || board_addr_.sin_addr.s_addr == INADDR_BROADCAST)
	{
		ULOG_ERROR("UdpMaster: invalid or broadcast IPv4 '%s'", peer_ip.c_str());
		return false;
	}
	// 在创建时原子设置 nonblocking 和 close-on-exec，不留下 fcntl 失败的窗口。
	socket_fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
	if (socket_fd_ < 0)
	{
		ULOG_ERROR("UdpMaster: socket: %s", std::strerror(errno));
		return false;
	}
	sockaddr_in local{};
	local.sin_family = AF_INET;
	local.sin_addr.s_addr = INADDR_ANY;
	local.sin_port = htons(bind_port_);
	if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0)
	{
		ULOG_ERROR("UdpMaster: bind %u: %s", static_cast<unsigned>(bind_port_), std::strerror(errno));
		close(socket_fd_);
		socket_fd_ = -1;
		return false;
	}
	return true;
}

bool UdpMaster::sendFrame(const std::uint8_t * data, std::size_t size)
{
	const ssize_t written = sendto(socket_fd_, data, size, MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&board_addr_), sizeof(board_addr_));
	if (written == static_cast<ssize_t>(size))
	{
		return true;
	}
	const int error = written < 0 ? errno : 0;
	const bool link_down = error == ENETUNREACH || error == ENETDOWN;
	const auto severity = link_down ? BusFaultSeverity::kFault : BusFaultSeverity::kDegraded;
	const auto category = link_down ? BusErrorCategory::kLinkDown : BusErrorCategory::kTransportError;
	health_.recordError(severity, category, error, nowNs());
	tx_failed_.fetch_add(1, std::memory_order_relaxed);
	ULOG_WARN_THROTTLE_MS(1000, "UdpMaster: sendto failed (errno=%d, sent=%zd expected=%zu)", error, written, size);
	return false;
}

unistackbot_bus::MasterTimingCapabilities UdpMaster::timingCapabilities() const
{
	unistackbot_bus::MasterTimingCapabilities capabilities;
	capabilities.supports_external_driven = true;
	return capabilities;
}

bool UdpMaster::start(const MasterConfig & cfg)
{
	if (running_.load())
	{
		return false;
	}
	if (!cfg.gpios.empty())
	{
		ULOG_ERROR("UdpMaster: GPIO dispatch is unsupported");
		return false;
	}
	if (cfg.thread_priority < 0 || cfg.thread_priority > 99 || cfg.cpu_affinity < -1)
	{
		return false;
	}
	const auto * board = findUdpBoardConfig(cfg);
	if (board == nullptr)
	{
		ULOG_ERROR("UdpMaster: missing UdpBoardConfig in MasterConfig::backend_config");
		return false;
	}
	if (!std::isfinite(board->feedback_timeout_s) || board->feedback_timeout_s >= static_cast<double>(UINT64_MAX) / 1e9)
	{
		ULOG_ERROR("UdpMaster: invalid feedback timeout in UdpBoardConfig");
		return false;
	}
	if (!timing_.configure(cfg, timingCapabilities()))
	{
		return false;
	}
	if (!(cfg.rate_hz > 0.0) || !std::isfinite(cfg.rate_hz) || cfg.rate_hz > kNanosecondsPerSecond || kNanosecondsPerSecond / cfg.rate_hz >= static_cast<double>(INT64_MAX) || cfg.endpoint.empty() ||
		cfg.nodes.empty())
	{
		return false;
	}
	// 槽上限 = 协议帧容量 (单一事实源住 board_protocol.hpp, 不在此复写数字)
	constexpr std::size_t kMaxSlots = unistackbot_protocol::kArmBusCount * unistackbot_protocol::kArmMotorsPerBus + unistackbot_protocol::kChassisMotorCount;
	if (cfg.nodes.size() > kMaxSlots)
	{
		return false;
	}
	// V2: 布局必填且须过装配校验 (节点表序 = slots 序; 主站零机型知识)
	if (board->layout.slots.size() != cfg.nodes.size())
	{
		return false;
	}
	std::string why;
	if (!unistackbot_protocol::validateBoardLayout(board->layout, &why))
	{
		(void)why;
		return false;
	}
	// 模式字词表校验 (未知字 = 未知事务, start 拒)
	for (std::size_t b = 0; b < 4; ++b)
	{
		switch (board->ctrl_words[b])
		{
		case unistackbot_protocol::kCtrlWordQuery:
		case unistackbot_protocol::kCtrlWordReset:
		case unistackbot_protocol::kCtrlWordPdMit:
		case unistackbot_protocol::kCtrlWordPcl:
		case unistackbot_protocol::kCtrlWordAdrc:
		case unistackbot_protocol::kCtrlWordSpeedPi:
		case unistackbot_protocol::kCtrlWordCatastrophe:
			break;
		default:
			return false;
		}
	}
	// 名字解析 (MasterConfig 四规则的本实现版): 协议名统一 "udp_board" (聚合帧族
	// 不入 per-node 协议工厂——节点表 protocol 字段在本段只作一致性校验)
	for (std::size_t i = 0; i < cfg.nodes.size(); ++i)
	{
		const auto & node_spec = cfg.nodes[i];
		const auto & slot = board->layout.slots[i];
		if (!node_spec.validGains() || !node_spec.acceptsGains(slot.pcl_kp, slot.pcl_kd) || (node_spec.dynamic_gains && (node_spec.default_kp > 1023.5 || node_spec.default_kd > 51.15)))
		{
			return false;
		}
		const std::string & proto = cfg.nodes[i].protocol.empty() ? cfg.protocol : cfg.nodes[i].protocol;
		if (proto != "udp_board")
		{
			return false; // 诊断: 节点 [i] 协议名非 udp_board
		}
		const std::string & statemachine_name = cfg.nodes[i].statemachine.empty() ? cfg.statemachine : cfg.nodes[i].statemachine;
		if (statemachine_name.empty())
		{
			return false; // A批 R4: bus4 节点须装配层显式给 udp_board_chassis (按 slot kind)
		}
	}
	if (!openSocket(cfg.endpoint))
	{
		return false;
	}
	node_count_ = cfg.nodes.size();
	layout_ = board->layout;
	nodes_ = cfg.nodes;
	period_ = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / cfg.rate_hz));
	feedback_timeout_ns_ = board->feedback_timeout_s > 0.0 ? static_cast<std::uint64_t>(board->feedback_timeout_s * 1e9) : 500000000ull;
	pump_prio_ = cfg.thread_priority;
	pump_cpu_ = cfg.cpu_affinity;
	// 每总线模式握手初值 + 在册槽统计 (R9: 确认 = 全部在册槽, 非任一)
	for (std::size_t b = 0; b < 4; ++b)
	{
		word_[b] = board->ctrl_words[b];
		pcl_wanted_[b] = false;
		pcl_pending_[b] = false;
		pcl_done_[b] = true;
		confirmed_[b] = false;
		bus_slots_[b] = 0;
		bus_pcl_slots_[b] = 0;
		if (b < 3)
		{
			for (std::size_t m = 0; m < unistackbot_protocol::kArmMotorsPerBus; ++m)
			{
				pcl_params_[b][m] = board->pcl[b][m];
				pcl_wanted_[b] = pcl_wanted_[b] || board->pcl[b][m].enable;
			}
		}
	}
	for (std::size_t i = 0; i < node_count_; ++i)
	{
		const std::size_t b = layout_.slots[i].bus < 3 ? layout_.slots[i].bus : 3;
		if (layout_.slots[i].kind != unistackbot_protocol::SlotKind::kUnused)
		{
			++bus_slots_[b];
			if (b < 3 && pcl_params_[b][layout_.slots[i].motor].enable)
			{
				++bus_pcl_slots_[b];
			}
		}
	}
	for (std::size_t b = 0; b < 4; ++b)
	{
		if (word_[b] == unistackbot_protocol::kCtrlWordPcl && pcl_wanted_[b])
		{
			pcl_pending_[b] = true; // HAL 流程: 0x72 补充字先于模式字 (§11.3/待实机)
			pcl_done_[b] = false;
		}
	}
	safety_.clear();
	for (std::size_t i = 0; i < node_count_; ++i)
	{
		const std::string & statemachine_name = cfg.nodes[i].statemachine.empty() ? cfg.statemachine : cfg.nodes[i].statemachine;
		safety_.push_back(unistackbot_statemachine::createNodeSafety(statemachine_name));
		if (!safety_.back())
		{
			safety_.clear();
			close(socket_fd_);
			socket_fd_ = -1;
			return false;
		}
	}
	command_channel_.init(node_count_, NodeCommand{});
	state_channel_.init(node_count_, unistackbot_bus::NodeSnapshot{});
	received_commands_.assign(node_count_, NodeCommand{});
	feedback_frames_.assign(node_count_, NodeFeedback{});
	snapshots_.assign(node_count_, unistackbot_bus::NodeSnapshot{});
	idle_.assign(node_count_, NodeCommand{});
	effective_commands_.assign(node_count_, NodeCommand{});
	node_bus_.assign(node_count_, 0);
	node_chassis_.assign(node_count_, false);
	for (std::size_t i = 0; i < node_count_; ++i)
	{
		idle_[i] = safety_[i]->idleCommand(); // 安全怠速 (start 后未发命令的驻留帧)
		node_bus_[i] = layout_.slots[i].bus < 3 ? layout_.slots[i].bus : 3;
		node_chassis_[i] = node_bus_[i] == 3;
	}
	rx_count_.store(0, std::memory_order_relaxed);
	last_rx_ns_.store(0, std::memory_order_relaxed);
	worst_state_.store(static_cast<std::uint8_t>(NeutralState::kUnknown), std::memory_order_relaxed);
	pcl_done_bits_.store(0, std::memory_order_relaxed);
	confirmed_bits_.store(0, std::memory_order_relaxed);
	last_cmd_seq_ = 0;
	invalidated_cmd_seq_ = 0;
	last_state_seq_ = 0;
	prev_fresh_ = false;
	drive_stop_.reset();
	health_.reset();
	observed_stop_epoch_ = 0;
	recovery_epoch_ = unistackbot_bus::DriveStop::kNoRequest;
	command_cutoff_ns_ = 0;
	tx_failed_.store(0, std::memory_order_relaxed);
	for (auto & intent : intents_)
	{
		intent.store(0);
	}
	reset_beats_left_ = 0;
	reset_done_beat_ = 0;
	beat_ = 0;
	external_driven_ = cfg.execution_mode == unistackbot_bus::MasterExecutionMode::kExternalDriven;
	rx_cap_ = cfg.max_rx_frames_per_cycle ? cfg.max_rx_frames_per_cycle : 8;
	recovered_this_cycle_ = false;
	direct_sequence_ = 0;
	cmd_publish_ns_ = 0;
	timing_.reset(period_.count());
	running_.store(true, std::memory_order_release);
	if (!external_driven_)
	{
		pump_thread_ = std::thread(
			[this]()
			{
				pumpMain();
			});
	}
	return true;
}

void UdpMaster::stop()
{
	if (!running_.exchange(false, std::memory_order_acq_rel))
	{
		return;
	}
	if (pump_thread_.joinable())
	{
		pump_thread_.join();
	}
	if (socket_fd_ >= 0)
	{
		close(socket_fd_);
		socket_fd_ = -1;
	}
}

void UdpMaster::pumpMain()
{
	unistackbot_bus::applyBusThread(pump_cpu_, pump_prio_, "udp_bus");
	const auto period_ns = static_cast<std::uint64_t>(period_.count());
	std::uint64_t next_ns = nowNs() + period_ns;
	while (running_.load(std::memory_order_acquire))
	{
		const timespec deadline{static_cast<time_t>(next_ns / kNanosecondsPerSecond), static_cast<long>(next_ns % kNanosecondsPerSecond)};
		while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr) == EINTR && running_.load(std::memory_order_acquire))
		{
			// EINTR 复用同一绝对截止时间。
		}
		if (!running_.load(std::memory_order_acquire))
		{
			break;
		}
		const std::uint64_t now = nowNs();
		if (reanchorPumpDeadline(now, period_ns, next_ns))
		{
			timing_.skip(1);
			health_.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, now);
		}
		next_ns += period_ns;

		(void)stepRead(now);
		// ── TX: 命令选源 + 逐节点门控 (最终门控; R3 三态分治) ──
		// 命令流 (变化才全量 read, seq 轮询; serial 先例)。R3: 停止/恢复作废序号后,
		// 旧命令流不复活——live = 有新 publish 且序号未被作废。
		if (command_channel_.seq() != last_cmd_seq_)
		{
			// A bounded read miss leaves the previous frame and sequence intact.
			(void)command_channel_.read(received_commands_.data(), received_commands_.size(), last_cmd_seq_, &cmd_publish_ns_);
		}
		const bool cmd_live = last_cmd_seq_ > invalidated_cmd_seq_ && cmd_publish_ns_ > command_cutoff_ns_ && command_channel_.frameKind(last_cmd_seq_) == decltype(command_channel_)::FrameKind::kLive;
		stepWrite(nowNs(), received_commands_.data(), cmd_live ? last_cmd_seq_ : 0, cmd_publish_ns_);
	}
}

void UdpMaster::applyIntents()
{
	const auto stop_epoch = drive_stop_.epoch();
	if (stop_epoch != observed_stop_epoch_)
	{
		observed_stop_epoch_ = stop_epoch;
		recovery_epoch_ = unistackbot_bus::DriveStop::kNoRequest;
		reset_beats_left_ = 0;
		invalidated_cmd_seq_ = command_channel_.seq();
		for (auto & safety : safety_)
		{
			safety->clearRequests();
			safety->acknowledgeFaultClear();
		}
	}
	for (std::size_t index = 0; index < node_count_; ++index)
	{
		const auto intent = unistackbot_bus::DriveStop::intentValue(intents_[index].exchange(0), stop_epoch);
		if (drive_stop_.isLatched())
		{
			continue;
		}
		if (intent == 1)
		{
			safety_[index]->requestEnable();
		}
		else if (intent == 2)
		{
			safety_[index]->requestDisable();
		}
	}
	if (drive_stop_.takeClear() == stop_epoch)
	{
		bool any_fault = false;
		for (auto & s : safety_)
		{
			s->requestFaultClear();
			any_fault = any_fault || s->isFaultClearRequested(); // 仅 FAULT 机受理
		}
		recovery_epoch_ = stop_epoch;
		if (any_fault)
		{
			reset_beats_left_ = 2; // 复位拍 ×2 (单拍可能被板内时序吞)
			for (std::size_t b = 0; b < 4; ++b)
			{
				pcl_done_[b] = !(word_[b] == unistackbot_protocol::kCtrlWordPcl && pcl_wanted_[b]);
				pcl_pending_[b] = !pcl_done_[b];
				confirmed_[b] = false; // 板复位后模式可能已丢: 重新握手后才放行运动
			}
		}
		// 无 FAULT 时 = recovery-only 事务: 不打扰板 (不发复位拍/不重握手),
		// 完成判据同样要求复位后无未确认总线 + 新合格帧。
	}
}

bool UdpMaster::stepRead(std::uint64_t now)
{
	++beat_;
	recovered_this_cycle_ = false;
	applyIntents();
	const auto stop_epoch = drive_stop_.epoch();
	bool received = false;
	std::uint64_t receive_ns = now;
	std::size_t drained = 0;
	for (; drained < rx_cap_; ++drained)
	{
		sockaddr_in from{};
		socklen_t length = sizeof(from);
		const auto bytes = recvfrom(socket_fd_, scratch_, sizeof(scratch_), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &length);
		if (bytes < 0)
		{
			const int error = errno;
			if (error != EAGAIN && error != EWOULDBLOCK)
			{
				health_.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kTransportError, error, nowNs());
			}
			break;
		}
		if (bytes != static_cast<ssize_t>(unistackbot_protocol::kResponseFrameSize) || from.sin_addr.s_addr != board_addr_.sin_addr.s_addr || from.sin_port != board_addr_.sin_port ||
			!unistackbot_protocol::decodeBoardResponseV2(scratch_, static_cast<std::size_t>(bytes), layout_, unistackbot_protocol::kRunResponseId, feedback_frames_.data(), node_count_))
		{
			health_.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kProtocolError, 0, nowNs());
			continue;
		}
		received = true;
		receive_ns = nowNs();
	}
	if (drained == rx_cap_ && recv(socket_fd_, scratch_, 1, MSG_PEEK | MSG_DONTWAIT) >= 0)
	{
		health_.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, nowNs());
	}
	now = nowNs();
	if (received)
	{
		if (!prev_fresh_ && health_.snapshot().category == BusErrorCategory::kTimeout)
		{
			health_.clearActiveFault();
		}
		last_rx_ns_.store(receive_ns, std::memory_order_relaxed); // 仅合格新反馈推进
		rx_count_.fetch_add(1, std::memory_order_relaxed);
		// D1-R2: 聚合用原三层规则 (kFault > kQuickStop > kUnknown > 首节点态)
		NeutralState agg = NeutralState::kReady;
		bool any = false;
		for (std::size_t i = 0; i < node_count_; ++i)
		{
			// kNeverSeen 由交换层初值承载: 首帧前状态机吃不到数据 (无 update 调用)
			safety_[i]->update(feedback_frames_[i]);
			// R5 清故障事务: 复位拍完成后到达的合格帧 + error==0 + status≠0x7E
			if (recovery_epoch_ == drive_stop_.epoch() && reset_beats_left_ == 0 && safety_[i]->isFaultClearRequested() && feedback_frames_[i].error_raw == 0u &&
				(feedback_frames_[i].state_raw & 0xFFu) != unistackbot_protocol::kCtrlWordCatastrophe && beat_ > reset_done_beat_)
			{
				safety_[i]->acknowledgeFaultClear();
				safety_[i]->confirmFaultCleared(); // 复位后证据: FAULT 解除
			}
			snapshots_[i].feedback = feedback_frames_[i];
			snapshots_[i].state = safety_[i]->state();
			snapshots_[i].valid = true; // R2: 合格新反馈 → 有效
			++snapshots_[i].sequence;
			snapshots_[i].stamp_ns = receive_ns; // R2: 数据接收时刻 (单调)
			const NeutralState st = snapshots_[i].state;
			if (!any)
			{
				agg = st;
				any = true;
				continue;
			}
			if (st == NeutralState::kFault || (st == NeutralState::kQuickStop && agg != NeutralState::kFault) ||
				(st == NeutralState::kUnknown && agg != NeutralState::kFault && agg != NeutralState::kQuickStop))
			{
				agg = st;
			}
		}
		worst_state_.store(static_cast<std::uint8_t>(any ? agg : NeutralState::kUnknown), std::memory_order_relaxed);
		// 模式确认扫描 (R9: 该总线**全部在册槽** status==期望字才确认——一个电机
		// 确认不证明其余已配置; HAL sendAndVerify 同口径)
		for (std::size_t b = 0; b < 4; ++b)
		{
			if (word_[b] == 0u || bus_slots_[b] == 0u)
			{
				continue; // 未配置总线/总线无在册槽: 不确认
			}
			std::size_t ok_word = 0;
			std::size_t ok_pcl = 0;
			for (std::size_t i = 0; i < node_count_; ++i)
			{
				if (node_bus_[i] != b || layout_.slots[i].kind == unistackbot_protocol::SlotKind::kUnused)
				{
					continue;
				}
				const std::uint32_t status = b < 3 ? (feedback_frames_[i].state_raw & 0xFFu) : (feedback_frames_[i].state_raw & 0xFFFFu);
				if (status == word_[b])
				{
					++ok_word;
				}
				if (pcl_pending_[b] && status == 0x72u && (b >= 3 || pcl_params_[b][layout_.slots[i].motor].enable))
				{
					++ok_pcl;
				}
			}
			if (pcl_pending_[b] && ok_pcl >= bus_pcl_slots_[b] && bus_pcl_slots_[b] > 0)
			{
				pcl_pending_[b] = false;
				pcl_done_[b] = true;
			}
			if (pcl_done_[b] && !confirmed_[b] && ok_word >= bus_slots_[b])
			{
				confirmed_[b] = true;
			}
		}
		pcl_done_bits_.store(bitsOf(pcl_done_), std::memory_order_relaxed);
		confirmed_bits_.store(bitsOf(confirmed_), std::memory_order_relaxed);
		state_channel_.publish(snapshots_);
	}

	// ── R3 恢复事务完成判据: 复位拍已发完 + 复位后已有合格帧 + 已配置总线全部
	//    重新确认 → 解锁停止锁存 + 作废此前的命令流 (旧目标不复活) ──
	if (recovery_epoch_ == stop_epoch && reset_beats_left_ == 0 && beat_ > reset_done_beat_ && received)
	{
		bool buses_ok = true;
		for (std::size_t b = 0; b < 4; ++b)
		{
			if (word_[b] != 0u && bus_slots_[b] > 0 && !confirmed_[b])
			{
				buses_ok = false;
			}
		}
		if (buses_ok &&
			std::none_of(
				safety_.begin(), safety_.end(),
				[](const auto & safety)
				{
					return safety->state() == NeutralState::kFault;
				}))
		{
			recovery_epoch_ = unistackbot_bus::DriveStop::kNoRequest;
			invalidated_cmd_seq_ = command_channel_.seq();
			command_cutoff_ns_ = nowNs();
			drive_stop_.recover(stop_epoch);
			recovered_this_cycle_ = true;
		}
	}

	// ── 新鲜度: 超时撤销反馈有效性 (valid=false + state kUnknown 信念撤销; 数值
	//    保留供诊断不冒充当前观测, stamp 不刷新——R2) ──
	const std::uint64_t last_rx = last_rx_ns_.load(std::memory_order_relaxed);
	const bool feedback_fresh = last_rx != 0u && now - last_rx < feedback_timeout_ns_;
	const bool revoked = !feedback_fresh && prev_fresh_;
	if (revoked)
	{
		health_.recordError(BusFaultSeverity::kFault, BusErrorCategory::kTimeout, 0, nowNs());
		for (std::size_t i = 0; i < node_count_; ++i)
		{
			snapshots_[i].state = NeutralState::kUnknown;
			snapshots_[i].valid = false;
		}
		worst_state_.store(static_cast<std::uint8_t>(NeutralState::kUnknown), std::memory_order_relaxed);
		state_channel_.publish(snapshots_); // 失鲜发布一次 (旧反馈重读不刷新)
	}
	prev_fresh_ = feedback_fresh;
	return received || revoked;
}

void UdpMaster::stepWrite(std::uint64_t now, const NodeCommand * commands, std::uint64_t sequence, std::uint64_t published_ns)
{
	const bool cmd_live = sequence != 0;
	const bool expired = cmd_live && timing_.expired(now, published_ns);

	for (std::size_t i = 0; i < node_count_; ++i)
	{
		const auto & ns = *safety_[i];
		const auto & node_spec = nodes_[i];
		bool apply_dynamic = false;
		NodeCommand effective_command{};
		if (reset_beats_left_ > 0 && recovery_epoch_ == drive_stop_.epoch())
		{
			effective_command = NodeCommand{}; // 复位拍载荷全零化 (golden: 零化帧语义)
		}
		else if (drive_stop_.isLatched())
		{
			effective_command = ns.safetyStopCommand(); // 软停保持 (臂=锚定实测位零速; bus4=零占位)
		}
		else if (ns.state() == NeutralState::kFault)
		{
			effective_command = ns.disableCommand();
		}
		else if (ns.isDisableRequested())
		{
			effective_command = ns.disableCommand(); // 驱动断能 (显式操作员; 与软停分治)
		}
		else if (!cmd_live)
		{
			effective_command = idle_[i]; // 安全怠速 (命令流未开始/已被停止作废)
		}
		else if (!confirmed_[node_bus_[i]])
		{
			effective_command = idle_[i]; // 总线模式未确认: 不开放运动使能 (§12.1-5)
		}
		else if (expired || !prev_fresh_)
		{
			// 通信失效: 冻结最后锚定 (保持 pos + **零速**——不重发非零速度旧目标,
			// R3; enable/增益保留 = 位置保持, 板看门狗由帧节拍维持)
			effective_command = effective_commands_[i];
			effective_command.speed = effective_command.tau = 0.0;
		}
		else if (ns.isEnableRequested())
		{
			effective_command = ns.enableCommand(); // 锚定实测位 (使能不产生运动)
		}
		else
		{
			// 运动授权 (R4 分置): 臂 = enable 位证据 (kEnabled);
			// bus4 = 模式确认证据 (confirmed 已过 + kReady——无使能位不捏造)
			const bool authorized = node_chassis_[i] ? ns.state() == NeutralState::kReady : ns.state() == NeutralState::kEnabled;
			const bool finite =
				std::isfinite(commands[i].position) && std::isfinite(commands[i].speed) && std::isfinite(commands[i].kp) && std::isfinite(commands[i].kd) && std::isfinite(commands[i].tau);
			const bool gains_ok = !node_spec.dynamic_gains || (node_spec.acceptsGains(commands[i].kp, commands[i].kd) && commands[i].kp <= 1023.5 && commands[i].kd <= 51.15);
			if (authorized && finite && gains_ok)
			{
				apply_dynamic = node_spec.dynamic_gains;
				effective_command = commands[i]; // 正常命令流
			}
			else
			{
				effective_command = effective_commands_[i]; // 未授权/非有限值: 冻结
				effective_command.speed = effective_command.tau = 0.0;
			}
		}
		// Only authorized live frames may override the configured safe gains.
		if (!apply_dynamic)
		{
			effective_command.kp = node_spec.dynamic_gains ? node_spec.default_kp : layout_.slots[i].pcl_kp;
			effective_command.kd = node_spec.dynamic_gains ? node_spec.default_kd : layout_.slots[i].pcl_kd;
		}
		effective_commands_[i] = effective_command;
	}
	// 每总线模式字 (帧面): 复位拍全 Reset; PCL 0x72 未确认总线=查询形态 0x00
	// (递减在发送后——两拍复位帧全程带 Reset 字)
	const bool reset_frame = reset_beats_left_ > 0 && recovery_epoch_ == drive_stop_.epoch();
	bool sent = false;
	std::uint8_t words[4] = {0, 0, 0, 0};
	for (std::size_t b = 0; b < 4; ++b)
	{
		if (reset_frame)
		{
			words[b] = unistackbot_protocol::kCtrlWordReset;
		}
		else if (pcl_done_[b])
		{
			words[b] = word_[b];
		}
		else
		{
			words[b] = 0x00;
		}
	}
	if (unistackbot_protocol::encodeBoardControlV2(effective_commands_.data(), node_count_, layout_, words, tx_, sizeof(tx_)))
	{
		tx_[0] = static_cast<std::uint8_t>(now & 0xFF); // ts 滚动章
		timing_.tx(nowNs(), sequence, published_ns);
		sent = sendFrame(tx_, sizeof(tx_));
	}
	else
	{
		// 门控后仍拒收 = 主站装配 bug (输入已全预校验) → 兜底全停帧, 绝不静默断流
		std::fill(effective_commands_.begin(), effective_commands_.end(), NodeCommand{});
		std::uint8_t safe_words[4] = {0, 0, 0, 0};
		for (std::size_t b = 0; b < 4; ++b)
		{
			safe_words[b] = pcl_done_[b] ? word_[b] : 0x00;
		}
		if (unistackbot_protocol::encodeBoardControlV2(effective_commands_.data(), node_count_, layout_, safe_words, tx_, sizeof(tx_)))
		{
			tx_[0] = static_cast<std::uint8_t>(now & 0xFF);
			timing_.tx(nowNs(), sequence, published_ns);
			(void)sendFrame(tx_, sizeof(tx_)); // The fallback is a stop frame, never a reset attempt.
		}
	}

	timing_.finish();
	if (reset_frame && sent)
	{
		--reset_beats_left_;
		if (reset_beats_left_ == 0)
		{
			reset_done_beat_ = beat_; // R5: 此 beat 之后的合格帧才可作为清故障证据
		}
	}

	// PCL 0x72 补充字重发 (pending 总线; 每 25 拍一帧 ≈50ms@500Hz, 受控重试)
	if (beat_ > 0 && (beat_ % 25u) == 0u)
	{
		for (std::size_t b = 0; b < 3; ++b)
		{
			if (pcl_pending_[b])
			{
				if (unistackbot_protocol::encodePclConfigFrame(static_cast<std::uint8_t>(b), pcl_params_[b], pcl_tx_, sizeof(pcl_tx_)))
				{
					pcl_tx_[0] = static_cast<std::uint8_t>(now & 0xFF);
					(void)sendFrame(pcl_tx_, sizeof(pcl_tx_));
				}
			}
		}
	}
}

bool UdpMaster::syncRead(std::vector<NodeSnapshot> & out)
{
	if (!running_.load(std::memory_order_acquire) || !external_driven_ || out.size() < node_count_)
	{
		return false;
	}
	if (!stepRead(nowNs()))
	{
		return false;
	}
	std::copy(snapshots_.begin(), snapshots_.end(), out.begin());
	return true;
}

void UdpMaster::syncWrite(const NodeCommand * commands, std::size_t count)
{
	if (!running_.load(std::memory_order_acquire) || !external_driven_)
	{
		return;
	}
	const auto now = nowNs();
	applyIntents();
	const bool live = commands && count == node_count_ && !recovered_this_cycle_ && !drive_stop_.isLatched();
	stepWrite(now, commands, live ? ++direct_sequence_ : 0, now);
}

void UdpMaster::publishCommand(const NodeCommand * cmds, std::size_t count)
{
	if (external_driven_ || cmds == nullptr || count != node_count_)
	{
		return; // 交换层尺寸契约 (调用方 bug 静默忽略)
	}
	// §12.3: 普通命令不清除停止/故障锁存——恢复唯一出口 = clearFault 复位事务 (R3)
	command_channel_.publish(cmds, count);
}

bool UdpMaster::takeState(std::vector<NodeSnapshot> & out)
{
	if (out.size() < node_count_)
	{
		return false;
	}
	std::uint64_t seq = 0;
	if (!state_channel_.read(out.data(), out.size(), seq))
	{
		return false;
	}
	if (seq == last_state_seq_)
	{
		return false; // R2 契约: 同一快照重读 → false (true 只代表新发布)
	}
	last_state_seq_ = seq;
	return true;
}

void UdpMaster::postIntent(std::uint8_t node_id, std::uint64_t intent)
{
	for (std::size_t index = 0; index < nodes_.size() && index < intents_.size(); ++index)
	{
		if (nodes_[index].id == node_id)
		{
			drive_stop_.postIntent(intents_[index], intent);
			return;
		}
	}
}

BusHealthSnapshot UdpMaster::busHealth() const
{
	auto snapshot = health_.snapshot();
	// Read the authoritative latch even when no pump cycle has run since quickStop().
	snapshot.stop_latched = drive_stop_.isLatched();
	return snapshot;
}

void UdpMaster::enable(std::uint8_t node_id)
{
	postIntent(node_id, 1);
}

void UdpMaster::disable(std::uint8_t node_id)
{
	postIntent(node_id, 2);
}

void UdpMaster::clearFault()
{
	// 复位事务入口 (R3/R5): 请求清故障 + 复位拍 + 模式重握手; 事务完成时才解锁
	// 停止锁存并作废旧命令流。清故障与重新使能分走 (enable 意图另发)。
	drive_stop_.requestClear();
}

NeutralState UdpMaster::state() const
{
	// A批 R6: 读泵发布的原子 worst-of 快照——外部不再直读安全机 (单写者)
	return static_cast<NeutralState>(worst_state_.load(std::memory_order_acquire));
}

UdpMaster::BoardDiagnostics UdpMaster::diagnostics() const
{
	BoardDiagnostics d;
	const std::uint8_t done = pcl_done_bits_.load(std::memory_order_relaxed);
	const std::uint8_t conf = confirmed_bits_.load(std::memory_order_relaxed);
	for (std::size_t b = 0; b < 4; ++b)
	{
		d.word[b] = word_[b];
		d.pcl_done[b] = ((done >> b) & 1u) != 0u;
		d.confirmed[b] = ((conf >> b) & 1u) != 0u;
	}
	d.rx_frames = rx_count_.load(std::memory_order_relaxed);
	d.last_rx_ns = last_rx_ns_.load(std::memory_order_relaxed);
	d.fresh = d.last_rx_ns != 0u && nowNs() - d.last_rx_ns < feedback_timeout_ns_;
	d.stop_latched = drive_stop_.isLatched();
	d.tx_failed = tx_failed_.load(std::memory_order_relaxed);
	return d;
}

bool UdpMaster::registerToMasterFactory()
{
	const bool registered = unistackbot_bus::registerMaster(
		"udp",
		[]() -> std::unique_ptr<MasterBase>
		{
			return std::make_unique<UdpMaster>();
		});
	return unistackbot_bus::registerBusConfigurator("udp", &configureUdpBoard) && registered;
}

} // namespace unistackbot_udp_board
