#include "sp_latest/spsc_exchange_buffer.hpp"
#include "ulog/ulog.hpp"
#include "unistackbot_bus/bus_health.hpp"
#include "unistackbot_bus/bus_thread.hpp"
#include "unistackbot_bus/drive_stop.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_protocol/protocol_factory.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_serial/termios_transport.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <system_error>
#include <thread>

namespace unistackbot_serial
{
namespace
{
constexpr std::uint64_t kNeverSeen = UINT64_MAX;

using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_bus::BusHealthSnapshot;
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using unistackbot_protocol::NodeFeedback;
using unistackbot_protocol::NodeMode;
using unistackbot_statemachine::NeutralState;
using unistackbot_statemachine::NodeSafety;

constexpr std::int64_t kNsPerSec = 1'000'000'000LL;
constexpr std::size_t kMaxRxChunksPerSlot = 16;
constexpr std::size_t kRxBurst = 8; // 单次排干帧数界 (实现常量, 非部署调优)

std::int64_t clockNowNs()
{
	timespec ts{};
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return static_cast<std::int64_t>(ts.tv_sec) * kNsPerSec + ts.tv_nsec;
}

void sleepUntilNs(std::int64_t target_ns)
{
	timespec ts{};
	ts.tv_sec = static_cast<time_t>(target_ns / kNsPerSec);
	ts.tv_nsec = static_cast<long>(target_ns % kNsPerSec);
	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
}

} // namespace

struct SerialMaster::Impl
{
	// ── 装配期 (start() 前注入 io, 之后只读; stop() 后 io 释放待重装配) ──
	MasterConfig config;
	std::unique_ptr<IoTransport> io;
	// 协议内芯 per-node (2026-10-21 组合模型: start 期按节点表经工厂自建;
	// vector = 数量运行期, 装配期 resize, 循环期只读——RT 零分配)
	std::vector<std::unique_ptr<unistackbot_protocol::ProtocolCore>> protocols;

	// ── 交换通道 (SpscExchangeBuffer: 装配期定容槽所有权交接; publish/取最新零锁零分配) ──
	// D1 FIX-4b: 槽所有权 CAS 交接 (无数据竞争)
	unistackbot_common::SpscExchangeBuffer<unistackbot_protocol::NodeCommand> command_channel;
	unistackbot_common::SpscExchangeBuffer<NodeSnapshot> state_channel;
	std::atomic<std::uint8_t> worst_state_cache{0}; // FIX-4b SPSC 归属修正: state() 独立聚合面
	std::uint64_t state_last_seq = 0;               // R2 契约 (2026-11-04 A批): takeState 新帧判断

	// ── 线程控制 ──
	std::thread cycle_thread;
	std::atomic<bool> stop_flag{false};
	// 代次取消在途恢复，截止序号和发布时间同时阻止陈旧目标复活。
	unistackbot_bus::DriveStop drive_stop;
	unistackbot_bus::BusHealthTracker health;
	std::uint64_t observed_stop_epoch = 0;
	std::uint64_t recovery_epoch = unistackbot_bus::DriveStop::kNoRequest;
	std::uint64_t invalidated_command_sequence = 0;
	std::uint64_t command_cutoff_ns = 0;
	// 意图请求闩锁 (per-node, 单原子状态 2026-10-21 审查 P2: 双旗交叉清除存在
	// 丢失窗口且每拍双 RMW; 0=无 1=enable 2=disable, 后写胜出): 跨线程置位,
	// 泵下拍转发给状态机 request_* (同线程, 守卫内建), 转发后清
	std::unique_ptr<std::atomic<std::uint64_t>[]> intent; // atomic 不可移动, 原生数组 (start 期 new[n])
	std::atomic<bool> started{false};

	// ── 循环态 (总线线程唯一写者; start() 复位) ──
	struct CycleState
	{
		Framer framer{unistackbot_protocol::FrameSpec{}};
		std::vector<NodeFeedback> feedback_frames;
		std::vector<std::unique_ptr<NodeSafety>> safety; // 状态机住总线线程 (零锁;
														// start 期经工厂自建, 循环期不换)
		std::vector<std::uint64_t> last_seen_cycle;
		std::vector<unistackbot_protocol::NodeCommand> last_sent;
		std::vector<std::uint64_t> last_rx_ns;
		std::vector<std::uint64_t> clear_sent_sequence;
		std::uint64_t cycle = 0;
		uint64_t last_cmd_seq = 0; // 读门控: command_channel.seq() 变化才全量 read (RT 纪律,
									// 全量读从每时隙降为每命令)
	} cycle_state;

	// ── 工作缓冲 (随 Impl 一次分配, 循环内只读写; RT 零构造零分配) ──
	struct WorkBuf
	{
		std::vector<unistackbot_protocol::NodeCommand> cmd; // 装配期 resize (start)
		unistackbot_protocol::NodeCommand slot_command;
		std::uint8_t tx_frame[64];
		std::uint8_t rx_chunk[256];
		ExtractedFrame rx_frames[kRxBurst];
		NodeFeedback decoded_feedback;
		std::vector<NodeSnapshot> snap; // 装配期 resize (start)
	} working_buffers;
};

SerialMaster::SerialMaster() : impl_(std::make_unique<Impl>())
{
	// 交换通道 init 移至 start() (装配期定容 = 节点数; 组合模型 R-a)。
	// SpscExchangeBuffer 首次发布前序号为 0，空闲指令由 resolveSlotCmd 选择。
}

SerialMaster::~SerialMaster()
{
	stop();
}

void SerialMaster::attachTransport(std::unique_ptr<IoTransport> io)
{
	if (!impl_->started.load() && impl_->cycle_thread.joinable() == false)
	{
		impl_->io = std::move(io);
	}
}

bool SerialMaster::start(const MasterConfig & config)
{
	for (const auto & node : config.nodes)
	{
		if (!node.validGains())
		{
			return false;
		}
	}
	// D1-R2: 重启复位新增观测面 (缓存聚合回 kUnknown / 已消费序号清零——
	// 上一轮的快照身份不得泄漏进新一轮)
	impl_->worst_state_cache.store(0, std::memory_order_relaxed); // kUnknown
	impl_->state_last_seq = 0;
	if (impl_->started.load())
	{
		return false;
	}
	if (!config.gpios.empty())
	{
		ULOG_ERROR("SerialMaster: GPIO dispatch is unsupported");
		return false;
	}
	if (config.execution_mode == unistackbot_bus::MasterExecutionMode::kExternalDriven)
	{
		ULOG_ERROR("SerialMaster: external_driven is unsupported for serial polling");
		return false;
	}
	if (!timing_.configure(config, timingCapabilities()))
	{
		return false;
	}
	// rate_hz 边界防护 (与 UdpMaster::start() 同口径): NaN/+Inf、非正值、超 1GHz
	// (period_ns 归零) 与 kNsPerSec/rate ≥ INT64_MAX (1e-12 级频率强转溢出) 装配期拒绝;
	// 节点数过多使整数时隙 slot_ns == 0 → 循环里 behind / slot_ns 除零, 同样拒绝。
	if (!std::isfinite(config.rate_hz) || !(config.rate_hz > 0.0) || config.nodes.empty() || config.rate_hz > static_cast<double>(kNsPerSec) ||
		static_cast<double>(kNsPerSec) / config.rate_hz >= static_cast<double>(INT64_MAX))
	{
		return false;
	}
	const std::int64_t period_ns = static_cast<std::int64_t>(kNsPerSec / config.rate_hz);
	if (period_ns <= 0 || period_ns / static_cast<std::int64_t>(config.nodes.size()) <= 0)
	{
		return false;
	}

	if (config.baudrate <= 0 || config.thread_priority < 0 || config.thread_priority > 99 || config.cpu_affinity < -1 || config.stale_cycles == 0)
	{
		return false;
	}
	impl_->config = config;
	resetCycleState();
	// ── 组合模型装配 (2026-10-21): 名字解析 (节点级覆写→段级回退→皆空拒) +
	// 五重校验 (名存在/ratio 语义/kind 交叉/族配对/状态机存在) + 双工厂 per-node
	// 构建 + 失败清理 + 诊断带节点索引; 校验先于 io open (配置错误不碰硬件)。
	// 逻辑私有于本主站——提炼共享挂起, 触发器 = CanMaster 落地 (最小集纪律:
	// 第二个消费者出现才动, bus 包保持纯契约)。
	const std::size_t n = config.nodes.size();
	impl_->protocols.clear(); // unique_ptr vector: resize/clear 语义 (fill-assign 不可拷贝)
	impl_->protocols.resize(n);
	impl_->cycle_state.safety.clear();
	impl_->cycle_state.safety.resize(n);
	impl_->cycle_state.feedback_frames.assign(n, NodeFeedback{});
	impl_->cycle_state.last_seen_cycle.assign(n, kNeverSeen);
	impl_->cycle_state.last_rx_ns.assign(n, 0);
	impl_->cycle_state.clear_sent_sequence.assign(n, unistackbot_bus::DriveStop::kNoRequest);
	impl_->cycle_state.last_sent.assign(n, {});
	impl_->working_buffers.cmd.assign(n, unistackbot_protocol::NodeCommand{});
	impl_->working_buffers.snap.assign(n, NodeSnapshot{});
	// Preserve C++17 default initialization. Each atomic is explicitly stored before polling.
	impl_->intent = std::make_unique<std::atomic<std::uint64_t>[]>(n);
	const auto failCleanup = [this, n]()
	{
		for (std::size_t k = 0; k < n; ++k)
		{
			impl_->protocols[k].reset();
			impl_->cycle_state.safety[k].reset();
		}
	};
	// 重复 id 检查 (拓扑一致性, 2026-10-21 审查补: 重复 id 下 findNode 首中,
	// 第二节点静默不可达无诊断——装配期拒绝)
	for (std::size_t i = 1; i < config.nodes.size(); ++i)
	{
		for (std::size_t j = 0; j < i; ++j)
		{
			if (config.nodes[i].id == config.nodes[j].id)
			{
				ULOG_ERROR("SerialMaster: 节点 #%zu 与 #%zu id 重复 (0x%02X)", i, j, config.nodes[i].id);
				return false;
			}
		}
	}
	for (std::size_t i = 0; i < n; ++i)
	{
		const unistackbot_bus::NodeSpec & spec = config.nodes[i];
		const std::string protocol_name = !spec.protocol.empty() ? spec.protocol : config.protocol;
		const std::string statemachine_name = !spec.statemachine.empty() ? spec.statemachine : config.statemachine;
		if (protocol_name.empty())
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 缺协议名 (节点级与段级皆空, 无默认纪律)", i, spec.id);
			return false;
		}
		impl_->protocols[i] = unistackbot_protocol::createProtocolCore(protocol_name);
		if (impl_->protocols[i] == nullptr)
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 未知协议 '%s'; 可选项如下", i, spec.id, protocol_name.c_str());
			for (const auto & available : unistackbot_protocol::availableProtocolCores())
			{
				ULOG_ERROR("SerialMaster: 可选项 %s", available.c_str());
			}
			failCleanup();
			return false;
		}
		if (!impl_->protocols[i]->isRatioValid(spec.ratio))
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) ratio=%g 不符协议 '%s' 语义 (dm=恒1.0/unitree=>0)", i, spec.id, spec.ratio, protocol_name.c_str());
			failCleanup();
			return false;
		}
		if (!impl_->protocols[i]->isNodeIdValid(spec.id))
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 超出协议 '%s' id 域", i, spec.id, protocol_name.c_str());
			failCleanup();
			return false;
		}
		const auto kind = impl_->protocols[i]->kind();
		if (kind != unistackbot_protocol::ProtocolKind::kActuator)
		{
			ULOG_ERROR(
				"SerialMaster: node #%zu (id 0x%02X) protocol '%s': %s dispatch is unsupported", i, spec.id, protocol_name.c_str(),
				kind == unistackbot_protocol::ProtocolKind::kGpio ? "GPIO" : "sensor");
			failCleanup();
			return false;
		}
		if (statemachine_name.empty())
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 协议 '%s' 为执行器, 缺状态机名 (两级皆空); 可选项如下", i, spec.id, protocol_name.c_str());
			for (const auto & available : unistackbot_statemachine::availableNodeSafetyMachines())
			{
				ULOG_ERROR("SerialMaster: 可选项 %s", available.c_str());
			}
			failCleanup();
			return false;
		}
		// 族校验 (key 去数字尾缀得族名): 拦 "unitree_im 协议 + dm 状态机" 跨族
		// 混搭 (语义杂交机故障检测全错); 族内档位混搭 (dm4340/dm4310) 合法
		const auto family = [](const std::string & key)
		{
			std::size_t end = key.size();
			while (end > 0 && key[end - 1] >= '0' && key[end - 1] <= '9')
			{
				--end;
			}
			return key.substr(0, end);
		};
		if (family(statemachine_name) != family(protocol_name))
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 状态机 '%s' 与协议 '%s' 跨族混搭", i, spec.id, statemachine_name.c_str(), protocol_name.c_str());
			failCleanup();
			return false;
		}
		impl_->cycle_state.safety[i] = unistackbot_statemachine::createNodeSafety(statemachine_name);
		if (impl_->cycle_state.safety[i] == nullptr)
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X) 未知安全状态机 '%s'; 可选项如下", i, spec.id, statemachine_name.c_str());
			for (const auto & available : unistackbot_statemachine::availableNodeSafetyMachines())
			{
				ULOG_ERROR("SerialMaster: 可选项 %s", available.c_str());
			}
			failCleanup();
			return false;
		}
	}
	// 段级同族校验 (2026-10-21 二轮审查: 族校验原为 per-node, unitree 段加 dm 节点
	// 全 gate 通过但 Framer/proto[0] 结构性服务不了——节点静默 kUnknown 无诊断)。
	// 串口段 = 单协议族 (混族属 CAN 帧头路由的形态, 触发器=CanMaster)
	const auto familyOf = [](const std::string & key)
	{
		std::size_t end = key.size();
		while (end > 0 && key[end - 1] >= '0' && key[end - 1] <= '9')
		{
			--end;
		}
		return key.substr(0, end);
	};
	for (std::size_t i = 1; i < config.nodes.size(); ++i)
	{
		const std::string pi = !config.nodes[i].protocol.empty() ? config.nodes[i].protocol : config.protocol;
		if (familyOf(pi) != familyOf(!config.nodes[0].protocol.empty() ? config.nodes[0].protocol : config.protocol))
		{
			ULOG_ERROR("SerialMaster: 节点 #%zu (id 0x%02X, 协议 '%s') 与节点 #0 跨族——串口段须单协议族", i, config.nodes[i].id, pi.c_str());
			failCleanup();
			return false;
		}
	}
	// 交换通道装配期定容 (方案 R-a: 节点数=容量; 序号 0 表示尚未发布)
	impl_->command_channel.init(n, unistackbot_protocol::NodeCommand{});
	impl_->state_channel.init(n, NodeSnapshot{});
	// 串口可帧化校验 (2026-10-21 审查 P1): 帧头 0x00/0x00 = 协议无帧头 (CAN 形态,
	// 如 dm_motor)——Framer 将以字节流中任意 00 00 对同步解噪声, 串口段必须拒绝
	const auto spec = impl_->protocols[0]->frameSpec();
	if (spec.header0 == 0 && spec.header1 == 0)
	{
		ULOG_ERROR("SerialMaster: 段级协议帧头为 0x00/0x00 (无帧头, CAN 形态) —— 串口不可帧化, 该协议走 CAN 主站");
		for (std::size_t i = 0; i < n; ++i)
		{
			impl_->protocols[i].reset();
			impl_->cycle_state.safety[i].reset();
		}
		return false;
	}
	impl_->cycle_state.framer = Framer{spec};
	if (impl_->io == nullptr)
	{
		std::string err;
		impl_->io = TermiosTransport::open(config.endpoint, config.baudrate, err);
		if (impl_->io == nullptr)
		{
			ULOG_ERROR("SerialMaster: 打开 %s 失败: %s", config.endpoint.c_str(), err.c_str());
			return false;
		}
	}
	impl_->stop_flag.store(false);
	impl_->drive_stop.reset();
	impl_->health.reset();
	impl_->observed_stop_epoch = 0;
	impl_->recovery_epoch = unistackbot_bus::DriveStop::kNoRequest;
	impl_->invalidated_command_sequence = 0;
	impl_->command_cutoff_ns = 0;
	for (std::size_t k = 0; k < n; ++k)
	{
		impl_->intent[k].store(0);
	}
	try
	{
		impl_->cycle_thread = std::thread(
			[this]
			{
				busLoopMain();
			});
	}
	catch (const std::system_error & e)
	{
		ULOG_ERROR("SerialMaster: 总线线程创建失败: %s", e.what());
		return false;
	}
	impl_->started.store(true);
	running_.store(true);
	return true;
}

void SerialMaster::busLoopMain()
{
	unistackbot_bus::applyBusThread(impl_->config.cpu_affinity, impl_->config.thread_priority, "serial_bus");

	const std::int64_t period_ns = static_cast<std::int64_t>(kNsPerSec / impl_->config.rate_hz);
	timing_.reset(period_ns);
	const std::int64_t slot_ns = period_ns / static_cast<std::int64_t>(impl_->config.nodes.size());
	const std::size_t n = impl_->config.nodes.size();
	std::int64_t base = clockNowNs() + period_ns;

	while (!impl_->stop_flag.load())
	{
		const std::uint64_t stop_epoch = impl_->drive_stop.epoch();
		if (stop_epoch != impl_->observed_stop_epoch)
		{
			impl_->observed_stop_epoch = stop_epoch;
			impl_->recovery_epoch = unistackbot_bus::DriveStop::kNoRequest;
			impl_->invalidated_command_sequence = impl_->command_channel.seq();
			std::fill(impl_->cycle_state.clear_sent_sequence.begin(), impl_->cycle_state.clear_sent_sequence.end(), unistackbot_bus::DriveStop::kNoRequest);
			for (auto & safety : impl_->cycle_state.safety)
			{
				safety->clearRequests();
				safety->acknowledgeFaultClear();
			}
		}
		const std::uint64_t clear_epoch = impl_->drive_stop.takeClear();
		if (clear_epoch == stop_epoch)
		{
			impl_->recovery_epoch = clear_epoch;
			for (auto & safety : impl_->cycle_state.safety)
			{
				safety->requestFaultClear();
			}
		}
		if (impl_->recovery_epoch == stop_epoch)
		{
			const bool any_fault = std::any_of(
				impl_->cycle_state.safety.begin(), impl_->cycle_state.safety.end(),
				[](const auto & safety)
				{
					return safety && safety->state() == NeutralState::kFault;
				});
			if (!any_fault)
			{
				impl_->invalidated_command_sequence = impl_->command_channel.seq();
				// seq() 只是轮询提示；发布中的帧可能在序号可见前已交换。
				impl_->command_cutoff_ns = clockNowNs();
				impl_->drive_stop.recover(stop_epoch);
				impl_->recovery_epoch = unistackbot_bus::DriveStop::kNoRequest;
			}
		}

		if (!impl_->drive_stop.isLatched())
		{
			for (std::size_t k = 0; k < n; ++k)
			{
				std::uint64_t pending = impl_->intent[k].load();
				const std::uint64_t intent = unistackbot_bus::DriveStop::intentValue(pending, stop_epoch);
				if (intent == 0)
				{
					continue;
				}
				const NeutralState node_state = impl_->cycle_state.safety[k]->state();
				// FAULT 入口失效 enable 意图 (2026-10-21 二轮审查: FAULT 期点击的 enable
				// 若存活到 clearFault 回 READY 会自动复电——"维护后惊喜上电"危害;
				// 状态机自身故障入口已撤 enable_requested_, 泵侧闩锁同语义对齐); 重新使能须
				// 故障清除后显式再点
				if (intent == 1 && node_state == NeutralState::kFault)
				{
					(void)impl_->intent[k].compare_exchange_strong(pending, 0);
					continue;
				}
				if (intent == 1)
				{
					if (node_state == NeutralState::kReady)
					{
						impl_->cycle_state.safety[k]->requestEnable();
						(void)impl_->intent[k].compare_exchange_strong(pending, 0);
					}
				}
				else if (node_state != NeutralState::kUnknown)
				{
					impl_->cycle_state.safety[k]->requestDisable();
					(void)impl_->intent[k].compare_exchange_strong(pending, 0);
				}
			}
		}

		for (std::size_t k = 0; k < n && !impl_->stop_flag.load(); ++k)
		{
			std::int64_t target = base + static_cast<std::int64_t>(k) * period_ns / static_cast<std::int64_t>(n);
			// ── 追帧跳过纪律: 逾期超一个时隙即跳未来, 绝不补发 ──
			const std::int64_t now = clockNowNs();
			const std::int64_t behind = now - target;
			if (behind > slot_ns)
			{
				const std::uint64_t skip = static_cast<std::uint64_t>(behind / slot_ns) + 1;
				target += static_cast<std::int64_t>(skip) * slot_ns;
				timing_.skip(skip);
				impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, now);
				telemetry_.skipped_slots.fetch_add(skip, std::memory_order_relaxed);
			}
			sleepUntilNs(target);
			runSlot(k);
		}
		timing_.finish();
		base += period_ns;
		++impl_->cycle_state.cycle;
		publishSnapshot();
	}
}

void SerialMaster::runSlot(std::size_t k)
{
	resolveSlotCmd(k);

	const std::size_t frame_length = impl_->protocols[k]->encode(
		impl_->working_buffers.tx_frame, sizeof(impl_->working_buffers.tx_frame), impl_->working_buffers.slot_command, impl_->config.nodes[k].id, impl_->config.nodes[k].ratio);
	if (frame_length == 0)
	{
		// encode 拒收 (非有限输入等): 计 tx_failed 但**不 return**——反馈排空与状态机
		// 更新必须继续 (2026-10-21 审查 P0: 早退曾饿死安全机, 总线"看着活着")
		telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
	}
	else
	{
		timing_.tx(clockNowNs(), impl_->cycle_state.last_cmd_seq, cmd_publish_ns_);
		const ssize_t written = impl_->io->write(impl_->working_buffers.tx_frame, frame_length);
		if (written == static_cast<ssize_t>(frame_length))
		{
			if (impl_->working_buffers.slot_command.mode != unistackbot_protocol::NodeMode::kClear)
			{
				impl_->cycle_state.last_sent[k] = impl_->working_buffers.slot_command;
			}
			else
			{
				impl_->cycle_state.clear_sent_sequence[k] = impl_->working_buffers.snap[k].sequence;
			}
			telemetry_.tx_frames.fetch_add(1, std::memory_order_relaxed);
		}
		else
		{
			recordTransportError(written < 0 ? errno : 0);
			telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
		}
	}

	drainAndDecode();

	if (impl_->cycle_state.last_seen_cycle[k] == kNeverSeen || impl_->cycle_state.cycle - impl_->cycle_state.last_seen_cycle[k] > impl_->config.stale_cycles)
	{
		return;
	}

	// 状态机更新: 用刚收到的反馈推进 NodeSafety (零延迟——同线程零交接)
	NodeSafety & ns = *impl_->cycle_state.safety[k];
	ns.update(impl_->cycle_state.feedback_frames[k]);
	// 清故障握手确认: 请求在挂 + 反馈已干净 → confirm (FAULT → READY, 守卫内建)
	if (ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch() && impl_->working_buffers.snap[k].sequence > impl_->cycle_state.clear_sent_sequence[k] &&
		ns.lastFeedback().error_raw == 0u)
	{
		ns.confirmFaultCleared();
	}
}

void SerialMaster::resolveSlotCmd(std::size_t k)
{
	NodeSafety & ns = *impl_->cycle_state.safety[k];

	// ⓪-top 急停压一切 (2026-10-21 二轮审查: 原 ② 位序使 pending 意图/清故障帧
	// 在 e-stop 期间照发——使能帧在急停中重新上电, 违 "急停=原子旗全段立即" 契约)
	if (impl_->drive_stop.isLatched() && !(ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch()))
	{
		impl_->working_buffers.slot_command = ns.safetyStopCommand();
		return;
	}

	// ⓪ 清故障请求挂起 → 发协议清帧 (unitree: mode 6 + tor 魔数, codec 强制)
	if (ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch())
	{
		impl_->working_buffers.slot_command = unistackbot_protocol::NodeCommand{};
		impl_->working_buffers.slot_command.mode = NodeMode::kClear;
		impl_->working_buffers.slot_command.watchdog_enable = true;
		return;
	}

	// ① 安全状态机优先: 使能/断使能请求 → 生成安全命令。请求生命周期机器自持
	//    (确认即清) —— CiA402 的使能是多步链, 请求须活到链走完, 泵不代清
	//    (单帧协议如 unitree 的机器也在 update 确认时自清, 行为不变)。
	if (ns.isEnableRequested())
	{
		impl_->working_buffers.slot_command = ns.enableCommand();
		return;
	}
	if (ns.isDisableRequested())
	{
		impl_->working_buffers.slot_command = ns.disableCommand();
		return;
	}

	// ② 正常命令流: 读门控 (seq 轮询零拷贝, 变化才全量 read——全量读从
	// 每时隙降为每命令, RT 纪律)。**命令流未开始** (frameKind==kNone, SpscExchangeBuffer
	// 原生判据——seq 基线竞态与重启丢保持两坑根治: 首命令无论早于/晚于线程启动
	// 一律判 live; stop/start 重启后通道保留 seq 仍 live = 最后命令保持语义回归)
	// = 安全怠速, 帧形态取 idleCommand (协议驻留形态; 达妙=锚定阻尼 MIT 维持
	// 使能与保持力, 堵 enable→idle 失能→命令全忽略链)
	if (impl_->command_channel.seq() != impl_->cycle_state.last_cmd_seq)
	{
		uint64_t received_sequence = 0;
		if (impl_->command_channel.read(impl_->working_buffers.cmd.data(), impl_->working_buffers.cmd.size(), received_sequence, &cmd_publish_ns_))
		{
			impl_->cycle_state.last_cmd_seq = received_sequence;
		}
	}
	if (impl_->cycle_state.last_cmd_seq <= impl_->invalidated_command_sequence || cmd_publish_ns_ <= impl_->command_cutoff_ns ||
		impl_->command_channel.frameKind(impl_->cycle_state.last_cmd_seq) != impl_->command_channel.FrameKind::kLive)
	{
		impl_->working_buffers.slot_command = ns.idleCommand();
		return;
	}
	const auto & node = impl_->config.nodes[k];
	const auto & candidate = impl_->working_buffers.cmd[k];
	const bool invalid = !node.acceptsGains(candidate.kp, candidate.kd);
	if (invalid)
	{
		telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
	}
	if (timing_.expired(clockNowNs(), cmd_publish_ns_) || invalid)
	{
		impl_->working_buffers.slot_command = impl_->cycle_state.last_sent[k];
		if (impl_->working_buffers.slot_command.mode != unistackbot_protocol::NodeMode::kRun)
		{
			impl_->working_buffers.slot_command = ns.idleCommand();
		}
		impl_->working_buffers.slot_command.speed = impl_->working_buffers.slot_command.tau = 0.0;
		if (invalid || node.dynamic_gains)
		{
			impl_->working_buffers.slot_command.kp = node.default_kp;
			impl_->working_buffers.slot_command.kd = node.default_kd;
		}
	}
	else
	{
		impl_->working_buffers.slot_command = impl_->working_buffers.cmd[k];
	}
}

void SerialMaster::recordTransportError(int error)
{
	const bool link_down = error == ENODEV || error == EIO || error == EBADF;
	const auto severity = link_down ? BusFaultSeverity::kFatal : BusFaultSeverity::kDegraded;
	const auto category = link_down ? BusErrorCategory::kLinkDown : BusErrorCategory::kTransportError;
	impl_->health.recordError(severity, category, error, clockNowNs());
}

void SerialMaster::drainAndDecode()
{
	for (std::size_t chunk = 0; chunk < kMaxRxChunksPerSlot; ++chunk)
	{
		const ssize_t received_bytes = impl_->io->read(impl_->working_buffers.rx_chunk, sizeof(impl_->working_buffers.rx_chunk));
		if (received_bytes <= 0)
		{
			if (received_bytes < 0)
			{
				recordTransportError(errno);
			}
			return;
		}
		bool discarded_bytes = false;
		const std::size_t produced =
			impl_->cycle_state.framer.push(impl_->working_buffers.rx_chunk, static_cast<std::size_t>(received_bytes), impl_->working_buffers.rx_frames, kRxBurst, &discarded_bytes);
		if (discarded_bytes)
		{
			impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kProtocolError, 0, clockNowNs());
		}
		for (std::size_t f = 0; f < produced; ++f)
		{
			classifyFrame(impl_->working_buffers.rx_frames[f]);
		}
		if (static_cast<std::size_t>(received_bytes) < sizeof(impl_->working_buffers.rx_chunk))
		{
			return;
		}
	}
	impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, clockNowNs());
}

void SerialMaster::classifyFrame(const ExtractedFrame & frame)
{
	if (!impl_->protocols[0]->decode(frame.bytes, frame.len, impl_->working_buffers.decoded_feedback, impl_->config.nodes[0].ratio)) // 探路取 node_id 定槽 (契约: id 解码不依赖 ratio)
	{
		impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kProtocolError, 0, clockNowNs());
		telemetry_.rx_rejected.fetch_add(1, std::memory_order_relaxed);
		return;
	}
	const std::size_t i = findNode(impl_->working_buffers.decoded_feedback.node_id);
	if (i == impl_->config.nodes.size())
	{
		telemetry_.rx_nofit.fetch_add(1, std::memory_order_relaxed);
		return;
	}
	// Only a successful decode with the actual node's protocol can renew health.
	if (!impl_->protocols[i]->decode(frame.bytes, frame.len, impl_->working_buffers.decoded_feedback, impl_->config.nodes[i].ratio))
	{
		impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kProtocolError, 0, clockNowNs());
		telemetry_.rx_rejected.fetch_add(1, std::memory_order_relaxed);
		return;
	}
	impl_->cycle_state.feedback_frames[i] = impl_->working_buffers.decoded_feedback;
	impl_->cycle_state.last_seen_cycle[i] = impl_->cycle_state.cycle;
	++impl_->working_buffers.snap[i].sequence;
	impl_->cycle_state.last_rx_ns[i] = static_cast<std::uint64_t>(clockNowNs());
	telemetry_.rx_frames.fetch_add(1, std::memory_order_relaxed);
}

std::size_t SerialMaster::findNode(std::uint8_t node_id) const
{
	for (std::size_t i = 0; i < impl_->config.nodes.size(); ++i)
	{
		if (impl_->config.nodes[i].id == node_id)
		{
			return i;
		}
	}
	return impl_->config.nodes.size();
}

void SerialMaster::publishSnapshot()
{
	const std::size_t n = impl_->config.nodes.size();
	for (std::size_t i = 0; i < n; ++i)
	{
		auto & sample = impl_->working_buffers.snap[i];
		const bool fresh = impl_->cycle_state.last_seen_cycle[i] != kNeverSeen && impl_->cycle_state.last_rx_ns[i] != 0 &&
			impl_->cycle_state.cycle - impl_->cycle_state.last_seen_cycle[i] <= impl_->config.stale_cycles;
		sample.feedback = impl_->cycle_state.feedback_frames[i];
		sample.stamp_ns = impl_->cycle_state.last_rx_ns[i];
		sample.valid = fresh;
		sample.state = fresh ? impl_->cycle_state.safety[i]->state() : NeutralState::kUnknown;
	}
	impl_->state_channel.publish(impl_->working_buffers.snap);
	{ // FIX-4b: 聚合粗态独立原子面 (state() 消费; 完整帧仅 takeState 单读者)。
		// D1-R2 修: 恢复原实现三层规则 (kFault > kQuickStop > kUnknown > 首节点态)——
		// 丢 kUnknown 层会让 [Ready, Unknown] 返回 Ready, 掩盖失鲜节点。
		NeutralState agg = NeutralState::kReady;
		bool any = false;
		for (const auto & s : impl_->working_buffers.snap)
		{
			const NeutralState node_state = s.state;
			if (!any)
			{
				agg = node_state;
				any = true;
				continue;
			}
			if (node_state == NeutralState::kFault || (node_state == NeutralState::kQuickStop && agg != NeutralState::kFault) ||
				(node_state == NeutralState::kUnknown && agg != NeutralState::kFault && agg != NeutralState::kQuickStop))
			{
				agg = node_state;
			}
		}
		impl_->worst_state_cache.store(static_cast<std::uint8_t>(any ? agg : NeutralState::kUnknown), std::memory_order_release);
	}
}

void SerialMaster::resetCycleState()
{
	// 成员级复位 (CycleState 含 vector<unique_ptr>, 整体值赋已 deleted) ——
	// POD 部分置零, 资源 vector 由 start() 装配段显式 assign/清理
	impl_->cycle_state.framer = Framer{unistackbot_protocol::FrameSpec{}};
	impl_->cycle_state.feedback_frames.clear();
	impl_->cycle_state.safety.clear();
	impl_->cycle_state.last_seen_cycle.clear();
	impl_->cycle_state.last_rx_ns.clear();
	impl_->cycle_state.cycle = 0;
	impl_->cycle_state.last_cmd_seq = 0;
}

void SerialMaster::stop()
{
	if (!impl_->started.exchange(false))
	{
		return;
	}
	impl_->stop_flag.store(true);
	if (impl_->cycle_thread.joinable())
	{
		impl_->cycle_thread.join();
	}
	running_.store(false);
	if (impl_->io)
	{
		impl_->io->close();
		impl_->io.reset();
	}
}

void SerialMaster::publishCommand(const unistackbot_protocol::NodeCommand * cmds, std::size_t n)
{
	impl_->command_channel.publish(cmds, n);
}

bool SerialMaster::takeState(std::vector<NodeSnapshot> & out)
{
	// R2 契约: true = 自本调用方上次取到后有新发布——同一快照重读返回 false。
	// FIX-4b: SpscExchangeBuffer::read 失败=未发布/竞争重试尽, 不触碰 dst (保持旧值)。
	uint64_t seq = 0;
	if (!impl_->state_channel.read(out.data(), out.size(), seq))
	{
		return false;
	}
	if (seq == impl_->state_last_seq)
	{
		return false;
	}
	impl_->state_last_seq = seq;
	return true;
}

void SerialMaster::quickStop()
{
	impl_->drive_stop.latch();
}

BusHealthSnapshot SerialMaster::busHealth() const
{
	auto snapshot = impl_->health.snapshot();
	// Read the authoritative latch even when no pump cycle has run since quickStop().
	snapshot.stop_latched = impl_->drive_stop.isLatched();
	return snapshot;
}

void SerialMaster::enable(std::uint8_t node_id)
{
	for (std::size_t k = 0; k < impl_->config.nodes.size(); ++k)
	{
		if (impl_->config.nodes[k].id == node_id)
		{
			impl_->drive_stop.postIntent(impl_->intent[k], 1);
			return;
		}
	}
}

void SerialMaster::disable(std::uint8_t node_id)
{
	for (std::size_t k = 0; k < impl_->config.nodes.size(); ++k)
	{
		if (impl_->config.nodes[k].id == node_id)
		{
			impl_->drive_stop.postIntent(impl_->intent[k], 2);
			return;
		}
	}
}

void SerialMaster::clearFault()
{
	impl_->drive_stop.requestClear();
}

NeutralState SerialMaster::state() const
{
	// FIX-4b: state() 读泵发布的原子聚合 (worst-of)——不再读 state_channel (SPSC 单读者=takeState)
	return static_cast<NeutralState>(impl_->worst_state_cache.load(std::memory_order_acquire));
}

bool registerToMasterFactory()
{
	return unistackbot_bus::registerMaster(
		"serial",
		[]() -> std::unique_ptr<unistackbot_bus::MasterBase>
		{
			return std::make_unique<SerialMaster>();
		});
}

} // namespace unistackbot_serial
