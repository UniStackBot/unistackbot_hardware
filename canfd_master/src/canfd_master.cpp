#include "sp_latest/spsc_exchange_buffer.hpp"
#include "ulog/ulog.hpp"
#include "unistackbot_bus/bus_health.hpp"
#include "unistackbot_bus/bus_thread.hpp"
#include "unistackbot_bus/drive_stop.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_canfd/canfd_master.hpp"
#include "unistackbot_protocol/protocol_factory.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_bus::BusHealthSnapshot;
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_bus::NodeSpec;
using unistackbot_common::SpscExchangeBuffer;
using unistackbot_protocol::createProtocolCore;
using unistackbot_protocol::NodeCommand;
using unistackbot_protocol::NodeFeedback;
using unistackbot_protocol::NodeMode;
using unistackbot_protocol::ProtocolCore;
using unistackbot_statemachine::createNodeSafety;
using unistackbot_statemachine::NeutralState;
using unistackbot_statemachine::NodeSafety;

namespace
{
constexpr std::int64_t kNsPerSec = 1000000000;
constexpr std::size_t kMaxCanData = 64; // CAN FD 数据段上限 (frame_len 分型界: ≤8 经典)
/*
"从未收到过反馈"哨兵 (2026-10-28 台架实测抓的 P0): 默认 fb 的 err=0 是占位不是
真帧——喂给状态机会把 kUnknown 提前推到 kReady, 随后 idle 以默认零位锚定 MIT
发给仍处使能态的电机 = 向零位猛拉。未见过真帧前不推进状态机、idle 走
safety_stop 的 kUnknown 分支 (回退失能帧, DmSafety 设计本意)
*/
constexpr std::uint64_t kNeverSeen = UINT64_MAX;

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

/*
socket 装配 (设计 §2 五选项; 独立函数 = 无 goto 的显式错误流)。
返回 fd (≥0) 或 -1 (err 已填)。链路参数 (bitrate/restart-ms/txqueuelen)
由外部脚本装配 (P7)——本函数只开 socket 不碰链路。
*/
[[nodiscard]] int openCanSocket(const MasterConfig & config, std::string & err)
{
	const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
	if (fd < 0)
	{
		err = std::string("socket(PF_CAN): ") + std::strerror(errno);
		return -1;
	}
	int on = 1;
	// ① FD 帧使能 (双模: 经典帧不受影响; canfd_frame 收发需此开关)
	if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof(on)) < 0)
	{
		err = std::string("CAN_RAW_FD_FRAMES: ") + std::strerror(errno);
		::close(fd);
		return -1;
	}
	/*
② 内核层过滤: 每节点 recv_id 精确匹配 (排除 EFF/RTR 帧, 杂帧不进用户态) +
	错误帧 (CAN_ERR_FLAG 须同时置 can_id 与 can_mask, 设计 §4 订阅注意①)
	*/
	{
		std::vector<can_filter> filters;
		filters.reserve(config.nodes.size() + 1);
		for (const NodeSpec & s : config.nodes)
		{
			filters.push_back(can_filter{s.can_recv_id, CAN_EFF_FLAG | CAN_RTR_FLAG | 0x7FFu});
		}
		if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), filters.size() * sizeof(can_filter)) < 0)
		{
			err = std::string("CAN_RAW_FILTER: ") + std::strerror(errno);
			::close(fd);
			return -1;
		}
	}
	// ④ 错误帧订阅走 CAN_RAW_ERR_FILTER (2026-10-28 审核修: 原经 CAN_RAW_FILTER
	// 的 CAN_ERR_FLAG 条目不投递——内核只按 err_mask 生成错误帧, BUSOFF/RESTARTED
	// 全链死。设计 §2④ 本来就是这么写的)
	{
		can_err_mask_t error_mask = CAN_ERR_MASK; // 全九类 (第一版策略: 计数记账)
		if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &error_mask, sizeof(error_mask)) < 0)
		{
			err = std::string("CAN_RAW_ERR_FILTER: ") + std::strerror(errno);
			::close(fd);
			return -1;
		}
	}
	// ③ 收帧内核时间戳 (SO_TIMESTAMPNS → recvmsg cmsg; P5: 必须 recvmsg, read 拿不到)
	if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) < 0)
	{
		err = std::string("SO_TIMESTAMPNS: ") + std::strerror(errno);
		::close(fd);
		return -1;
	}
	// ⑤ 非阻塞 (RX 无条件非阻塞——设计 §2: 阻塞等帧 = 从站死你卡死)
	{
		int non_blocking = 1;
		if (ioctl(fd, FIONBIO, &non_blocking) < 0)
		{
			err = std::string("FIONBIO: ") + std::strerror(errno);
			::close(fd);
			return -1;
		}
	}
	// bind (接口不存在 = ifindex 0, fail-fast)
	sockaddr_can addr{};
	addr.can_family = AF_CAN;
	addr.can_ifindex = static_cast<int>(if_nametoindex(config.endpoint.c_str()));
	if (addr.can_ifindex == 0)
	{
		err = "接口 '" + config.endpoint + "' 不存在 (ip link show; 链路装配见台架脚本)";
		::close(fd);
		return -1;
	}
	if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
	{
		err = std::string("bind(") + config.endpoint + "): " + std::strerror(errno);
		::close(fd);
		return -1;
	}
	return fd;
}
} // namespace

namespace unistackbot_canfd
{

struct CanFdMaster::Impl
{
	MasterConfig config;

	// ── socket (单线程独占: 泵线程 read/write 同 fd, 零跨线程交接) ──
	int socket_fd = -1;

	// ── 组合模型 per-node (start 期经工厂自建; 循环期只读, RT 零分配) ──
	std::vector<std::unique_ptr<ProtocolCore>> protocols;
	std::vector<std::unique_ptr<NodeSafety>> safety;
	// CAN ID 分发表: recv_id → 节点槽 (装配期校验唯一; 线性扫 n≤~16)
	[[nodiscard]] std::size_t findNodeByRecvId(std::uint32_t can_id) const
	{
		for (std::size_t i = 0; i < config.nodes.size(); ++i)
		{
			if (config.nodes[i].can_recv_id == can_id)
			{
				return i;
			}
		}
		return config.nodes.size();
	}

	// ── 交换通道 (SpscExchangeBuffer: 装配期定容, 零锁零等待) ──
	SpscExchangeBuffer<NodeCommand> command_channel;
	// D1 FIX-4b: 槽所有权 CAS 交接 + state() 独立聚合面 (SPSC 归属修正)
	SpscExchangeBuffer<NodeSnapshot> state_channel;
	std::atomic<std::uint8_t> worst_state_cache{0};
	std::uint64_t state_last_seq = 0; // R2 契约 (2026-11-04 A批): takeState 新帧判断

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
	std::unique_ptr<std::atomic<std::uint64_t>[]> intent; // 0=无 1=enable 2=disable
	std::atomic<bool> started{false};
	bool recovered_this_cycle = false;
	std::uint64_t direct_sequence = 0;
	bool bus_off = false; // BUSOFF 急停旗/RESTARTED 恢复 (总线线程唯一写者)

	// ── 循环态 (总线线程唯一写者; start() 复位) ──
	std::vector<NodeFeedback> feedback_frames;
	std::vector<std::uint64_t> last_seen_cycle;
	std::vector<unistackbot_protocol::NodeCommand> last_sent;
	std::vector<std::uint64_t> last_rx_ns;
	std::vector<std::uint64_t> clear_sent_sequence;
	std::uint64_t cycle = 0;
	std::uint64_t last_cmd_seq = 0; // 读门控: seq 变化才全量 read (RT 纪律)

	// ── 工作缓冲 (随 Impl 一次分配; 循环内零构造零分配) ──
	std::vector<NodeCommand> commands; // 装配期 resize
	NodeCommand slot_command;
	std::uint8_t tx_payload[kMaxCanData];
	NodeFeedback decoded_feedback;
	std::vector<NodeSnapshot> snap; // 装配期 resize
	// recvmsg 工作件 (栈复用成员化: 循环内零构造)
	std::uint8_t rx_frame_storage[72]; // canfd_frame 全尺寸 (16B 经典为其前缀, 按返回长度分型)
	char rx_control[64];               // CMSG_SPACE(timespec) 上界
};

CanFdMaster::CanFdMaster() : impl_(std::make_unique<Impl>())
{
}

CanFdMaster::~CanFdMaster()
{
	stop();
}

// ───────────────────────── start: 装配 + 校验 ─────────────────────────

unistackbot_bus::MasterTimingCapabilities CanFdMaster::timingCapabilities() const
{
	unistackbot_bus::MasterTimingCapabilities capabilities;
	capabilities.supports_external_driven = true;
	return capabilities;
}

bool CanFdMaster::start(const MasterConfig & config)
{
	for (const auto & node : config.nodes)
	{
		if (!node.validGains())
		{
			return false;
		}
	}
	// D1-R2: 重启复位新增观测面
	impl_->worst_state_cache.store(0, std::memory_order_relaxed);
	impl_->state_last_seq = 0;
	if (impl_->started.load())
	{
		return false;
	}
	if (!config.gpios.empty())
	{
		ULOG_ERROR("CanFdMaster: GPIO dispatch is unsupported");
		return false;
	}
	if (!timing_.configure(config, timingCapabilities()))
	{
		return false;
	}
	// rate_hz 边界防护 (与 UdpMaster::start() 同口径): NaN/+Inf、非正值、空端点、
	// 超 1GHz (period_ns 归零) 与 kNsPerSec/rate ≥ INT64_MAX (极低频强转溢出) 装配期拒绝。
	if (!std::isfinite(config.rate_hz) || !(config.rate_hz > 0.0) || config.nodes.empty() || config.endpoint.empty() || config.rate_hz > static_cast<double>(kNsPerSec) ||
		static_cast<double>(kNsPerSec) / config.rate_hz >= static_cast<double>(INT64_MAX))
	{
		return false;
	}
	const std::int64_t period_ns = static_cast<std::int64_t>(kNsPerSec / config.rate_hz);
	if (period_ns <= 0)
	{
		return false;
	}
	if (config.thread_priority < 0 || config.thread_priority > 99 || config.cpu_affinity < -1 || config.stale_cycles == 0)
	{
		return false;
	}
	const std::size_t n = config.nodes.size();
	impl_->config = config;
	impl_->protocols.clear();
	impl_->protocols.resize(n);
	impl_->safety.clear();
	impl_->safety.resize(n);
	impl_->feedback_frames.assign(n, NodeFeedback{});
	impl_->last_seen_cycle.assign(n, kNeverSeen);
	impl_->last_rx_ns.assign(n, 0);
	impl_->clear_sent_sequence.assign(n, unistackbot_bus::DriveStop::kNoRequest);
	impl_->last_sent.assign(n, {});
	impl_->commands.assign(n, NodeCommand{});
	impl_->snap.assign(n, NodeSnapshot{});
	// Preserve C++17 default initialization. Each atomic is explicitly stored before polling.
	impl_->intent = std::make_unique<std::atomic<std::uint64_t>[]>(n);
	const auto failCleanup = [this, n]()
	{
		for (std::size_t k = 0; k < n; ++k)
		{
			impl_->protocols[k].reset();
			impl_->safety[k].reset();
		}
	};

	/*
── CAN ID 路由校验 (P6): 唯一性 + 11 位域。recv_id 是 rx 分发键, send_id 是
tx 帧头——任一撞车 = 静默互吃帧/命令错送, 装配期拒绝。
	*/
	for (std::size_t i = 0; i < n; ++i)
	{
		const NodeSpec & s = config.nodes[i];
		if (s.can_send_id == 0 || s.can_send_id > 0x7FFu || s.can_recv_id == 0 || s.can_recv_id > 0x7FFu)
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu (id 0x%02X) CAN ID 非法 (send=0x%03X recv=0x%03X; 须 1..0x7FF)", i, s.id, s.can_send_id, s.can_recv_id);
			return false;
		}
		for (std::size_t j = 0; j < i; ++j)
		{
			if (s.can_send_id == config.nodes[j].can_send_id || s.can_recv_id == config.nodes[j].can_recv_id)
			{
				ULOG_ERROR("CanFdMaster: 节点 #%zu 与 #%zu CAN ID 重复 (send %03X/%03X recv %03X/%03X)", j, i, config.nodes[j].can_send_id, s.can_send_id, config.nodes[j].can_recv_id, s.can_recv_id);
				return false;
			}
			// 跨方向撞车 (2026-10-28 审核修): A.send == B.recv → A 命令帧与 B 反馈帧
			// 同 ID 仲裁互吃 + 主站分发错投——注释宣称拒绝的"静默互吃帧"正是此形态
			if (s.can_send_id == config.nodes[j].can_recv_id || s.can_recv_id == config.nodes[j].can_send_id)
			{
				ULOG_ERROR(
					"CanFdMaster: 节点 #%zu 与 #%zu CAN ID 跨方向撞车 (send %03X/recv %03X vs send %03X/recv %03X)", j, i, config.nodes[j].can_send_id, config.nodes[j].can_recv_id, s.can_send_id,
					s.can_recv_id);
				return false;
			}
		}
	}
	// 节点 id 重复检查 (协议域寻址, serial 同款)
	for (std::size_t i = 1; i < n; ++i)
	{
		for (std::size_t j = 0; j < i; ++j)
		{
			if (config.nodes[i].id == config.nodes[j].id)
			{
				ULOG_ERROR("CanFdMaster: 节点 #%zu 与 #%zu id 重复 (0x%02X)", i, j, config.nodes[i].id);
				return false;
			}
		}
	}

	// ── 组合模型装配 (serial 同款): 名字解析 + 五重校验 + 双工厂 per-node ──
	for (std::size_t i = 0; i < n; ++i)
	{
		const NodeSpec & spec = config.nodes[i];
		const std::string protocol_name = !spec.protocol.empty() ? spec.protocol : config.protocol;
		const std::string statemachine_name = !spec.statemachine.empty() ? spec.statemachine : config.statemachine;
		if (protocol_name.empty())
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu (id 0x%02X) 缺协议名 (节点级与段级皆空)", i, spec.id);
			failCleanup();
			return false;
		}
		impl_->protocols[i] = createProtocolCore(protocol_name);
		if (impl_->protocols[i] == nullptr)
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu 协议 '%s' 未注册 (可用: 见 protocol 工厂)", i, protocol_name.c_str());
			failCleanup();
			return false;
		}
		if (!impl_->protocols[i]->isRatioValid(spec.ratio))
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu ratio=%.3f 不符协议 '%s' 语义", i, spec.ratio, protocol_name.c_str());
			failCleanup();
			return false;
		}
		if (!impl_->protocols[i]->isNodeIdValid(spec.id))
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu id=0x%02X 不符协议 '%s' id 域", i, spec.id, protocol_name.c_str());
			failCleanup();
			return false;
		}
		const auto kind = impl_->protocols[i]->kind();
		if (kind == unistackbot_protocol::ProtocolKind::kActuator)
		{
			if (statemachine_name.empty())
			{
				ULOG_ERROR("CanFdMaster: 执行器节点 #%zu (协议 '%s') 缺状态机名", i, protocol_name.c_str());
				failCleanup();
				return false;
			}
			const auto family = [](const std::string & key)
			{
				const std::size_t end = key.find_last_not_of("0123456789");
				if (end == std::string::npos)
				{
					return std::string{};
				}
				return key.substr(0, end + 1);
			};
			if (family(protocol_name) != family(statemachine_name))
			{
				ULOG_ERROR("CanFdMaster: protocol '%s' and state machine '%s' differ in family", protocol_name.c_str(), statemachine_name.c_str());
				failCleanup();
				return false;
			}
			impl_->safety[i] = createNodeSafety(statemachine_name);
			if (impl_->safety[i] == nullptr)
			{
				ULOG_ERROR("CanFdMaster: 节点 #%zu 状态机 '%s' 未注册", i, statemachine_name.c_str());
				failCleanup();
				return false;
			}
		}
		else
		{
			ULOG_ERROR("CanFdMaster: node #%zu protocol '%s': %s dispatch is unsupported", i, protocol_name.c_str(), kind == unistackbot_protocol::ProtocolKind::kGpio ? "GPIO" : "sensor");
			failCleanup();
			return false;
		}
		// 帧长域校验: CAN 数据段 ≤64B (协议 frame_len 超 = 协议非 CAN 形态)
		if (impl_->protocols[i]->frameSpec().frame_len == 0 || impl_->protocols[i]->frameSpec().frame_len > kMaxCanData)
		{
			ULOG_ERROR("CanFdMaster: 节点 #%zu 协议 '%s' frame_len=%zu 非 CAN 形态 (1..64)", i, protocol_name.c_str(), impl_->protocols[i]->frameSpec().frame_len);
			failCleanup();
			return false;
		}
	}
	// 交换通道装配期定容 (R-a)
	impl_->command_channel.init(n, NodeCommand{});
	impl_->state_channel.init(n, NodeSnapshot{});

	// ── socket 装配 (设计 §2 五选项; 校验先于此 = 配置错误不碰硬件) ──
	{
		std::string sock_err;
		impl_->socket_fd = openCanSocket(config, sock_err);
		if (impl_->socket_fd < 0)
		{
			ULOG_ERROR("CanFdMaster: %s", sock_err.c_str());
			failCleanup();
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
	impl_->bus_off = false;
	impl_->cycle = 0;
	impl_->last_cmd_seq = 0;
	for (std::size_t k = 0; k < n; ++k)
	{
		impl_->intent[k].store(0);
	}
	impl_->recovered_this_cycle = false;
	impl_->direct_sequence = 0;
	cmd_publish_ns_ = 0;
	timing_.reset(static_cast<std::uint64_t>(kNsPerSec / config.rate_hz));
	if (config.execution_mode == unistackbot_bus::MasterExecutionMode::kThreaded)
	{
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
			ULOG_ERROR("CanFdMaster: 总线线程创建失败: %s", e.what());
			::close(impl_->socket_fd);
			impl_->socket_fd = -1;
			failCleanup();
			return false;
		}
	}
	impl_->started.store(true);
	running_.store(true);
	return true;
}

// ───────────────────────── 泵循环 ─────────────────────────

void CanFdMaster::busLoopMain()
{
	unistackbot_bus::applyBusThread(impl_->config.cpu_affinity, impl_->config.thread_priority, "canfd_bus");

	const std::int64_t period_ns = static_cast<std::int64_t>(kNsPerSec / impl_->config.rate_hz);
	std::int64_t next = clockNowNs() + period_ns;

	while (!impl_->stop_flag.load())
	{
		(void)stepRead();
		stepWrite(nullptr);

		// ── 拍级追帧守卫 (P3): 逾期超一拍重锚绝不补发 (serial 为时隙级, CAN 无时隙) ──
		next += period_ns;
		if (clockNowNs() - next > period_ns)
		{
			next = clockNowNs();
			timing_.skip(1);
			impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, next);
			telemetry_.skipped_cycles.fetch_add(1, std::memory_order_relaxed);
		}
		sleepUntilNs(next);
		timing_.finish();
	}
}

void CanFdMaster::applyIntents()
{
	const auto n = impl_->config.nodes.size();
	const std::uint64_t stop_epoch = impl_->drive_stop.epoch();
	if (stop_epoch != impl_->observed_stop_epoch)
	{
		impl_->observed_stop_epoch = stop_epoch;
		impl_->recovery_epoch = unistackbot_bus::DriveStop::kNoRequest;
		impl_->invalidated_command_sequence = impl_->command_channel.seq();
		std::fill(impl_->clear_sent_sequence.begin(), impl_->clear_sent_sequence.end(), unistackbot_bus::DriveStop::kNoRequest);
		for (auto & safety : impl_->safety)
		{
			if (safety)
			{
				safety->clearRequests();
				safety->acknowledgeFaultClear();
			}
		}
	}
	const std::uint64_t clear_epoch = impl_->drive_stop.takeClear();
	if (clear_epoch == stop_epoch && !impl_->bus_off)
	{
		impl_->recovery_epoch = clear_epoch;
		for (auto & safety : impl_->safety)
		{
			if (safety)
			{
				safety->requestFaultClear();
			}
		}
	}
	if (impl_->recovery_epoch == stop_epoch)
	{
		const bool any_fault = std::any_of(
			impl_->safety.begin(), impl_->safety.end(),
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
			impl_->recovered_this_cycle = true;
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
			const NeutralState node_state = impl_->safety[k]->state();
			if (intent == 1 && node_state == NeutralState::kFault)
			{
				(void)impl_->intent[k].compare_exchange_strong(pending, 0);
				continue;
			}
			if (intent == 1)
			{
				if (node_state == NeutralState::kReady)
				{
					impl_->safety[k]->requestEnable();
					(void)impl_->intent[k].compare_exchange_strong(pending, 0);
				}
			}
			else if (node_state != NeutralState::kUnknown)
			{
				impl_->safety[k]->requestDisable();
				(void)impl_->intent[k].compare_exchange_strong(pending, 0);
			}
		}
	}
}

bool CanFdMaster::stepRead()
{
	const auto n = impl_->config.nodes.size();
	const auto configured = impl_->config.max_rx_frames_per_cycle;
	const auto cap = configured ? configured : std::max<std::size_t>(64, 4 * n);
	impl_->recovered_this_cycle = false;
	const bool received = rxDrain(cap);
	applyIntents();
	/*
── 状态机推进: 反馈喂 NodeSafety + 清故障握手确认 (同线程零交接)。
未见过真帧的节点不推进 (kNeverSeen 门)——默认 fb 的 err=0 是占位, 见常量注释
	*/
	for (std::size_t k = 0; k < n; ++k)
	{
		// 陈旧节点同跳 (2026-10-28 审核修: 原来只挡 never-seen——见过反馈后静默的
		// 节点仍被旧帧喂状态机/意图锚定秒级旧 setpoint; 陈旧 = 信念撤销语义一致)
		if (impl_->last_seen_cycle[k] == kNeverSeen || impl_->cycle - impl_->last_seen_cycle[k] > impl_->config.stale_cycles)
		{
			continue;
		}
		NodeSafety & ns = *impl_->safety[k];
		ns.update(impl_->feedback_frames[k]);
		if (ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch() && impl_->snap[k].sequence > impl_->clear_sent_sequence[k] && ns.lastFeedback().error_raw == 0u)
		{
			ns.confirmFaultCleared();
		}
	}
	const bool changed = publishSnapshot();
	++impl_->cycle;
	return received || changed;
}

void CanFdMaster::stepWrite(const NodeCommand * direct_commands)
{
	if (!impl_->bus_off)
	{
		for (std::size_t k = 0; k < impl_->config.nodes.size(); ++k)
		{
			txOne(k, direct_commands);
		}
	}
}

bool CanFdMaster::rxDrain(std::size_t cap)
{
	const std::size_t n = impl_->config.nodes.size();
	bool received = false;
	std::size_t drained = 0;
	for (; drained < cap; ++drained)
	{
		iovec iov{};
		iov.iov_base = impl_->rx_frame_storage;
		iov.iov_len = sizeof(impl_->rx_frame_storage);
		msghdr msg{};
		msg.msg_iov = &iov;
		msg.msg_iovlen = 1;
		msg.msg_control = impl_->rx_control;
		msg.msg_controllen = sizeof(impl_->rx_control);
		const ssize_t r = recvmsg(impl_->socket_fd, &msg, MSG_DONTWAIT);
		if (r < 0)
		{
			const int error = errno;
			if (error != EAGAIN && error != EWOULDBLOCK)
			{
				impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kTransportError, error, clockNowNs());
			}
			break;
		}
		// 内核收帧时间戳 (SO_TIMESTAMPNS → SCM_TIMESTAMPNS)
		for (cmsghdr * cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg))
		{
			if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMPNS)
			{
				const timespec * ts = reinterpret_cast<const timespec *>(CMSG_DATA(cmsg));
				telemetry_.last_rx_ts_ns = static_cast<std::uint64_t>(ts->tv_sec) * 1000000000u + static_cast<std::uint64_t>(ts->tv_nsec);
			}
		}
		// 帧分型: 16B=can_frame (经典+错误帧) / 72B=canfd_frame (错误帧恒 16B, 设计 §4 细节②)
		if (r != 16 && r != 72)
		{
			continue; // 垃圾长度 (驱动异常), 丢弃计数走 err 路径之下不掩盖
		}
		const can_frame * classic_frame = reinterpret_cast<const can_frame *>(impl_->rx_frame_storage);
		const std::uint32_t can_id = (r == 16) ? classic_frame->can_id : reinterpret_cast<const canfd_frame *>(impl_->rx_frame_storage)->can_id;
		// 错误帧分流 (CAN_ERR_FLAG 位): BUSOFF/RESTARTED 两根线 + 计数记账
		if ((can_id & CAN_ERR_FLAG) != 0u)
		{
			telemetry_.err_frames.fetch_add(1, std::memory_order_relaxed);
			if ((can_id & CAN_ERR_BUSOFF) != 0u)
			{
				telemetry_.busoff_events.fetch_add(1, std::memory_order_relaxed);
				impl_->bus_off = true;
				impl_->drive_stop.latch();
				impl_->health.recordError(BusFaultSeverity::kFault, BusErrorCategory::kLinkDown, can_id & CAN_ERR_MASK, clockNowNs());
			}
			if ((can_id & CAN_ERR_RESTARTED) != 0u)
			{
				impl_->bus_off = false;
				impl_->health.clearActiveFault();
			}
			const auto other_errors = can_id & CAN_ERR_MASK & ~(CAN_ERR_BUSOFF | CAN_ERR_RESTARTED);
			if (other_errors != 0)
			{
				impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kProtocolError, can_id & CAN_ERR_MASK, clockNowNs());
			}
			continue;
		}
		// 数据帧: CAN ID 分发 (recv_id → 节点槽) + 槽位协议解码
		const std::size_t i = impl_->findNodeByRecvId(can_id & 0x7FFu);
		if (i == n)
		{
			telemetry_.rx_nofit.fetch_add(1, std::memory_order_relaxed);
			continue;
		}
		const std::uint8_t * data = (r == 16) ? classic_frame->data : reinterpret_cast<const canfd_frame *>(impl_->rx_frame_storage)->data;
		const std::size_t dlen = (r == 16) ? classic_frame->can_dlc : reinterpret_cast<const canfd_frame *>(impl_->rx_frame_storage)->len;
		if (!impl_->protocols[i]->decode(data, dlen, impl_->decoded_feedback, impl_->config.nodes[i].ratio))
		{
			telemetry_.rx_rejected.fetch_add(1, std::memory_order_relaxed);
			continue;
		}
		impl_->feedback_frames[i] = impl_->decoded_feedback;
		impl_->last_seen_cycle[i] = impl_->cycle;
		++impl_->snap[i].sequence;
		received = true;
		impl_->last_rx_ns[i] = static_cast<std::uint64_t>(clockNowNs());
		telemetry_.rx_frames.fetch_add(1, std::memory_order_relaxed);
	}
	if (drained == cap && recv(impl_->socket_fd, impl_->rx_frame_storage, sizeof(impl_->rx_frame_storage), MSG_PEEK | MSG_DONTWAIT) > 0)
	{
		impl_->health.recordError(BusFaultSeverity::kDegraded, BusErrorCategory::kOverrun, 0, clockNowNs());
		telemetry_.rx_capped.fetch_add(1, std::memory_order_relaxed); // 排空触顶 (P4: 刷帧总线的诊断线索)
	}
	return received;
}

void CanFdMaster::txOne(std::size_t k, const NodeCommand * direct_commands)
{
	/*
意图阶梯 (serial resolveSlotCmd 同款; P1 红线: 每节点每拍必产出一帧——
命令-回显协议下"不发 = 看门狗饿死", 阶梯六形态必落其一)
	*/
	NodeSafety & ns = *impl_->safety[k];
	const bool external_driven = impl_->config.execution_mode == unistackbot_bus::MasterExecutionMode::kExternalDriven;
	if (impl_->drive_stop.isLatched() && !(ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch()))
	{
		impl_->slot_command = ns.safetyStopCommand();
	}
	else if (ns.isFaultClearRequested() && impl_->recovery_epoch == impl_->drive_stop.epoch())
	{
		impl_->slot_command = NodeCommand{};
		impl_->slot_command.mode = NodeMode::kClear;
		impl_->slot_command.watchdog_enable = true;
	}
	else if (ns.isEnableRequested())
	{
		impl_->slot_command = ns.enableCommand();
	}
	else if (ns.isDisableRequested())
	{
		impl_->slot_command = ns.disableCommand();
	}
	else
	{
		if (!external_driven && impl_->command_channel.seq() != impl_->last_cmd_seq)
		{
			uint64_t received_sequence = 0;
			if (impl_->command_channel.read(impl_->commands.data(), impl_->commands.size(), received_sequence, &cmd_publish_ns_))
			{
				impl_->last_cmd_seq = received_sequence;
			}
		}
		const bool command_available = external_driven ? direct_commands && impl_->snap[k].valid
														: impl_->last_cmd_seq > impl_->invalidated_command_sequence && cmd_publish_ns_ > impl_->command_cutoff_ns &&
				impl_->command_channel.frameKind(impl_->last_cmd_seq) == SpscExchangeBuffer<NodeCommand>::FrameKind::kLive;
		if (!command_available)
		{
			impl_->slot_command = ns.idleCommand(); // 安全怠速 (达妙=锚定阻尼 MIT)
		}
		else
		{
			const auto & node = impl_->config.nodes[k];
			const auto & candidate = external_driven ? direct_commands[k] : impl_->commands[k];
			const bool invalid = !node.acceptsGains(candidate.kp, candidate.kd);
			if (invalid)
			{
				telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
			}
			if (timing_.expired(clockNowNs(), cmd_publish_ns_) || invalid)
			{
				impl_->slot_command = impl_->last_sent[k];
				if (impl_->slot_command.mode != NodeMode::kRun)
				{
					impl_->slot_command = ns.idleCommand();
				}
				impl_->slot_command.speed = impl_->slot_command.tau = 0.0;
				if (invalid || node.dynamic_gains)
				{
					impl_->slot_command.kp = node.default_kp;
					impl_->slot_command.kd = node.default_kd;
				}
			}
			else
			{
				impl_->slot_command = candidate;
			}
		}
	}

	const NodeSpec & spec = impl_->config.nodes[k];
	std::size_t frame_length = impl_->protocols[k]->encode(impl_->tx_payload, sizeof(impl_->tx_payload), impl_->slot_command, spec.id, spec.ratio);
	if (frame_length == 0)
	{
		/*
encode 拒收 (非有限/kd=0 等): 计 tx_failed 不 return——P1 红线下仍须发帧,
回退安全怠速 (该帧协议必收: idle 形态由状态机产出, 无非法值)
		*/
		telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
		impl_->slot_command = ns.idleCommand();
		// frame_length 覆写为回退帧长度 (2026-10-28 审核修: 原 frame_length=0 带进帧组装 →
		// can_dlc=0 空帧替代 idle, P1 红线静默失效)
		frame_length = impl_->protocols[k]->encode(impl_->tx_payload, sizeof(impl_->tx_payload), impl_->slot_command, spec.id, spec.ratio);
		if (frame_length == 0)
		{
			return; // idle 也拒 (协议彻底不符)——放弃本节点本拍, 计数已立
		}
	}

	/*
帧组装: frame_len ≤8 → can_frame (经典); >8 → canfd_frame (双模裁决,
v1 消费者达妙恒经典)。write 返回 ≠ 帧上总线 = 已交内核 qdisc (仲裁硬件做)。
	*/
	if (frame_length <= 8)
	{
		can_frame classic_frame{};
		classic_frame.can_id = spec.can_send_id;
		classic_frame.can_dlc = static_cast<std::uint8_t>(frame_length);
		std::memcpy(classic_frame.data, impl_->tx_payload, frame_length);
		timing_.tx(clockNowNs(), external_driven ? (direct_commands ? impl_->direct_sequence : 0) : impl_->last_cmd_seq, cmd_publish_ns_);
		const ssize_t written = ::write(impl_->socket_fd, &classic_frame, sizeof(classic_frame));
		if (written == static_cast<ssize_t>(sizeof(classic_frame)))
		{
			if (impl_->slot_command.mode != NodeMode::kClear)
			{
				impl_->last_sent[k] = impl_->slot_command;
			}
			else
			{
				impl_->clear_sent_sequence[k] = impl_->snap[k].sequence;
			}
			telemetry_.tx_frames.fetch_add(1, std::memory_order_relaxed);
		}
		else
		{
			const int error = written < 0 ? errno : 0;
			const bool link_down = error == ENETDOWN || error == ENETUNREACH;
			const auto category = link_down ? BusErrorCategory::kLinkDown : BusErrorCategory::kTransportError;
			impl_->health.recordError(link_down ? BusFaultSeverity::kFault : BusFaultSeverity::kDegraded, category, error, clockNowNs());
			telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed); // ENOBUFS = qdisc 溢出 = 循环落后于总线, 与 overrun 同级
		}
	}
	else
	{
		canfd_frame fd_frame{};
		fd_frame.can_id = spec.can_send_id;
		fd_frame.len = static_cast<std::uint8_t>(frame_length);
		fd_frame.flags = CANFD_BRS; // FD 帧数据段速率切换 (BRS 不置 = 全程仲裁速率, 慢 4~10 倍)
		std::memcpy(fd_frame.data, impl_->tx_payload, frame_length);
		timing_.tx(clockNowNs(), external_driven ? (direct_commands ? impl_->direct_sequence : 0) : impl_->last_cmd_seq, cmd_publish_ns_);
		const ssize_t written = ::write(impl_->socket_fd, &fd_frame, sizeof(fd_frame));
		if (written == static_cast<ssize_t>(sizeof(fd_frame)))
		{
			if (impl_->slot_command.mode != NodeMode::kClear)
			{
				impl_->last_sent[k] = impl_->slot_command;
			}
			else
			{
				impl_->clear_sent_sequence[k] = impl_->snap[k].sequence;
			}
			telemetry_.tx_frames.fetch_add(1, std::memory_order_relaxed);
		}
		else
		{
			const int error = written < 0 ? errno : 0;
			const bool link_down = error == ENETDOWN || error == ENETUNREACH;
			const auto category = link_down ? BusErrorCategory::kLinkDown : BusErrorCategory::kTransportError;
			impl_->health.recordError(link_down ? BusFaultSeverity::kFault : BusFaultSeverity::kDegraded, category, error, clockNowNs());
			telemetry_.tx_failed.fetch_add(1, std::memory_order_relaxed);
		}
	}
}

void CanFdMaster::canfdPublishAggregate()
{
	// D1-R2 修: 恢复原三层规则 (kFault > kQuickStop > kUnknown > 首节点态)
	NeutralState agg = NeutralState::kReady;
	bool any = false;
	for (const auto & s : impl_->snap)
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

bool CanFdMaster::publishSnapshot()
{
	bool changed = false;
	const std::size_t n = impl_->config.nodes.size();
	for (std::size_t i = 0; i < n; ++i)
	{
		auto & sample = impl_->snap[i];
		const bool fresh = impl_->last_rx_ns[i] != 0 && impl_->last_seen_cycle[i] != kNeverSeen && impl_->cycle - impl_->last_seen_cycle[i] <= impl_->config.stale_cycles;
		sample.feedback = impl_->feedback_frames[i];
		sample.stamp_ns = impl_->last_rx_ns[i];
		const auto state = fresh ? impl_->safety[i]->state() : NeutralState::kUnknown;
		changed = changed || sample.valid != fresh || sample.state != state;
		sample.valid = fresh;
		sample.state = state;
	}
	canfdPublishAggregate();
	impl_->state_channel.publish(impl_->snap);
	return changed;
}

// ───────────────────────── 生命周期 / 交换 / 意图 ─────────────────────────

void CanFdMaster::stop()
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
	if (impl_->socket_fd >= 0)
	{
		::close(impl_->socket_fd);
		impl_->socket_fd = -1;
	}
}

bool CanFdMaster::syncRead(std::vector<NodeSnapshot> & out)
{
	if (!running_.load() || impl_->config.execution_mode != unistackbot_bus::MasterExecutionMode::kExternalDriven || out.size() < impl_->snap.size())
	{
		return false;
	}
	if (!stepRead())
	{
		return false;
	}
	std::copy(impl_->snap.begin(), impl_->snap.end(), out.begin());
	return true;
}

void CanFdMaster::syncWrite(const NodeCommand * commands, std::size_t count)
{
	if (!running_.load() || impl_->config.execution_mode != unistackbot_bus::MasterExecutionMode::kExternalDriven)
	{
		return;
	}
	applyIntents();
	if (commands && count == impl_->config.nodes.size() && !impl_->recovered_this_cycle && !impl_->drive_stop.isLatched())
	{
		++impl_->direct_sequence;
		cmd_publish_ns_ = clockNowNs();
		stepWrite(commands);
	}
	else
	{
		stepWrite(nullptr);
	}
	timing_.finish();
}

void CanFdMaster::publishCommand(const NodeCommand * cmds, std::size_t n)
{
	if (impl_->config.execution_mode == unistackbot_bus::MasterExecutionMode::kThreaded)
	{
		impl_->command_channel.publish(cmds, n);
	}
}

bool CanFdMaster::takeState(std::vector<NodeSnapshot> & out)
{
	// R2 契约 (2026-11-04 A批): true = 自本调用方上次取到后有新发布——
	// 同一快照重读返回 false (旧实现 readLastFrame==kLive 在首帧后恒 true)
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

void CanFdMaster::quickStop()
{
	impl_->drive_stop.latch();
}

BusHealthSnapshot CanFdMaster::busHealth() const
{
	auto snapshot = impl_->health.snapshot();
	// Read the authoritative latch even when no pump cycle has run since quickStop().
	snapshot.stop_latched = impl_->drive_stop.isLatched();
	return snapshot;
}

void CanFdMaster::enable(std::uint8_t node_id)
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

void CanFdMaster::disable(std::uint8_t node_id)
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

void CanFdMaster::clearFault()
{
	impl_->drive_stop.requestClear();
}

NeutralState CanFdMaster::state() const
{
	// FIX-4b: state() 读泵发布的原子聚合——不再读 state_channel (SPSC 单读者=takeState)
	return static_cast<NeutralState>(impl_->worst_state_cache.load(std::memory_order_acquire));
}

bool registerToMasterFactory()
{
	return unistackbot_bus::registerMaster(
		"canfd",
		[]() -> std::unique_ptr<unistackbot_bus::MasterBase>
		{
			return std::make_unique<CanFdMaster>();
		});
}

} // namespace unistackbot_canfd
