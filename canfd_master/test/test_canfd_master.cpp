/*
 * CanFdMaster vcan0 E2E 测试 (g++ 直编, 零 ROS; serial test 同型)。
 *
 * 前置: vcan0 已建 (sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0)
 * 模型: 主站 + FakeMotor 同进程双 socket 在 vcan0 对打 (协议往返 + 泵 + 状态机 + 交换全链)。
 *
 * 用例:
 *   [装配] CAN ID 缺失/重复拒绝 / 未知接口拒绝 / 未知协议拒绝
 *   [活性] start 后 tx 每拍必发 (P1 红线) / rx 分发 / state→kReady
 *   [意图] enable→kEnabled / disable→kReady / 命令流位置收敛 (FakeMotor 物理跟踪)
 *   [安全] quickStop 锚定 (FakeMotor cmd 仍到但受控) / 意图在 FAULT 期失效
 *   [故障] force_err→kFault 粘性 / clearFault 握手回 READY
 *   [陈旧] silent→stale_cycles 后 kUnknown (信念撤销)
 *   [P8]   FakeMotor 死后 rx 恒 0 而 tx 增长 (无自环污染)
*/

#include "fake_motor.hpp"
#include "unistackbot_bus/master_base.hpp"
#include "unistackbot_canfd/canfd_master.hpp"
#include "unistackbot_protocol/protocol_factory.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"

#include <chrono>
#include <cstdio>
#include <limits>
#include <string_view>
#include <thread>

#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_bus::NodeSpec;
using unistackbot_canfd::CanFdMaster;
using unistackbot_protocol::NodeCommand;
using unistackbot_protocol::NodeMode;
using unistackbot_statemachine::NeutralState;

namespace
{
int g_case = 0;
int g_fail = 0;

void check(bool ok, const char * what)
{
	++g_case;
	if (!ok)
	{
		++g_fail;
		std::printf("FAIL [%d] %s\n", g_case, what);
	}
}

void spin(std::int64_t ms)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

MasterConfig makeCfg(const char * master_if)
{
	MasterConfig cfg;
	cfg.endpoint = master_if;
	cfg.rate_hz = 500.0;
	cfg.protocol = "dm4310";
	cfg.statemachine = "dm4310";
	cfg.thread_priority = 0; // 测试环境无 rtprio 权限 → rt_tune 优雅降级
	cfg.cpu_affinity = -1;
	cfg.stale_cycles = 50; // @500Hz = 100ms
	NodeSpec a;
	a.id = 0x01;
	a.ratio = 1.0;
	a.can_send_id = 0x01;
	a.can_recv_id = 0x11;
	NodeSpec b;
	b.id = 0x02;
	b.ratio = 1.0;
	b.can_send_id = 0x02;
	b.can_recv_id = 0x12;
	cfg.nodes = {a, b};
	return cfg;
}

bool sendCanError(const char * interface, canid_t error)
{
	const int socket_fd = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
	if (socket_fd < 0)
	{
		return false;
	}
	sockaddr_can address{};
	address.can_family = AF_CAN;
	ifreq request{};
	std::snprintf(request.ifr_name, sizeof(request.ifr_name), "%s", interface);
	if (ioctl(socket_fd, SIOCGIFINDEX, &request) == 0)
	{
		address.can_ifindex = request.ifr_ifindex;
	}
	can_frame frame{};
	frame.can_id = CAN_ERR_FLAG | error;
	frame.can_dlc = CAN_ERR_DLC;
	const bool sent = address.can_ifindex != 0 && sendto(socket_fd, &frame, sizeof(frame), 0, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == static_cast<ssize_t>(sizeof(frame));
	close(socket_fd);
	return sent;
}

std::vector<NodeSnapshot> states(CanFdMaster & m)
{
	std::vector<NodeSnapshot> out(2);
	(void)m.takeState(out);
	return out;
}
void checkExternal(const char * master_if, const char * motor_if)
{
	CanFdMaster master;
	auto config = makeCfg(master_if);
	config.execution_mode = unistackbot_bus::MasterExecutionMode::kExternalDriven;
	config.max_rx_frames_per_cycle = 1;
	config.stale_cycles = 3;
	config.nodes.resize(1);
	std::vector<NodeCommand> commands(1);
	std::vector<NodeSnapshot> state(1);
	check(master.timingCapabilities().supportsExecution(config.execution_mode), "external CAN capability");
	if (!master.start(config))
	{
		check(false, "external CAN starts");
		return;
	}
	spin(12);
	check(master.telemetry().tx_frames == 0 && !master.syncRead(state), "external CAN starts idle without a pump");

	FakeMotor motor(config.nodes[0].can_send_id, config.nodes[0].can_recv_id, DmMotorType::kDm4310, motor_if);
	motor.start();
	auto round = [&]
	{
		master.syncWrite(commands);
		spin(4);
		return master.syncRead(state);
	};
	for (int index = 0; index < 25 && !state[0].valid; ++index)
	{
		(void)round();
	}
	check(state[0].valid && state[0].stamp_ns > 0, "external CAN feedback returns");
	const auto last = state[0].stamp_ns;
	motor.set_silent(true);
	for (int index = 0; index < 10; ++index)
	{
		(void)round();
	}
	check(!state[0].valid && state[0].stamp_ns >= last, "external CAN stale feedback revoked");
	if (std::string_view(master_if).substr(0, 4) == "vcan")
	{
		check(sendCanError(master_if, CAN_ERR_BUSOFF), "external CAN inject BUSOFF");
		check(sendCanError(master_if, CAN_ERR_PROT), "external CAN queue another frame above RX cap");
		(void)master.syncRead(state);
		check(master.busHealth().stop_latched && master.telemetry().rx_capped > 0, "external CAN BUSOFF latched and drain capped");
		const auto sent = master.telemetry().tx_frames;
		master.syncWrite(commands);
		check(master.telemetry().tx_frames == sent, "external CAN BUSOFF suppresses TX");
		(void)master.syncRead(state);
		check(sendCanError(master_if, CAN_ERR_RESTARTED), "external CAN inject restart");
		(void)master.syncRead(state);
		check(master.busHealth().stop_latched, "external CAN restart cannot release latch");
		master.clearFault();
		(void)master.syncRead(state);
		check(!master.busHealth().stop_latched, "external CAN explicitly recovers after link restart");
	}
	master.stop();
}

} // namespace

int main(int argc, char ** argv)
{
	// 接口参数: argv[1]=主站接口 argv[2]=FakeMotor 接口 (默认 can0/can1 物理环回台架;
	// vcan 单接口时传 vcan0 vcan0)
	const char * master_if = argc > 1 ? argv[1] : "can0";
	const char * motor_if = argc > 2 ? argv[2] : "can1";
	std::printf("台架: 主站@%s ↔ FakeMotor@%s (物理环回线)\n", master_if, motor_if);

	checkExternal(master_if, motor_if);

	// ---- [装配] 校验拒绝路径 (配置错误不碰硬件) ----
	{
		CanFdMaster m;
		MasterConfig cfg = makeCfg(master_if);
		cfg.nodes[0].can_send_id = 0; // 缺 send_id
		check(!m.start(cfg), "装配: CAN send_id=0 拒绝");
	}
	{
		CanFdMaster m;
		MasterConfig cfg = makeCfg(master_if);
		cfg.nodes[1].can_recv_id = cfg.nodes[0].can_recv_id; // recv 撞车
		check(!m.start(cfg), "装配: recv_id 重复拒绝 (分发键)");
	}
	{
		CanFdMaster m;
		MasterConfig cfg = makeCfg(master_if);
		cfg.endpoint = "no_such_can"; // 接口不存在
		check(!m.start(cfg), "装配: 未知接口拒绝");
	}
	{
		CanFdMaster m;
		MasterConfig cfg = makeCfg(master_if);
		cfg.protocol = "no_such_proto";
		cfg.statemachine = "dm4310";
		check(!m.start(cfg), "装配: 未知协议拒绝");
	}

	{
		CanFdMaster master;
		auto config = makeCfg(master_if);
		config.nodes[0].statemachine = "unitree_im";
		check(!master.start(config), "P34 reject cross-family CAN protocol/state machine");
	}

	// ---- [装配] rate_hz 边界防护 (P38, 与 UdpMaster::start() 同口径): 全部拒绝
	//      路径先于 socket open, 不碰硬件 ----
	{
		CanFdMaster m;
		MasterConfig cfg = makeCfg(master_if);
		cfg.rate_hz = std::numeric_limits<double>::quiet_NaN();
		check(!m.start(cfg), "装配: rate_hz NaN 拒绝");
		cfg.rate_hz = std::numeric_limits<double>::infinity();
		check(!m.start(cfg), "装配: rate_hz +Inf 拒绝");
		cfg.rate_hz = 1e-12;
		check(!m.start(cfg), "装配: rate_hz 1e-12 (period 溢出 INT64_MAX) 拒绝");
		cfg.rate_hz = 2e9;
		check(!m.start(cfg), "装配: rate_hz 2e9 (period_ns==0) 拒绝");
	}

	check(
		unistackbot_protocol::registerProtocolCore(
			"local_can",
			[]() -> std::unique_ptr<unistackbot_protocol::ProtocolCore>
			{
				return unistackbot_protocol::createProtocolCore("dm4310");
			}),
		"P37 registered CAN codec");
	check(
		unistackbot_statemachine::registerNodeSafety(
			"local_can",
			[]() -> std::unique_ptr<unistackbot_statemachine::NodeSafety>
			{
				return unistackbot_statemachine::createNodeSafety("dm4310");
			}),
		"P37 registered CAN safety");
	// ---- [活性] 主站 + FakeMotor 对打 ----
	CanFdMaster m;
	MasterConfig cfg = makeCfg(master_if);
	{
		using unistackbot_bus::TimingMode;
		auto unsupported = cfg;
		check(m.timingCapabilities().supports(TimingMode::kDetached), "detached capability");
		for (auto mode : {TimingMode::kTimeGrid, TimingMode::kPhaseLock, TimingMode::kHardwarePaced})
		{
			unsupported.timing_mode = mode;
			check(!m.start(unsupported), "reject unsupported timing before transport open");
		}
	}
	auto & node = cfg.nodes[0];
	node.protocol = node.statemachine = "local_can";
	node.dynamic_gains = true;
	node.default_kp = 10;
	node.default_kd = 3;
	node.max_kp = 9;
	node.max_kd = 5;
	check(!m.start(cfg), "CAN default > max");
	node.max_kp = 15;
	check(m.start(cfg), "start 成功");
	check(m.running(), "running 置位");
	spin(30);
	std::vector<NodeSnapshot> first(2);
	check(m.takeState(first) && !first[0].valid && !first[0].stamp_ns, "before first RX");
	FakeMotor motor1(0x01, 0x11, DmMotorType::kDm4310, motor_if);
	FakeMotor motor2(0x02, 0x12, DmMotorType::kDm4310, motor_if);
	motor1.start();
	motor2.start();
	spin(60);
	const auto live = states(m)[0];
	spin(240);
	const auto snapshot = states(m);
	const auto later = snapshot[0];
	check(later.sequence > live.sequence && live.sequence && !later.sample_stamp_valid && !later.sample_stamp_ns, "CAN sequence, no device clock");
	check(live.valid && live.stamp_ns && later.valid && later.stamp_ns > live.stamp_ns, "RX monotonic stamp advances");
	spin(10); // ~150 拍
	{
		const auto t = m.telemetry();
		check(t.tx_frames > 100, "P1 红线: 每拍必发 (tx>100 @150 拍)");
		check(t.rx_frames > 100, "rx 分发 (FakeMotor 回显)");
		check(t.rx_rejected == 0 && t.rx_nofit == 0, "零拒收零错投");
		check(t.skipped_cycles == 0, "零追帧跳过");
		const auto & st = snapshot;
		check(st[0].state == NeutralState::kReady, "节点1 kReady (err=0)");
		check(st[1].state == NeutralState::kReady, "节点2 kReady");
	}

	// ---- [意图] enable / 命令流 / disable ----
	m.enable(0x01);
	spin(150);
	check(states(m)[0].state == NeutralState::kEnabled, "enable→kEnabled (err=1)");
	{
		// 命令流: 节点1 MIT 到 q=1.0 (kp=45 kd=2), 节点2 无命令 → idle 帧
		std::vector<NodeCommand> cmds(2);
		cmds[0].mode = NodeMode::kRun;
		cmds[0].position = 1.0;
		cmds[0].speed = 0.0;
		cmds[0].kp = 6.25;
		cmds[0].kd = 5.0; // 临界阻尼 (ζ=1, kdMax 内)
		cmds[0].tau = 0.0;
		cmds[0].speed = 0.25;
		cmds[0].tau = 0.5;
		m.publishCommand(cmds);
		spin(50);
		const auto live_gain = motor1.gains.load();
		const auto live_bits = motor1.velocity_torque.load();
		// MIT codec truncates the midpoint of [0,4095] to 2047.
		check((live_bits >> 12) > 2047 && (live_bits & 4095) > 2047, "CAN live velocity/torque");
		spin(220);
		const auto safe_gain = motor1.gains.load();
		check((live_gain >> 12) == 51 && (live_gain & 4095) == 4095 && (safe_gain >> 12) == 81 && (safe_gain & 4095) == 2457, "CAN dynamic and deadline gains");
		for (double x : {-1., 16.})
		{
			cmds[0].kp = x;
			m.publishCommand(cmds);
			spin(30);
			check(motor1.gains == safe_gain && motor1.velocity_torque == 0x7ff7ffu, "CAN invalid gain hold");
		}
		cmds[0].kp = 6.25;
		check(motor1.velocity_torque == 0x7ff7ffu && m.timingStats().deadline_misses, "CAN deadline: zero velocity/torque wire codes");
		m.publishCommand(cmds);
		spin(30);
		check(motor1.velocity_torque == live_bits, "CAN fresh command resumes");
		cmds[0].speed = cmds[0].tau = 0;
		m.publishCommand(cmds);
		spin(2000); // ~1000 拍 PD 收敛 (ω=2.5, ~5 时间常数)
		const auto timing = m.timingStats();
		check(
			timing.tx_cycles > 1 && timing.period_target_ns && timing.period_min_ns && timing.period_p99_ns <= timing.period_max_ns && timing.cmd_wait_count &&
				timing.cmd_wait_min_ns <= timing.cmd_wait_p99_ns && timing.cmd_wait_p99_ns <= timing.cmd_wait_max_ns && timing.repeated_cmd_cycles,
			"TX period, new command latency and repeated cycles");
		auto st = states(m);
		check(st[0].feedback.position > 0.9 && st[0].feedback.position < 1.1, "位置收敛 (FakeMotor PD 跟踪)");
		check(st[1].state == NeutralState::kReady, "节点2 idle 帧不使能");
	}
	m.disable(0x01);
	spin(150);
	check(states(m)[0].state == NeutralState::kReady, "disable→kReady");

	// ---- [安全] quickStop ----
	m.enable(0x01);
	spin(150);
	m.quickStop();
	spin(150);
	{
		auto st = states(m);
		check(st[0].feedback.position < 1.2, "急停后位置受控 (锚定不砸)");
		const auto t = m.telemetry();
		check(t.tx_frames > 400, "急停期仍发帧 (safety_stop 形态, P1)");
	}
	std::vector<NodeCommand> stopped_target(2);
	stopped_target[0].mode = NodeMode::kRun;
	stopped_target[0].watchdog_enable = true;
	stopped_target[0].speed = 0.35;
	stopped_target[0].tau = 0.3;
	stopped_target[0].kp = 5;
	stopped_target[0].kd = 1;
	m.enable(0x01);
	m.publishCommand(stopped_target);
	spin(40);
	check(motor1.velocity_torque == 0x7ff7ffu, "P0-3 CAN enable does not release quickStop");
	m.clearFault();
	spin(40);
	check(motor1.velocity_torque == 0x7ff7ffu, "P0-3 CAN recovery does not replay old command");
	m.publishCommand(stopped_target);
	spin(40);
	check(motor1.velocity_torque != 0x7ff7ffu, "P0-3 CAN fresh publish resumes");

	if (std::string_view(master_if).substr(0, 4) == "vcan")
	{
		const auto before_injection = m.busHealth();
		check(sendCanError(master_if, CAN_ERR_PROT), "P35 inject ordinary vCAN protocol error");
		spin(10);
		const auto protocol_error = m.busHealth();
		check(
			protocol_error.severity == BusFaultSeverity::kDegraded && protocol_error.category == BusErrorCategory::kProtocolError && protocol_error.raw_code == CAN_ERR_PROT &&
				protocol_error.error_count > before_injection.error_count && protocol_error.last_error_ns >= before_injection.last_error_ns && !protocol_error.stop_latched,
			"P35 ordinary CAN error is diagnostic only");
		const auto previous = m.telemetry().busoff_events;
		check(sendCanError(master_if, CAN_ERR_BUSOFF), "P0-3 inject vCAN bus-off");
		spin(30);
		const auto stopped_tx = m.telemetry().tx_frames;
		spin(25);
		check(m.telemetry().busoff_events == previous + 1 && m.telemetry().tx_frames == stopped_tx, "P0-3 CAN bus-off suspends TX");
		const auto bus_off_health = m.busHealth();
		check(
			bus_off_health.severity == BusFaultSeverity::kFault && bus_off_health.category == BusErrorCategory::kLinkDown && bus_off_health.raw_code == CAN_ERR_BUSOFF &&
				bus_off_health.error_count > protocol_error.error_count && bus_off_health.last_error_ns > protocol_error.last_error_ns && bus_off_health.stop_latched,
			"P35 BUSOFF health");
		m.clearFault();
		spin(20);
		check(sendCanError(master_if, CAN_ERR_RESTARTED), "P0-3 inject vCAN restart");
		spin(40);
		const auto restarted = m.busHealth();
		check(
			restarted.severity <= BusFaultSeverity::kDegraded && restarted.category != BusErrorCategory::kLinkDown && restarted.error_count >= bus_off_health.error_count &&
				restarted.last_error_ns >= bus_off_health.last_error_ns && restarted.stop_latched,
			"P35 restarted clears link fault while keeping history and latch");
		check(m.telemetry().tx_frames > stopped_tx && motor1.velocity_torque == 0x7ff7ffu, "P0-3 CAN restart only sends safe frames");
		m.publishCommand(stopped_target);
		spin(40);
		check(motor1.velocity_torque == 0x7ff7ffu, "P0-3 CAN restarted latch ignores a new command");
		m.clearFault();
		spin(30);
		check(motor1.velocity_torque == 0x7ff7ffu, "P0-3 CAN explicit recovery still requires fresh command");
		m.publishCommand(stopped_target);
		spin(40);
		check(motor1.velocity_torque != 0x7ff7ffu, "P0-3 CAN post-restart fresh publish resumes");
	}
	m.quickStop();
	spin(40);
	// stop/start 重启复位急停闩锁
	m.stop();
	check(!m.running(), "stop 后 running 清零");
	check(m.start(cfg), "重启 start 成功");
	spin(200);
	check(states(m)[0].state == NeutralState::kReady, "重启后 FakeMotor 回显恢复");

	// ---- [故障] force_err → FAULT 粘性 → clearFault 握手 ----
	const auto before_motor_fault = m.busHealth();
	motor1.set_force_err(0x8); // 过压
	spin(200);
	const auto motor_fault = states(m)[0];
	check(motor_fault.state == NeutralState::kFault, "err=8 → kFault");
	const auto motor_fault_bus_health = m.busHealth();
	check(
		motor_fault.feedback.error_raw == 0x8 && motor_fault_bus_health.severity <= BusFaultSeverity::kDegraded && motor_fault_bus_health.category != BusErrorCategory::kProtocolError &&
			motor_fault_bus_health.raw_code != motor_fault.feedback.error_raw && motor_fault_bus_health.error_count >= before_motor_fault.error_count,
		"P35 motor error stays in the device snapshot");
	motor1.set_force_err(0); // 电机侧恢复干净
	spin(200);
	check(states(m)[0].state == NeutralState::kFault, "FAULT 粘性 (不自动恢复)");
	// FAULT 期 enable 意图失效 (P0: 维护后不惊喜上电)
	m.enable(0x01);
	spin(150);
	motor1.set_force_err(0);
	m.clearFault();
	spin(250);
	check(states(m)[0].state == NeutralState::kReady, "clearFault 握手 → kReady");

	// ---- [陈旧] silent → kUnknown 信念撤销 ----
	motor1.set_silent(true);
	spin(300); // > stale_cycles (100ms)
	const auto stale = states(m)[0];
	spin(30);
	const auto frozen = states(m)[0];
	check(stale.sequence && stale.sequence == frozen.sequence, "CAN stale sequence frozen");
	check(!stale.valid && stale.stamp_ns && !frozen.valid && frozen.stamp_ns == stale.stamp_ns, "stale RX stamp frozen");
	check(states(m)[0].state == NeutralState::kUnknown, "silent→kUnknown (陈旧覆盖)");
	check(m.state() == NeutralState::kUnknown, "段级 state worst-of → kUnknown");
	motor1.set_silent(false);
	spin(200);
	check(states(m)[0].state == NeutralState::kReady, "恢复回显 → kReady");

	// ---- [P8] 无自环污染: 主站独跑 (FakeMotor 双双 silent) ----
	{
		motor1.set_silent(true);
		motor2.set_silent(true);
		spin(100); // 静默前的在途帧落账 (竞态防御: rx0 快照前吃掉 straggler)
		const std::uint64_t rx0 = m.telemetry().rx_frames;
		const std::uint64_t tx0 = m.telemetry().tx_frames;
		spin(200);
		const auto t = m.telemetry();
		check(t.rx_frames == rx0, "P8: 无自环 (rx 恒 0 增量)");
		check(t.tx_frames > tx0 + 50, "P8: tx 持续增长 (发帧不依赖回显)");
		motor1.set_silent(false);
		motor2.set_silent(false);
	}

	m.stop();
	std::printf("%s: %d cases, %d fail\n", g_fail == 0 ? "ALL PASS" : "FAILED", g_case, g_fail);
	return g_fail == 0 ? 0 : 1;
}
